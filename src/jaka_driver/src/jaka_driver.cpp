#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "jaka_driver/trajectory_server.hpp"
#include "jaka_msgs/msg/robot_msg.hpp"
#include "jaka_msgs/srv/disable_force_control.hpp"
#include "jaka_msgs/srv/get_fk.hpp"
#include "jaka_msgs/srv/get_ft_ctrl_config.hpp"
#include "jaka_msgs/srv/get_ft_ctrl_frame.hpp"
#include "jaka_msgs/srv/get_ft_ctrl_mode.hpp"
#include "jaka_msgs/srv/get_ik.hpp"
#include "jaka_msgs/srv/get_io.hpp"
#include "jaka_msgs/srv/get_torque_sensor_comm.hpp"
#include "jaka_msgs/srv/get_torque_sensor_data.hpp"
#include "jaka_msgs/srv/get_torque_sensor_mode.hpp"
#include "jaka_msgs/srv/move.hpp"
#include "jaka_msgs/srv/servo_move.hpp"
#include "jaka_msgs/srv/servo_move_enable.hpp"
#include "jaka_msgs/srv/set_collision.hpp"
#include "jaka_msgs/srv/set_ft_ctrl_config.hpp"
#include "jaka_msgs/srv/set_ft_ctrl_frame.hpp"
#include "jaka_msgs/srv/set_ft_ctrl_mode.hpp"
#include "jaka_msgs/srv/set_io.hpp"
#include "jaka_msgs/srv/set_payload.hpp"
#include "jaka_msgs/srv/set_tcp_frame.hpp"
#include "jaka_msgs/srv/set_torque_sensor_comm.hpp"
#include "jaka_msgs/srv/set_torque_sensor_mode.hpp"
#include "jaka_msgs/srv/set_user_frame.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace jaka_driver {
namespace {
using namespace std::chrono_literals;
using namespace jaka_msgs::srv;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using Lock = std::unique_lock<std::mutex>;

void require(bool valid, const std::string &message) {
  if (!valid) throw std::runtime_error(message);
}

Values pose(const std::vector<float> &input) {
  require(input.size() == 6, "Expected six pose values");
  Values result;
  for (size_t j = 0; j < 6; ++j) {
    require(std::isfinite(input[j]), "Non-finite pose");
    result[j] = input[j];
  }
  return result;
}

// MoveL and frame setters use rotation vectors in the existing ROS API.
// FK, IK and ServoP use roll/pitch/yaw. Both use millimetres for translation.
Values frame_pose(const std::vector<float> &input) {
  auto v = pose(input);
  const Eigen::Vector3d axis(v[3], v[4], v[5]);
  if (axis.norm() > 0) {
    const auto r = Eigen::AngleAxisd(axis.norm(), axis.normalized()).toRotationMatrix();
    const double planar = std::hypot(r(0, 0), r(1, 0));
    v[3] = planar < 1e-10 ? 0 : std::atan2(r(2, 1), r(2, 2));
    v[4] = std::atan2(-r(2, 0), planar);
    v[5] = planar < 1e-10 ? std::atan2(-r(0, 1), r(1, 1)) : std::atan2(r(1, 0), r(0, 0));
  }
  return degrees(v, 3);
}

Json io_address(int type, int index, const std::string &signal) {
  require(type >= 0 && type <= 2 && index >= 0, "Invalid IO type or index");
  require(signal == "digital" || signal == "analog", "Expected digital or analog");
  return {{"type", type}, {"index", index + 1}};
}

class Driver {
 public:
  explicit Driver(rclcpp::Node &node) : node_(node), trajectory_(node_, session_, status_) {
    ip_ = node_.declare_parameter<std::string>("ip", "10.5.5.100");
    light_ = node_.declare_parameter<bool>("light_topic", false);
    const int period = node_.declare_parameter<int>("tcp_period_ms", 20);
    require(!light_ || (period >= 1 && period <= 1000), "tcp_period_ms must be 1..1000");
    period_ = std::chrono::milliseconds(light_ ? period : 100);
    joint_position_pub = node_.create_publisher<sensor_msgs::msg::JointState>("~/joint_position", 10);
    tool_position_pub = node_.create_publisher<geometry_msgs::msg::TwistStamped>("~/tool_position", 10);
    if (!light_)
      robot_state_pub = node_.create_publisher<jaka_msgs::msg::RobotMsg>("~/robot_states", 10);
    commands_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    interrupts_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    lifecycle_services();
    motion_services();
    setup_services();
    force_services();
    jog_timer_ = node_.create_wall_timer(
        100ms, [this] { check_jog(); }, commands_);

    if (node_.declare_parameter<bool>("auto_login", true)) {
      try {
        login();
      } catch (const std::exception &e) {
        RCLCPP_WARN(node_.get_logger(), "Login failed: %s. Retry via ~/login", e.what());
      }
    }
    telemetry_ = std::thread(&Driver::publish_telemetry, this);
  }

  ~Driver() {
    closing_ = true;
    trajectory_.shutdown();
    if (telemetry_.joinable()) telemetry_.join();
    status_.stop();
    if (robot_.connected() && (session_.jogging || manual_servo_)) {
      try {
        robot_.stop();
        if (manual_servo_) robot_.servo_mode(false);
      } catch (const std::exception &e) {
        RCLCPP_ERROR(node_.get_logger(), "Stop unconfirmed: %s", e.what());
      }
    }
  }

 private:
  // Keep the ROS service types and success conventions of the existing driver.
  // Only stop and disable can interrupt a blocking service or trajectory.
  template <class Service, class Fn>
  void add(const std::string &name, Fn fn, bool interrupt = false) {
    using Req = typename Service::Request;
    using Res = typename Service::Response;
    auto cb = [this, name, fn, interrupt](std::shared_ptr<Req> req, std::shared_ptr<Res> res) {
      try {
        std::optional<Session::Interrupt> stop;
        Lock guard(session_.command, std::defer_lock);
        if (interrupt) {
          stop.emplace(session_);
        } else {
          guard.lock();
          require(!session_.active, "Trajectory active");
          require(!session_.jogging || name == "jog" || !robot_.connected(), "Jog active");
        }
        const auto generation = session_.stops.load();
        Lock lock(session_.io);
        require(interrupt || (!(generation % 2) && generation == session_.stops.load()),
                "Interrupted by stop");
        if constexpr (std::is_invocable_v<Fn, Req &, Res &, Lock &>)
          fn(*req, *res, lock);
        else
          fn(*req, *res);
        if constexpr (std::is_same_v<Service, Trigger> || std::is_same_v<Service, SetBool>)
          res->success = true;
        else if constexpr (!std::is_same_v<Service, GetIO> && !std::is_same_v<Service, GetFK> &&
                           !std::is_same_v<Service, GetIK>)
          res->ret = 1;
        res->message = name + " completed";
      } catch (const std::exception &e) {
        *res = Res{};
        if constexpr (std::is_same_v<Service, GetIO>) res->value = -999999;
        if constexpr (std::is_same_v<Service, GetFK>) res->cartesian_pose.assign(6, 9999);
        if constexpr (std::is_same_v<Service, GetIK>) res->joint.assign(6, 9999);
        res->message = name + ": " + e.what();
        RCLCPP_WARN(node_.get_logger(), "%s", res->message.c_str());
      }
    };
    services_.push_back(node_.create_service<Service>("~/" + name, cb, rmw_qos_profile_services_default,
                                                      interrupt ? interrupts_ : commands_));
  }

  void login() {
    if (robot_.connected()) {
      robot_.call("get_version");
      return;
    }
    status_.stop();
    robot_.connect(ip_);
    try {
      status_.start(ip_);
    } catch (...) {
      robot_.disconnect();
      throw;
    }
    session_.jogging = false;
    manual_servo_ = false;
    RCLCPP_INFO(node_.get_logger(), "JAKA %s: commands on 10001, measured feedback on 10000",
                ip_.c_str());
  }

  // The controller acknowledges receipt before it completes some operations.
  // Keep the command slot but release the socket between checks for stop/disable.
  template <class Predicate>
  void wait_for(Lock &lock, std::chrono::milliseconds timeout, Predicate complete) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    const auto generation = session_.stops.load();
    do {
      lock.unlock();
      std::this_thread::sleep_for(20ms);
      lock.lock();
      require(rclcpp::ok() && generation == session_.stops && !(generation % 2), "Interrupted");
      if (complete()) return;
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("Controller did not confirm completion in time");
  }

  void lifecycle_services() {
    add<Trigger>("login", [this](auto &, auto &) { login(); });
    add<Trigger>("logout", [this](auto &, auto &) {
      require(!manual_servo_ || !robot_.connected(), "Disable servo mode before logout");
      robot_.disconnect();
      status_.stop();
    });
    add<Trigger>("power_on", [this](auto &, auto &, Lock &lock) {
      robot_.call("power_on", Json::object(), 10s);
      wait_for(lock, 10s, [this] { return flag(robot_.call("get_robot_state"), "power"); });
    });
    add<Trigger>("power_off", [this](auto &, auto &, Lock &lock) {
      robot_.call("power_off", Json::object(), 10s);
      wait_for(lock, 10s, [this] { return !flag(robot_.call("get_robot_state"), "power"); });
      manual_servo_ = false;
    });
    add<Trigger>("enable_robot", [this](auto &, auto &, Lock &lock) {
      robot_.call("enable_robot", Json::object(), 5s);
      wait_for(lock, 5s, [this] { return flag(robot_.call("get_robot_state"), "enable"); });
      robot_.call("set_servo_move_filter", {{"filter_type", 5}, {"mmf_max_buf", 15}, {"mmf_kp", 0.03}});
    });
    add<Trigger>(
        "disable_robot",
        [this](auto &, auto &) {
          // Try disable even when a preceding stop was rejected by the controller.
          try {
            robot_.stop();
          } catch (const std::exception &e) {
            RCLCPP_WARN(node_.get_logger(), "Stop unconfirmed: %s", e.what());
          }
          try {
            robot_.servo_mode(false);
          } catch (const std::exception &e) {
            RCLCPP_WARN(node_.get_logger(), "Servo exit unconfirmed: %s", e.what());
          }
          robot_.call("disable_robot", Json::object(), 5s);
          session_.jogging = false;
          manual_servo_ = false;
        },
        true);
    add<Trigger>(
        "stop_move",
        [this](auto &, auto &) {
          robot_.stop();
          session_.jogging = false;
        },
        true);
  }

  void move(const Move::Request &r, bool joint, Lock &lock) {
    require(std::isfinite(r.mvvelo) && r.mvvelo > 0 && std::isfinite(r.mvacc) && r.mvacc > 0,
            "Speed and acceleration must be positive and finite");
    const double scale = joint ? deg_per_rad : 1.;
    const auto target = joint ? degrees(pose(r.pose)) : frame_pose(r.pose);
    const auto generation = session_.stops.load();
    robot_.require_ready(true);
    require(!(generation % 2) && generation == session_.stops, "Interrupted");
    robot_.call(joint ? "joint_move" : "moveL", {{"relFlag", 0},
                                                 {joint ? "jointPosition" : "cartPosition", target},
                                                 {"speed", scale * r.mvvelo},
                                                 {"accel", scale * r.mvacc},
                                                 {"tol", 0.5}});
    try {
      int settled = 0;
      wait_for(lock, 120s, [&] {
        if (!robot_.idle())
          settled = 0;
        else
          ++settled;
        return settled >= 2;
      });
      robot_.require_ready(false);
    } catch (...) {
      if (robot_.connected() && session_.stops == generation) robot_.stop();
      throw;
    }
  }

  void check_jog() {
    if (!session_.jogging || jog_stop_failed_) return;
    std::lock_guard<std::mutex> guard(session_.command);
    std::lock_guard<std::mutex> lock(session_.io);
    if (!session_.jogging || std::chrono::steady_clock::now() < jog_until_) return;
    try {
      robot_.call("jog", {{"jog_mode", 0}, {"coord_map", jog_coord_}, {"jnum", jog_index_ / 2}});
      session_.jogging = false;
    } catch (const std::exception &e) {
      RCLCPP_ERROR(node_.get_logger(), "Jog stop unconfirmed: %s", e.what());
      try {
        robot_.stop();
        session_.jogging = false;
      } catch (const std::exception &failure) {
        RCLCPP_ERROR(node_.get_logger(), "Stop unconfirmed, check controller: %s", failure.what());
        jog_stop_failed_ = true;
      }
    }
  }

  void motion_services() {
    add<Move>("joint_move", [this](auto &r, auto &, Lock &lock) { move(r, true, lock); });
    add<Move>("linear_move", [this](auto &r, auto &, Lock &lock) { move(r, false, lock); });
    add<Move>("jog", [this](auto &r, auto &) {
      require(r.coord_mode >= 0 && r.coord_mode <= 2 && r.index >= 0 && r.index <= 11 &&
                  std::isfinite(r.mvacc) && r.mvacc > 0,
              "Invalid jog axis, frame or speed");
      require(!jog_stop_failed_ || !session_.jogging, "Previous jog stop unconfirmed");
      const int coord = r.coord_mode == 0 ? 1 : r.coord_mode == 1 ? 0 : 2;
      const double speed = r.mvacc * (coord == 1 ? deg_per_rad : 1.) * (r.index % 2 ? -1 : 1);
      if (!session_.jogging || jog_coord_ != coord || jog_index_ != r.index || jog_speed_ != speed) {
        robot_.stop();
        session_.jogging = false;
        require(session_.stops % 2 == 0, "Interrupted");
        robot_.call("jog",
                    {{"jog_mode", 1}, {"coord_map", coord}, {"jnum", r.index / 2}, {"jogvel", speed}});
        jog_index_ = r.index;
        jog_coord_ = coord;
        jog_speed_ = speed;
        jog_stop_failed_ = false;
        session_.jogging = true;
      }
      jog_until_ = std::chrono::steady_clock::now() + 3s;
    });
    add<ServoMoveEnable>("servo_move_enable", [this](auto &r, auto &) {
      robot_.servo_mode(r.enable);
      manual_servo_ = r.enable;
    });
    add<ServoMove>("servo_j", [this](auto &r, auto &) { robot_.servo_j(pose(r.pose), true); });
    add<ServoMove>("servo_p", [this](auto &r, auto &) {
      robot_.call("servo_p",
                  {{"relFlag", 1}, {"catPosition", degrees(pose(r.pose), 3)}, {"stepNum", 1}}, 40ms);
    });
  }

  void setup_services() {
    add<SetTcpFrame>("set_toolframe", [this](auto &r, auto &) {
      robot_.call("set_tool_offsets",
                  {{"tooloffset", frame_pose(r.pose)}, {"id", r.tool_num}, {"name", "ToolCoord"}});
    });
    add<SetUserFrame>("set_userframe", [this](auto &r, auto &) {
      robot_.call("set_user_offsets",
                  {{"userffset", frame_pose(r.pose)}, {"id", r.user_num}, {"name", "BaseCoord"}});
    });
    add<SetPayload>("set_payload", [this](auto &r, auto &, Lock &lock) {
      require(std::isfinite(r.mass) && r.mass >= 0 && std::isfinite(r.xc) && std::isfinite(r.yc) &&
                  std::isfinite(r.zc),
              "Invalid payload");
      robot_.call("set_tool_id", {{"tool_id", r.tool_num}});
      wait_for(lock, 1s,
               [&] { return integer(robot_.call("get_curr_tool_id").at("id")) == r.tool_num; });
      robot_.call("set_payload", {{"mass", r.mass}, {"centroid", {r.xc, r.yc, r.zc}}});
      wait_for(lock, 1s, [&] {
        const auto data = robot_.call("get_payload");
        const auto &center = data.at("centroid");
        return center.is_array() && center.size() == 3 &&
               std::abs(number(data.at("mass")) - r.mass) < 1e-4 &&
               std::abs(number(center.at(0)) - r.xc) < 1e-3 &&
               std::abs(number(center.at(1)) - r.yc) < 1e-3 &&
               std::abs(number(center.at(2)) - r.zc) < 1e-3;
      });
    });
    add<SetBool>("drag_move", [this](auto &r, auto &, Lock &lock) {
      robot_.call("torque_control_enable", {{"enable_flag", int(r.data)}});
      wait_for(lock, 1s, [&] { return flag(robot_.call("get_drag_status"), "status") == r.data; });
    });
    add<SetCollision>("set_collisionlevel", [this](auto &r, auto &, Lock &lock) {
      const int level = !r.is_enable     ? 0
                        : r.value <= 25  ? 1
                        : r.value <= 50  ? 2
                        : r.value <= 75  ? 3
                        : r.value <= 100 ? 4
                                         : 5;
      robot_.call("set_clsn_sensitivity", {{"sensitivityVal", level}});
      wait_for(lock, 1s, [&] {
        return integer(robot_.call("get_clsn_sensitivity").at("sensitivityLevel")) == level;
      });
    });
    add<SetIO>("set_io", [this](auto &r, auto &, Lock &lock) {
      const auto addr = io_address(r.type, r.index, r.signal);
      require(std::isfinite(r.value), "Invalid IO value");
      auto params = addr;
      const bool digital = r.signal == "digital";
      if (digital)
        params["value"] = int(r.value != 0);
      else
        params["value"] = r.value;
      robot_.call("set_" + r.signal + "_output", params);
      wait_for(lock, 1s, [&] {
        auto reply = robot_.call("get_" + r.signal + "_output", addr);
        return digital ? flag(reply, "value") == (r.value != 0)
                       : std::abs(number(reply.at("value")) - r.value) < 1e-4;
      });
    });
    add<GetIO>("get_io", [this](auto &r, auto &out) {
      require(r.path == 0 || r.path == 1, "Invalid IO path");
      auto reply = robot_.call("get_" + r.signal + (r.path == 0 ? "_input" : "_output"),
                               io_address(r.type, r.index, r.signal));
      out.value = r.signal == "digital" ? flag(reply, "value") : number(reply.at("value"));
    });
    add<GetFK>("get_fk", [this](auto &r, auto &out) {
      auto reply = robot_.call("kine_forward", {{"jointPosition", degrees(pose(r.joint))}});
      auto values = six(reply.at("cartPosition"));
      for (int i = 3; i < 6; ++i) values[i] /= deg_per_rad;
      out.cartesian_pose.assign(values.begin(), values.end());
    });
    add<GetIK>("get_ik", [this](auto &r, auto &out) {
      auto reply = robot_.call("kine_inverse", {{"jointPosition", degrees(pose(r.ref_joint))},
                                                {"cartPosition", degrees(pose(r.cartesian_pose), 3)}});
      for (const auto q : six(reply.at("jointPosition"))) out.joint.push_back(q / deg_per_rad);
    });
  }

  void force_services() {
    add<GetTorqueSensorData>("get_torque_sensor_data", [this](auto &r, auto &out) {
      require(r.type >= 1 && r.type <= 3, "Expected sensor type 1..3");
      const auto reply = robot_.call("get_torque_sensor_data", {{"type", r.type}});
      out.sensor_status = integer(reply.at("status"));
      out.sensor_error_code = integer(reply.at("errcode"));
      out.wrench = six(reply.at("data"));
    });
    add<GetTorqueSensorMode>("get_torque_sensor_mode", [this](auto &, auto &out) {
      out.sensor_mode = integer(robot_.call("get_torque_sensor_mode").at("sensor_mode"));
    });
    add<SetTorqueSensorMode>("set_torque_sensor_mode", [this](auto &r, auto &) {
      require(r.sensor_mode == 0 || r.sensor_mode == 1, "Expected mode 0 or 1");
      robot_.call("set_torque_sensor_mode", {{"sensor_mode", r.sensor_mode}});
    });
    add<GetTorqueSensorComm>("get_torque_sensor_comm", [this](auto &, auto &out) {
      const auto reply = robot_.call("get_torque_sensor_comm");
      out.type = integer(reply.at("type"));
      out.ip_addr = reply.at("ip_addr").get<std::string>();
      out.port = integer(reply.at("port"));
    });
    add<SetTorqueSensorComm>("set_torque_sensor_comm", [this](auto &r, auto &) {
      require(
          r.type == 1 || (r.type == 0 && !r.ip_addr.empty() &&
                          r.ip_addr.find('\0') == std::string::npos && r.port >= 1 && r.port <= 65535),
          "Invalid sensor connection");
      robot_.call("set_torque_sensor_comm",
                  {{"type", r.type}, {"ip_addr", r.ip_addr}, {"port", r.port}});
    });
    add<GetFtCtrlMode>("get_ft_ctrl_mode", [this](auto &, auto &out) {
      out.enable = integer(robot_.call("get_cst_force_ctrl_stat").at("cst_force_ctrl_stat")) != 0;
    });
    add<SetFtCtrlMode>("set_ft_ctrl_mode", [this](auto &r, auto &, Lock &lock) {
      robot_.call("enable_cst_force_ctrl", {{"enable_flag", int(r.enable)}});
      if (!r.enable) robot_.call("disable_force_control");
      wait_for(lock, 1s, [&] {
        return (integer(robot_.call("get_cst_force_ctrl_stat").at("cst_force_ctrl_stat")) != 0) ==
               r.enable;
      });
    });
    add<GetFtCtrlConfig>("get_ft_ctrl_config", [this](auto &, auto &out) {
      const auto reply = robot_.call("get_cst_force_ctrl_config");
      const auto &axes = reply.at("force_ctrl_config");
      require(axes.is_array() && axes.size() == 6, "Expected six force control axes");
      for (size_t i = 0; i < 6; ++i) {
        const auto &a = axes.at(i);
        require(a.is_array() && (a.size() == 4 || a.size() == 5), "Invalid force control axis");
        out.axis[i] = i;
        out.opt[i] = integer(a.at(0));
        out.ft_user[i] = number(a.at(1));
        out.ft_rebound[i] = number(a.at(2));
        out.ft_constant[i] = number(a.at(3));
        out.ft_normal_track[i] = a.size() == 5 ? integer(a.at(4)) : 0;
      }
    });
    add<SetFtCtrlConfig>("set_ft_ctrl_config", [this](auto &r, auto &) {
      require(r.axis >= 0 && r.axis < 6 && (r.opt == 0 || r.opt == 1) && r.ft_normal_track == 0 &&
                  std::isfinite(r.ft_user) && std::isfinite(r.ft_rebound) &&
                  std::isfinite(r.ft_constant),
              "Invalid force control parameters");
      robot_.call("set_cst_force_ctrl_config", {{"axis", r.axis},
                                                {"opt", r.opt},
                                                {"ftDamping", r.ft_user},
                                                {"ftReboundFK", r.ft_rebound},
                                                {"ftConstant", r.ft_constant},
                                                {"ftNnormalTrack", 0}});
    });
    add<GetFtCtrlFrame>("get_ft_ctrl_frame", [this](auto &, auto &out) {
      out.ft_frame = integer(robot_.call("get_cst_force_ctrl_frame").at("cstForceFrame"));
    });
    add<SetFtCtrlFrame>("set_ft_ctrl_frame", [this](auto &r, auto &) {
      require(r.ft_frame == 0 || r.ft_frame == 1, "Expected frame 0 or 1");
      robot_.call("set_cst_force_ctrl_frame", {{"cstForceFrame", r.ft_frame}});
    });
    add<DisableForceControl>("disable_force_control",
                             [this](auto &, auto &) { robot_.call("disable_force_control"); });
  }

  void publish_positions(const jaka_driver::ControllerFrame &frame) {
    // Powered-off controllers can send placeholder all-zero joint angles.
    if (!frame.powered) return;

    sensor_msgs::msg::JointState joints;
    joints.header.stamp = rclcpp::Time(frame.stamp_ns);
    joints.name = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
    joints.position.assign(frame.joints.begin(), frame.joints.end());

    geometry_msgs::msg::TwistStamped tcp;
    tcp.header.stamp = joints.header.stamp;
    tcp.header.frame_id = "jaka_user_frame_" + std::to_string(frame.user_id);
    tcp.twist.linear.x = frame.tcp[0];
    tcp.twist.linear.y = frame.tcp[1];
    tcp.twist.linear.z = frame.tcp[2];
    tcp.twist.angular.x = frame.tcp[3];
    tcp.twist.angular.y = frame.tcp[4];
    tcp.twist.angular.z = frame.tcp[5];
    joint_position_pub->publish(joints);
    tool_position_pub->publish(tcp);
  }

  void publish_robot_state(const jaka_driver::ControllerFrame &frame) {
    jaka_msgs::msg::RobotMsg state;
    if (frame.estop)
      state.motion_state = 2;
    else if (!frame.error.empty())
      state.motion_state = 4;
    else if (frame.paused || frame.program == 2)
      state.motion_state = 1;
    else if (!frame.inpos || frame.program != 0 || frame.dragging)
      state.motion_state = 3;
    else
      state.motion_state = 0;
    state.power_state = frame.powered;
    state.servo_state = frame.enabled;
    state.collision_state = frame.protective_stop;
    robot_state_pub->publish(state);
  }

  void publish_telemetry() {
    ControllerFrame frame;
    auto due = std::chrono::steady_clock::time_point{};
    while (rclcpp::ok() && !closing_) {
      if (!status_.wait_next(frame) || !robot_.connected()) continue;
      try {
        if (frame.received >= due) {
          due = frame.received >= due + period_ ? frame.received + period_ : due + period_;
          publish_positions(frame);
          if (!light_) publish_robot_state(frame);
        }
        if (frame.powered) trajectory_.publish_feedback(frame);
      } catch (const std::exception &e) {
        if (rclcpp::ok()) RCLCPP_WARN(node_.get_logger(), "Telemetry failed: %s", e.what());
      }
    }
  }

  rclcpp::Node &node_;
  Session session_;
  CommandClient &robot_ = session_.robot;
  ControllerStatus status_;
  TrajectoryServer trajectory_;
  std::string ip_;
  bool light_{false}, manual_servo_{false};
  int jog_index_{-1}, jog_coord_{-1};
  double jog_speed_{};
  bool jog_stop_failed_{false};
  std::chrono::steady_clock::time_point jog_until_{};
  std::chrono::milliseconds period_{};
  rclcpp::CallbackGroup::SharedPtr commands_, interrupts_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr jog_timer_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr tool_position_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_position_pub;
  rclcpp::Publisher<jaka_msgs::msg::RobotMsg>::SharedPtr robot_state_pub;
  std::atomic<bool> closing_{false};
  std::thread telemetry_;
};
}  // namespace
}  // namespace jaka_driver

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = rclcpp::Node::make_shared("jaka_driver");
    jaka_driver::Driver driver(*node);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("jaka_driver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
