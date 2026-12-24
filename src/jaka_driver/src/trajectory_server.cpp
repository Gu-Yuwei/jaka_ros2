#include "jaka_driver/trajectory_server.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace jaka_driver {
using namespace std::chrono_literals;
using Result = Follow::Result;

namespace {
struct Failure : std::runtime_error {
  int code;
  Failure(int c, const std::string &message) : std::runtime_error(message), code(c) {}
};

void checked(int rc, const char *operation) {
  if (rc != 0)
    throw Failure(Result::PATH_TOLERANCE_VIOLATED,
                  std::string(operation) + " failed with SDK code " + std::to_string(rc));
}

void check_controller(JAKAZuRobot &robot) {
  RobotStatus_simple status{};
  checked(robot.get_robot_status_simple(&status), "get_robot_status_simple");
  if (status.errcode || status.enabled != 1 || status.powered_on != 1)
    throw Failure(Result::PATH_TOLERANCE_VIOLATED,
                  "Controller not ready, error=" + std::to_string(status.errcode) + " enabled=" +
                      std::to_string(status.enabled) + " powered=" + std::to_string(status.powered_on));
}

void check_motion(JAKAZuRobot &robot, bool before_start) {
  MotionStatus motion{};
  checked(robot.get_motion_status(&motion), "get_motion_status");
  if (motion.isOnLimit || motion.isInEstop || motion.isInCollision)
    throw Failure(Result::PATH_TOLERANCE_VIOLATED,
                  "Controller not ready, limit=" + std::to_string(motion.isOnLimit) + " estop=" +
                      std::to_string(motion.isInEstop) + " collision=" + std::to_string(motion.isInCollision));
  if (before_start && (!motion.inpos || motion.queue || motion.active_queue))
    throw Failure(Result::INVALID_GOAL, "Controller must be idle, in position and have an empty queue");
}

void check_program(JAKAZuRobot &robot, bool before_start) {
  // The bundled TCP SDK leaves MotionStatus::paused uninitialized. Query
  // the job state explicitly at the SDK checkpoints outside the send loop.
  ProgramState program = PROGRAM_PAUSED;
  checked(robot.get_program_state(&program), "get_program_state");
  if (program != PROGRAM_IDLE) {
    const char *state = program == PROGRAM_PAUSED ? "paused" :
                        program == PROGRAM_RUNNING ? "running" : "unknown";
    throw Failure(before_start ? Result::INVALID_GOAL : Result::PATH_TOLERANCE_VIOLATED,
                  std::string("Controller program must be idle, program_state=") + state);
  }
}

void ready(JAKAZuRobot &robot, bool before_start) {
  check_controller(robot);
  check_motion(robot, before_start);
  check_program(robot, before_start);
  if (before_start) {
    BOOL servo = FALSE, drag = FALSE;
    checked(robot.is_in_servomove(&servo), "is_in_servomove");
    checked(robot.is_in_drag_mode(&drag), "is_in_drag_mode");
    if (servo || drag)
      throw Failure(Result::INVALID_GOAL, "Controller must be idle and out of servo and drag modes");
  }
}

Joints read_actual(JAKAZuRobot &robot) {
  JointValue actual{};
  checked(robot.get_actual_joint_position(&actual), "get_actual_joint_position");
  Joints q;
  std::copy_n(actual.jVal, 6, q.begin());
  for (const auto value : q)
    if (!std::isfinite(value))
      throw Failure(Result::PATH_TOLERANCE_VIOLATED, "Non-finite servo feedback");
  return q;
}

void check_start(const Profile &p, const Limits &limits, const Joints &actual) {
  for (size_t j = 0; j < 6; ++j) {
    if (std::abs(actual[j] - p.samples.front()[j]) > limits.start ||
        std::abs(actual[j] - p.samples[1][j]) > 0.008 * limits.velocity)
      throw Failure(
          Result::PATH_TOLERANCE_VIOLATED,
          "Start mismatch on joint_" + std::to_string(j + 1) + " actual=" + std::to_string(actual[j]) +
              " start=" + std::to_string(p.samples.front()[j]) + " rad, no automatic approach");
  }
}
}  // namespace

TrajectoryServer::TrajectoryServer(rclcpp::Node &node, Session &session,
                                   ControllerStatus &status)
    : node_(node), session_(session), status_(status) {
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  auto limit = [&](const std::string &key, double value) {
    auto v = node.declare_parameter<double>("trajectory." + key, value, startup);
    if (!std::isfinite(v) || v <= 0 || v > value)
      throw std::invalid_argument("trajectory." + key +
                                  " must be positive and <= " + std::to_string(value));
    return v;
  };
  limits_.velocity = limit("max_velocity", limits_.velocity);
  limits_.acceleration = limit("max_acceleration", limits_.acceleration);
  limits_.start = limit("start_tolerance", limits_.start);
  limits_.path = limit("path_tolerance", limits_.path);
  limits_.goal = limit("goal_tolerance", limits_.goal);

  action_ = rclcpp_action::create_server<Follow>(
      &node, "~/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Follow::Goal> goal) {
        return receive(*goal);
      },
      [](const std::shared_ptr<Handle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](const std::shared_ptr<Handle> &handle) { start(handle); });
}

TrajectoryServer::~TrajectoryServer() { shutdown(); }

void TrajectoryServer::shutdown() {
  closing_ = true;
  if (worker_.joinable()) worker_.join();
}

rclcpp_action::GoalResponse TrajectoryServer::receive(const Follow::Goal &goal) {
  const auto reject = [&](const char *reason) {
    RCLCPP_WARN(node_.get_logger(), "Trajectory rejected: %s", reason);
    return rclcpp_action::GoalResponse::REJECT;
  };
  if (node_.get_parameter("use_sim_time").as_bool()) return reject("requires system time");
  std::unique_lock<std::mutex> lock(session_.command, std::try_to_lock);
  if (!lock || session_.active || closing_ || !session_.logged_in || session_.jog_count != 0)
    return reject("SDK busy, jogging or disconnected");
  generation_ = session_.stops;
  if (generation_ % 2) return reject("stop in progress");

  const auto &stamp = goal.trajectory.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return reject("invalid start stamp");
  scheduled_ = {};
  if (stamp.sec || stamp.nanosec) {
    const auto delay =
        std::chrono::nanoseconds(rclcpp::Time(stamp).nanoseconds() - node_.now().nanoseconds());
    if (delay <= 0ns || delay > 10s) return reject("start stamp expired or more than 10 s ahead");
    scheduled_ = Clock::now() + delay;
  }
  try {
    profile_ = compile_trajectory(goal, limits_);
  } catch (const std::exception &e) {
    return reject(e.what());
  }
  if (generation_ != session_.stops) return reject("interrupted during validation");
  session_.active = true;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void TrajectoryServer::start(const std::shared_ptr<Handle> &handle) {
  if (worker_.joinable()) worker_.join();
  try {
    worker_ = std::thread(&TrajectoryServer::run, this, handle);
  } catch (const std::exception &e) {
    session_.active = false;
    auto result = std::make_shared<Result>();
    result->error_code = Result::INVALID_GOAL;
    result->error_string = e.what();
    handle->abort(result);
  }
}

void TrajectoryServer::check_stop(const std::shared_ptr<Handle> &handle) const {
  if (closing_ || !rclcpp::ok() || !session_.logged_in || generation_ != session_.stops ||
      handle->is_canceling())
    throw Failure(Result::PATH_TOLERANCE_VIOLATED, "Trajectory interrupted");
}

// Called by the telemetry thread. DDS backpressure must never block either
// the socket reader or an 8 ms dispatch slot.
void TrajectoryServer::publish_feedback(const ControllerFrame &frame) {
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if (!feedback_handle_ || frame.received < feedback_due_) return;
  const auto elapsed = frame.received - feedback_start_;
  const auto last = profile_.samples.size() - 1;
  const auto index = std::min(last, static_cast<size_t>(elapsed / tick));
  feedback_due_ = frame.received + 5 * tick;
  if (index < last)
    feedback_due_ = std::min(feedback_due_, feedback_start_ + tick * static_cast<int64_t>(last));
  auto fb = std::make_shared<Follow::Feedback>();
  fb->header.stamp = rclcpp::Time(frame.stamp_ns);
  fb->desired.time_from_start = rclcpp::Duration(tick * index);
  fb->actual.time_from_start = rclcpp::Duration(elapsed);
  for (size_t j = 0; j < 6; ++j) {
    fb->joint_names.push_back("joint_" + std::to_string(j + 1));
    fb->desired.positions.push_back(profile_.samples[index][j]);
    fb->actual.positions.push_back(frame.joints[j]);
    fb->error.positions.push_back(profile_.samples[index][j] - frame.joints[j]);
  }
  feedback_handle_->publish_feedback(fb);
}

void TrajectoryServer::execute(const std::shared_ptr<Handle> &handle, bool &servo) {
  auto &robot = session_.robot;
  const auto wait_until = [&](Clock::time_point due) {
    while (Clock::now() < due) {
      check_stop(handle);
      std::this_thread::sleep_until(std::min(due, Clock::now() + 4ms));
    }
  };
  const bool scheduled = scheduled_ != Clock::time_point{};
  if (scheduled) wait_until(scheduled_ - 150ms);
  check_stop(handle);
  check_start(profile_, limits_, status_.begin());
  if (scheduled) wait_until(scheduled_ - 100ms);
  {
    std::lock_guard<std::mutex> lock(session_.sdk_mutex);
    check_stop(handle);
    ready(robot, true);
    check_start(profile_, limits_, read_actual(robot));
    check_stop(handle);
    status_.check();
    if (scheduled && Clock::now() >= scheduled_)
      throw Failure(Result::OLD_HEADER_TIMESTAMP, "Missed scheduled start before servo enable");
    servo = true;  // Even a failed enable may have reached the controller.
    checked(robot.servo_move_enable(TRUE), "servo_move_enable");
  }
  // Run the post-enable checks before the first dispatch slot. A scheduled
  // goal keeps its absolute start even if these SDK calls run late.
  if (scheduled) wait_until(scheduled_ - 50ms);
  {
    std::lock_guard<std::mutex> lock(session_.sdk_mutex);
    check_stop(handle);
    ready(robot, false);
    check_start(profile_, limits_, read_actual(robot));
  }
  const auto initial = status_.preflight();
  check_start(profile_, limits_, initial);
  check_stop(handle);
  const auto start_time = scheduled ? scheduled_ : Clock::now();
  const auto last = profile_.samples.size() - 1;
  const auto duration = tick * static_cast<int64_t>(last);
  const auto deadline = start_time + duration + profile_.settle;

  // This callback runs exclusively on the status thread, never on the SDK socket.
  status_.observe([this, start_time, last, duration, deadline, previous = initial, settled = 0](
                      const Joints &actual, Clock::time_point measured, bool last_in_batch) mutable {
    if (measured < start_time) {
      check_start(profile_, limits_, actual);
      return false;
    }
    const auto elapsed = measured - start_time;
    const auto index = std::min(last, static_cast<size_t>(elapsed / tick));
    bool at_goal = true;
    for (size_t j = 0; j < 6; ++j) {
      const double error = std::abs(actual[j] - profile_.samples[index][j]);
      if (error > profile_.path_tolerance[j])
        throw Failure(Result::PATH_TOLERANCE_VIOLATED,
                      "Path tolerance exceeded on joint_" + std::to_string(j + 1));
      at_goal &= error <= profile_.goal_tolerance[j] && std::abs(actual[j] - previous[j]) < 0.0005;
    }
    previous = actual;
    if (elapsed >= duration) {
      if (measured > deadline)
        throw Failure(Result::GOAL_TOLERANCE_VIOLATED, "Final feedback did not settle in time");
      // Validate every frame, but count a TCP burst at most once.
      if (!at_goal) settled = 0;
      else if (last_in_batch) ++settled;
    }
    return settled >= 3;
  });
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_start_ = feedback_due_ = start_time;
    feedback_handle_ = handle;
  }

  // servo_j can block for the whole 8 ms controller cycle. No SDK polling
  // or ROS publishing may share this loop.
  Clock::duration previous_call{};
  for (int64_t i = 0;; ++i) {
    const auto due = start_time + tick * i;
    wait_until(due);
    std::lock_guard<std::mutex> lock(session_.sdk_mutex);
    check_stop(handle);
    // A short or stationary goal must still send every planned setpoint.
    // Late dispatch cannot count as a successful final hold.
    if (status_.check() && static_cast<size_t>(i) >= last) break;
    if (Clock::now() > deadline)
      throw Failure(Result::GOAL_TOLERANCE_VIOLATED, "Final feedback did not settle in time");
    JointValue target{};
    const auto &q = profile_.samples[std::min(static_cast<size_t>(i + 1), last)];
    std::copy(q.begin(), q.end(), target.jVal);
    const auto send_time = Clock::now();
    const auto late = send_time - due;
    if (late > 4ms) {
      using std::chrono::duration_cast;
      using std::chrono::microseconds;
      throw Failure(i == 0 && scheduled ? Result::OLD_HEADER_TIMESTAMP : Result::PATH_TOLERANCE_VIOLATED,
                    "Missed servo deadline at tick " + std::to_string(i) + ", late by " +
                        std::to_string(duration_cast<microseconds>(late).count()) +
                        " us (limit 4000 us), previous servo_j " +
                        std::to_string(duration_cast<microseconds>(previous_call).count()) + " us");
    }
    checked(robot.servo_j(&target, MoveMode::ABS, 1), "servo_j");
    previous_call = Clock::now() - send_time;
  }

  std::lock_guard<std::mutex> lock(session_.sdk_mutex);
  check_stop(handle);
  ready(robot, false);
  if (!status_.check())
    throw Failure(Result::GOAL_TOLERANCE_VIOLATED, "Robot left the settled position");
}

void TrajectoryServer::run(const std::shared_ptr<Handle> &handle) {
  auto result = std::make_shared<Result>();
  bool servo = false;
  try {
    execute(handle, servo);
    check_stop(handle);
  } catch (const Failure &e) {
    result->error_code = e.code;
    result->error_string = e.what();
  } catch (const std::exception &e) {
    result->error_code = Result::PATH_TOLERANCE_VIOLATED;
    result->error_string = e.what();
  }

  bool cleanup_ok = true;
  if (servo) {
    std::lock_guard<std::mutex> lock(session_.sdk_mutex);
    auto cleanup = [&](const char *name, int rc) {
      if (!rc) return;
      cleanup_ok = false;
      result->error_code = Result::PATH_TOLERANCE_VIOLATED;
      result->error_string += std::string(" ") + name + " failed with SDK code " + std::to_string(rc);
    };
    if (result->error_code != Result::SUCCESSFUL || handle->is_canceling())
      cleanup("motion_abort", session_.robot.motion_abort());
    const int rc = session_.robot.servo_move_enable(FALSE);
    cleanup("servo disable", rc);
    if (rc) cleanup("motion_abort", session_.robot.motion_abort());
  }
  status_.end();
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_handle_.reset();
  }
  if (generation_ != session_.stops && result->error_code == Result::SUCCESSFUL) {
    result->error_code = Result::PATH_TOLERANCE_VIOLATED;
    result->error_string = "External stop";
  }
  if (result->error_code != Result::SUCCESSFUL)
    RCLCPP_WARN(node_.get_logger(), "Trajectory ended: %s", result->error_string.c_str());
  try {
    if (rclcpp::ok()) {
      if (handle->is_canceling() && cleanup_ok)
        handle->canceled(result);
      else if (result->error_code != Result::SUCCESSFUL)
        handle->abort(result);
      else
        handle->succeed(result);
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node_.get_logger(), "Cannot return action result: %s", e.what());
  }
  session_.active = false;
}
}  // namespace jaka_driver
