#pragma once

#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/controller_status.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <atomic>
#include <mutex>
#include <thread>

namespace jaka_driver {

// Ordinary services already share a mutually exclusive group. Keep action callbacks
// independent so a second motion request is rejected, never queued behind a move.
struct Session {
  JAKAZuRobot &robot;
  std::atomic<bool> &logged_in;
  std::mutex &sdk_mutex;
  std::atomic<int> &jog_count;
  std::mutex command;
  std::atomic<bool> active{false};
  std::atomic<bool> edg_fault{false};
  std::atomic<uint64_t> stops{0};

  Session(JAKAZuRobot &r, std::atomic<bool> &login, std::mutex &mutex, std::atomic<int> &jog)
      : robot(r), logged_in(login), sdk_mutex(mutex), jog_count(jog) {}

  template <typename Return, typename Request, typename Response>
  auto when_idle(Return (*callback)(Request, Response)) {
    return [this, callback](Request request, Response response) {
      std::lock_guard<std::mutex> guard(command);
      if (active || edg_fault) {
        // All existing response types default to failure (ret=0 or success=false).
        response->message = edg_fault ? "EDG shutdown unconfirmed, check controller and restart driver"
                                      : "Trajectory active, SDK request rejected";
        return;
      }
      callback(request, response);
    };
  }

  // Stop/disable run in their own mutually exclusive group. Odd means an
  // interrupt is in progress. A changed counter invalidates a pending start too.
  struct Interrupt {
    Session &session;
    explicit Interrupt(Session &s) : session(s) { ++session.stops; }
    ~Interrupt() { ++session.stops; }
  };
};

class TrajectoryServer {
 public:
  using Handle = rclcpp_action::ServerGoalHandle<Follow>;
  TrajectoryServer(rclcpp::Node &node, Session &session, ControllerStatus &status);
  ~TrajectoryServer();
  void shutdown();
  void publish_feedback();

 private:
  using Clock = std::chrono::steady_clock;
  rclcpp_action::GoalResponse receive(const Follow::Goal &goal);
  void start(const std::shared_ptr<Handle> &handle);
  void run(const std::shared_ptr<Handle> &handle);
  void execute(const std::shared_ptr<Handle> &handle, bool &servo);
  void stream(const std::shared_ptr<Handle> &handle);
  void check_stop(const std::shared_ptr<Handle> &handle) const;

  rclcpp::Node &node_;
  Session &session_;
  ControllerStatus &status_;
  std::mutex feedback_mutex_;
  std::shared_ptr<Handle> feedback_handle_;
  Clock::time_point feedback_start_{}, feedback_due_{};
  std::string edg_ip_;  // Set before init, cleared only after EDG shutdown.
  ControllerFrame edg_frame_;
  Joints edg_velocity_{};
  size_t edg_index_{};
  std::atomic<bool> publishing_{false};
  Limits limits_;
  Profile profile_;
  Clock::time_point scheduled_{};
  uint64_t generation_{};
  std::atomic<bool> closing_{false};
  std::thread worker_;
  rclcpp_action::Server<Follow>::SharedPtr action_;
};
}  // namespace jaka_driver
