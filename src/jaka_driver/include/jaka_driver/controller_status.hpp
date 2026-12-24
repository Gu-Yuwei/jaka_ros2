#pragma once

#include "jaka_driver/trajectory.hpp"

#include <atomic>
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace jaka_driver {

struct ControllerFrame {
  using Clock = std::chrono::steady_clock;
  Clock::time_point received{};
  int64_t stamp_ns{};  // Host system time when the frame was received.
  Joints joints{};     // Measured radians.
  std::array<double, 6> tcp{};  // Measured mm and RPY degrees.
  int user_id{}, program{};
  bool powered{}, enabled{}, inpos{}, paused{}, dragging{}, estop{}, protective_stop{}, limit{};
  std::string error;

  void require_ready() const;
};

// One read-only connection per SDK login. Only the receiver touches the socket.
// Consumers take a copy of the latest frame before doing any ROS work.
class ControllerStatus {
 public:
  using Clock = ControllerFrame::Clock;
  using Observer = std::function<bool(const Joints &, Clock::time_point, bool)>;

  ~ControllerStatus();
  void start(const std::string &ip);
  void stop();
  bool wait_next(ControllerFrame &frame);

  // A fault is latched for the current goal, even across a reconnect.
  Joints begin();
  Joints preflight();
  void observe(Observer observer);
  bool check();
  void end();

 private:
  void receive(const std::string &ip);
  void accept(const ControllerFrame &frame, bool last_in_batch);
  void check_locked() const;

  std::atomic<bool> stopping_{true};
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable updated_;
  ControllerFrame latest_;
  Clock::time_point watching_since_{};
  size_t frames_ = 0;
  Observer observer_;
  std::exception_ptr failure_;
  bool settled_ = false;
};
}  // namespace jaka_driver
