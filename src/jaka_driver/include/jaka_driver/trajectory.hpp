#pragma once

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <array>
#include <chrono>
#include <vector>

namespace jaka_driver {
using Follow = control_msgs::action::FollowJointTrajectory;
using Joints = std::array<double, 6>;
constexpr auto tick = std::chrono::milliseconds(8);

// A5 defaults. These bounds are applied to every goal, independently of the client.
struct Limits {
  Joints lower{-6.28, -1.48, -3.05, -1.48, -6.28, -6.28};
  Joints upper{6.28, 4.628, 3.05, 4.62, 6.28, 6.28};
  double velocity = 0.8;
  double acceleration = 1.6;
  double start = 0.002;
  double path = 0.08;
  double goal = 0.005;
};

struct Profile {
  // Canonical joint_1 ... joint_6 order. Sample zero is the measured-start anchor.
  std::vector<Joints> samples;
  Joints path_tolerance;
  Joints goal_tolerance;
  std::chrono::nanoseconds settle;
};

Profile compile_trajectory(const Follow::Goal &goal, const Limits &limits);
}  // namespace jaka_driver
