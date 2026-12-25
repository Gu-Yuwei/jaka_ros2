#include "jaka_driver/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace jaka_driver {
namespace {
using namespace std::chrono;
constexpr double dt = duration<double>(tick).count();
constexpr auto max_duration = seconds(60);
constexpr size_t max_points = 7501;

void require(bool condition, const std::string &message) {
  if (!condition) throw std::invalid_argument(message);
}

nanoseconds duration_ns(const builtin_interfaces::msg::Duration &d) {
  require(d.sec >= 0 && d.nanosec < 1000000000, "Invalid ROS duration");
  return seconds(d.sec) + nanoseconds(d.nanosec);
}

size_t joint_index(const std::string &name) {
  for (size_t i = 0; i < 6; ++i)
    if (name == "joint_" + std::to_string(i + 1)) return i;
  throw std::invalid_argument("Unknown joint " + name);
}

Joints tolerances(const std::vector<control_msgs::msg::JointTolerance> &input, double limit) {
  Joints result;
  result.fill(limit);
  std::array<bool, 6> seen{};
  for (const auto &t : input) {
    const auto j = joint_index(t.name);
    require(!seen[j] && t.velocity == 0 && t.acceleration == 0 && t.position >= 0 && t.position <= limit,
            "Only tighter position tolerances are supported for " + t.name);
    seen[j] = true;
    if (t.position > 0) result[j] = t.position;
  }
  return result;
}

// Foxy control_msgs 2.x has only the single-DOF fields.
template <typename Goal>
auto check_extensions(const Goal &goal, int) -> decltype((void)goal.multi_dof_trajectory) {
  require(goal.multi_dof_trajectory.points.empty() && goal.multi_dof_trajectory.joint_names.empty() &&
              goal.component_path_tolerance.empty() && goal.component_goal_tolerance.empty(),
          "Multi-DOF trajectories and component tolerances are unsupported");
}
template <typename Goal>
void check_extensions(const Goal &, long) {}

// Polynomial in local segment time, in seconds.
struct Segment {
  double q, v, b, c;
  double position(double t) const { return q + t * (v + t * (b + t * c)); }
  double velocity(double t) const { return v + t * (2 * b + 3 * c * t); }

  void check(double h, const Limits &limits, size_t j) const {
    // Check interior position and speed extrema as well as the transmitted samples.
    const auto in_bounds = [&](double t) {
      const auto x = position(t);
      return x >= limits.lower[j] - 1e-10 && x <= limits.upper[j] + 1e-10;
    };
    const auto critical = [&](double t) { return t <= 0 || t >= h || in_bounds(t); };
    const auto name = "joint_" + std::to_string(j + 1);
    const double d = b * b - 3 * c * v;
    if (c != 0 && d >= 0) {
      const double root = -b - std::copysign(std::sqrt(d), b);
      require(critical(root / (3 * c)) && (root == 0 || critical(v / root)),
              name + " exceeds position limits between points");
    } else if (c == 0 && b != 0) {
      require(critical(-v / (2 * b)), name + " exceeds position limits between points");
    }
    const double peak = c == 0 ? 0 : std::clamp(-b / (3 * c), 0., h);
    require(std::max({std::abs(v), std::abs(velocity(h)), std::abs(velocity(peak))}) <=
                limits.velocity + 1e-9,
            name + " exceeds velocity limit");
    require(std::max(std::abs(2 * b), std::abs(2 * b + 6 * c * h)) <= limits.acceleration + 1e-9,
            name + " exceeds acceleration limit");
  }
};
}  // namespace

Profile compile_trajectory(const Follow::Goal &goal, const Limits &limits) {
  const auto &traj = goal.trajectory;
  const auto &points = traj.points;
  require(traj.joint_names.size() == 6, "Expected all six joint names");
  require(points.size() >= 2 && points.size() <= max_points, "Expected 2..7501 points");
  check_extensions(goal, 0);
  std::array<size_t, 6> order{};
  std::array<bool, 6> seen{};
  for (size_t i = 0; i < 6; ++i) {
    const auto j = joint_index(traj.joint_names[i]);
    require(!seen[j], "Duplicate joint name");
    seen[j] = true;
    order[j] = i;
  }

  Profile result;
  result.path_tolerance = tolerances(goal.path_tolerance, limits.path);
  result.goal_tolerance = tolerances(goal.goal_tolerance, limits.goal);
  result.settle = duration_ns(goal.goal_time_tolerance);
  if (result.settle == 0ns) result.settle = 1s;
  require(result.settle >= 3 * tick && result.settle <= 5s,
          "Goal time tolerance must allow three settle samples (24 ms to 5 s)");

  const bool cubic = !points.front().velocities.empty();
  nanoseconds last{0};
  for (size_t i = 0; i < points.size(); ++i) {
    const auto &p = points[i];
    const auto t = duration_ns(p.time_from_start);
    require((i == 0 ? t == 0ns : t > last) && t <= max_duration,
            "time_from_start must start at zero and increase strictly up to 60 s");
    require(p.positions.size() == 6 && p.velocities.size() == (cubic ? 6u : 0u) &&
                p.accelerations.empty() && p.effort.empty(),
            "Supply six positions and optionally six velocities at every point");
    for (size_t j = 0; j < 6; ++j) {
      const auto k = order[j];
      require(p.positions[k] >= limits.lower[j] && p.positions[k] <= limits.upper[j] &&
                  (!cubic || std::abs(p.velocities[k]) <= limits.velocity),
              "Invalid position or velocity at point " + std::to_string(i));
    }
    last = t;
  }
  require(last >= tick, "Trajectory is shorter than one servo period");

  // Sample on one global grid. Only the final point is rounded up to a tick.
  const auto count = (last + tick - 1ns) / tick;
  result.samples.resize(count + 1);
  nanoseconds begin{0};
  int64_t n = 0;
  for (size_t i = 1; i < points.size(); ++i) {
    const auto &a = points[i - 1];
    const auto &b = points[i];
    const auto end = duration_ns(b.time_from_start);
    const double h = duration<double>(end - begin).count();
    std::array<Segment, 6> segment{};
    for (size_t j = 0; j < 6; ++j) {
      const auto k = order[j];
      const double slope = (b.positions[k] - a.positions[k]) / h;
      const double va = cubic ? a.velocities[k] : slope;
      const double vb = cubic ? b.velocities[k] : slope;
      segment[j] = {a.positions[k], va, cubic ? (3 * slope - 2 * va - vb) / h : 0.,
                    cubic ? (va + vb - 2 * slope) / (h * h) : 0.};
      segment[j].check(h, limits, j);
    }
    for (; n * tick <= end; ++n) {
      const double t = duration<double>(n * tick - begin).count();
      for (size_t j = 0; j < 6; ++j) result.samples[n][j] = segment[j].position(t);
    }
    begin = end;
  }
  for (size_t j = 0; j < 6; ++j) {
    result.samples.back()[j] = points.back().positions[order[j]];
    // Include the transition from rest and back to a stationary final hold.
    double previous = 0;
    for (int64_t i = 1; i <= count + 1; ++i) {
      const double speed = i > count ? 0 : (result.samples[i][j] - result.samples[i - 1][j]) / dt;
      if (!(std::abs(speed) <= limits.velocity + 1e-9 &&
            std::abs(speed - previous) <= limits.acceleration * dt + 1e-9))
        throw std::invalid_argument("8 ms limit at tick " + std::to_string(i) + " joint_" +
                                    std::to_string(j + 1) + " velocity=" + std::to_string(speed) +
                                    " rad/s acceleration=" + std::to_string((speed - previous) / dt) +
                                    " rad/s^2");
      previous = speed;
    }
  }
  return result;
}
}  // namespace jaka_driver
