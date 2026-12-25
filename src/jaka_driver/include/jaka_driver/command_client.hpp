#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <string>

namespace jaka_driver {
using Json = nlohmann::json;
using Values = std::array<double, 6>;
constexpr double deg_per_rad = 57.2957795130823208768;

bool flag(const Json &reply, const char *field);
int integer(const Json &value);
double number(const Json &value);
Values six(const Json &value);
Values degrees(Values values, size_t first_angle = 0);

// One command in flight. The caller holds Session::io for each complete
// request/reply transaction. A failed transport requires an explicit login.
class CommandClient {
 public:
  CommandClient() = default;
  CommandClient(const CommandClient &) = delete;
  CommandClient &operator=(const CommandClient &) = delete;
  ~CommandClient() { disconnect(); }

  void connect(const std::string &ip);
  void disconnect();
  bool connected() const { return connected_.load(); }
  Json call(const std::string &command, Json args = Json::object(),
            std::chrono::milliseconds timeout = std::chrono::milliseconds(500));
  bool idle();
  void require_ready(bool before_start);
  Values actual_joints();
  void servo_mode(bool enable);
  void servo_j(const Values &radians, bool relative);
  void stop();

 private:
  int fd_ = -1;
  std::atomic<bool> connected_{false};
};
}  // namespace jaka_driver
