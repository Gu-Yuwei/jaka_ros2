#include "jaka_driver/command_client.hpp"

#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <unistd.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <thread>

namespace jaka_driver {
using namespace std::chrono_literals;

namespace {
using Clock = std::chrono::steady_clock;

void wait_for(int fd, short events, Clock::time_point deadline) {
  for (;;) {
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    if (remaining <= 0ms) throw std::runtime_error("timeout");
    pollfd p{fd, events, 0};
    const int result = poll(&p, 1, static_cast<int>(remaining.count()));
    if (result < 0 && errno == EINTR) continue;
    if (result < 0) throw std::system_error(errno, std::generic_category(), "poll");
    if (!result || Clock::now() >= deadline) throw std::runtime_error("timeout");
    if (!(p.revents & events)) throw std::runtime_error("connection lost");
    return;
  }
}

void send_all(int fd, const std::string &bytes, Clock::time_point deadline) {
  size_t offset = 0;
  while (offset < bytes.size()) {
    if (Clock::now() >= deadline) throw std::runtime_error("send timeout");
    const auto n = send(fd, bytes.data() + offset, bytes.size() - offset, MSG_NOSIGNAL);
    if (n > 0)
      offset += n;
    else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
      wait_for(fd, POLLOUT, deadline);
    else if (n == 0 || errno != EINTR)
      throw std::runtime_error("send failed");
  }
}

// Firmware can omit the newline. Match the entire outer object, including
// fragmented, nested or escaped data. A second reply cannot belong to us.
Json receive(int fd, Clock::time_point deadline) {
  std::string frame;
  char buf[4096];
  int depth = 0;
  bool quoted = false, escape = false, complete = false;
  for (;;) {
    wait_for(fd, POLLIN, deadline);
    const auto n = recv(fd, buf, sizeof(buf), 0);
    if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
    if (n <= 0) throw std::runtime_error("disconnected during reply");
    for (ssize_t i = 0; i < n; ++i) {
      const char c = buf[i];
      if (frame.empty() || complete) {
        if (c == ' ' || c == '\r' || c == '\n' || c == '\t' || !c) continue;
        if (complete || c != '{') throw std::runtime_error("unexpected reply data");
      }
      if (frame.size() >= 65536) throw std::runtime_error("reply too large");
      frame += c;
      if (escape)
        escape = false;
      else if (quoted && c == '\\')
        escape = true;
      else if (c == '"')
        quoted = !quoted;
      else if (!quoted && c == '{')
        ++depth;
      else if (!quoted && c == '}' && --depth == 0)
        complete = true;
    }
    if (complete) return Json::parse(frame);
  }
}

bool zero(const Json &value) {
  return (value.is_number_integer() && value == 0) || value == "0" || value == "0x0" ||
         value == "0x00000000";
}
}  // namespace

bool flag(const Json &reply, const char *field) {
  const auto &v = reply.at(field);
  if (v.is_boolean()) return v.get<bool>();
  if (v.is_number_integer() && (v == 0 || v == 1)) return v == 1;
  throw std::runtime_error(std::string("Invalid flag ") + field);
}

int integer(const Json &v) {
  if (!v.is_number_integer() || v.get<double>() < std::numeric_limits<int>::min() ||
      v.get<double>() > std::numeric_limits<int>::max())
    throw std::runtime_error("Expected controller integer");
  return v.get<int>();
}

double number(const Json &v) {
  if (!v.is_number() || !std::isfinite(v.get<double>()))
    throw std::runtime_error("Expected finite controller number");
  return v.get<double>();
}

Values six(const Json &v) {
  if (!v.is_array() || v.size() != 6) throw std::runtime_error("Expected six values");
  Values result;
  for (size_t j = 0; j < 6; ++j) result[j] = number(v.at(j));
  return result;
}

Values degrees(Values values, size_t first_angle) {
  for (size_t j = first_angle; j < values.size(); ++j) values[j] *= deg_per_rad;
  return values;
}

void CommandClient::connect(const std::string &ip) {
  disconnect();
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(10001);
  if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1)
    throw std::invalid_argument("Expected an IPv4 address");
  fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "socket");
  try {
    int one = 1;
    if (setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0)
      throw std::system_error(errno, std::generic_category(), "TCP_NODELAY");
    if (::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      if (errno != EINPROGRESS) throw std::system_error(errno, std::generic_category(), "connect");
      wait_for(fd_, POLLOUT, Clock::now() + 2s);
      int error = 0;
      socklen_t size = sizeof(error);
      if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &size) < 0 || error)
        throw std::system_error(error ? error : errno, std::generic_category(), "connect");
    }
    call("get_version");
    connected_ = true;
  } catch (...) {
    disconnect();
    throw;
  }
}

void CommandClient::disconnect() {
  connected_ = false;
  if (fd_ >= 0) close(fd_);
  fd_ = -1;
}

Json CommandClient::call(const std::string &command, Json args, std::chrono::milliseconds timeout) {
  if (fd_ < 0) throw std::runtime_error("Port 10001 disconnected, call /jaka_driver/login");
  args["cmdName"] = command;
  const auto request = args.dump() + "\n";
  const auto deadline = Clock::now() + timeout;
  Json reply;
  try {
    send_all(fd_, request, deadline);
    reply = receive(fd_, deadline);
    if (reply.at("cmdName") != command) throw std::runtime_error("mismatched reply");
    const auto &code = reply.at("errorCode");
    if (!code.is_number_integer() && !code.is_string()) throw std::runtime_error("invalid errorCode");
  } catch (const std::exception &e) {
    // A late reply must never acknowledge the next setpoint. Never replay commands.
    disconnect();
    throw std::runtime_error("10001 " + command + ": " + e.what() + ", command outcome unknown");
  }
  if (!zero(reply.at("errorCode")))
    throw std::runtime_error(command + " failed " + reply.at("errorCode").dump() + " " +
                             reply.value("errorMsg", std::string{}));
  return reply;
}

bool CommandClient::idle() {
  const auto state = call("get_motion_state");
  if (flag(state, "paused")) throw std::runtime_error("Motion paused");
  return flag(state, "inpos") && integer(state.at("queue")) == 0 &&
         integer(state.at("active_queue")) == 0;
}

void CommandClient::require_ready(bool before_start) {
  const auto state = call("get_robot_state");
  if (!zero(state.at("errcode")) || !flag(state, "enable") || !flag(state, "power"))
    throw std::runtime_error("Controller not ready: " + state.dump());
  if (!idle() && before_start) throw std::runtime_error("Motion active or queue not empty");
  if (flag(call("is_on_limit"), "on_limit") || flag(call("emergency_stop_status"), "emergency_stop") ||
      flag(call("protective_stop_status"), "protective_stop"))
    throw std::runtime_error("Controller limit, emergency stop or protective stop");
  if (call("get_program_state").at("programState") != "idle")
    throw std::runtime_error("Controller program must be idle");
  if (before_start &&
      (flag(call("is_in_servomove"), "in_servomove") || flag(call("get_drag_status"), "status")))
    throw std::runtime_error("Controller already in servo or drag mode");
}

Values CommandClient::actual_joints() {
  auto values = six(call("get_actual_joint_pos").at("position"));
  for (double &value : values) value /= deg_per_rad;
  return values;
}

void CommandClient::servo_mode(bool enable) {
  call("servo_move", {{"relFlag", enable ? 1 : 0}});
  const auto until = Clock::now() + 500ms;
  do {
    if (flag(call("is_in_servomove"), "in_servomove") == enable) return;
    std::this_thread::sleep_for(5ms);
  } while (Clock::now() < until);
  throw std::runtime_error("Servo mode change unconfirmed");
}

void CommandClient::servo_j(const Values &radians, bool relative) {
  call("servo_j", {{"relFlag", relative ? 1 : 0}, {"stepNum", 1}, {"jointPosition", degrees(radians)}},
       40ms);
}

void CommandClient::stop() { call("stop_program"); }
}  // namespace jaka_driver
