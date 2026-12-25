#include "jaka_driver/controller_status.hpp"

#include <arpa/inet.h>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/logger.hpp>
#include <stdexcept>
#include <system_error>

namespace jaka_driver {
namespace {
using namespace std::chrono_literals;
using Clock = ControllerFrame::Clock;
using Json = nlohmann::json;
constexpr auto max_age = 40ms;
constexpr auto status_timeout = 150ms;

struct Socket {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  ~Socket() { if (fd >= 0) close(fd); }
};

bool available(int fd, short event) {
  pollfd p{fd, event, 0};
  const int rc = poll(&p, 1, 100);
  if (rc == 0 || (rc < 0 && errno == EINTR)) return false;
  if (rc < 0 || !(p.revents & event) || (p.revents & (POLLERR | POLLHUP | POLLNVAL)))
    throw std::runtime_error("JAKA status port 10000 disconnected");
  return true;
}

ControllerFrame decode(const Json &data) {
  ControllerFrame f;
  auto flag = [&](const char *key) {
    const auto &v = data.at(key);
    if (v.is_boolean()) return v.get<bool>();
    if (v == 0 || v == 1) return v == 1;
    throw std::runtime_error(std::string("Invalid controller flag ") + key);
  };
  f.powered = flag("powered_on");
  f.enabled = flag("enabled");
  f.inpos = flag("inpos");
  f.paused = flag("paused");
  f.dragging = flag("drag_status");
  f.estop = flag("emergency_stop");
  f.protective_stop = flag("protective_stop");
  f.limit = flag("on_soft_limit");
  const auto &program = data.at("interp_state");
  const auto &user = data.at("current_user_id");
  if (!program.is_number_integer() || program < 0 || program > 3 ||
      !user.is_number_integer() || user < 0 || user > std::numeric_limits<int>::max())
    throw std::runtime_error("Invalid interp_state or current_user_id");
  f.program = program.get<int>();
  f.user_id = user.get<int>();
  const auto &error = data.at("errcode");
  if (error != 0 && error != "0" && error != "0x0" && error != "0x00000000")
    f.error = error.dump();

  const auto values = [&](const char *key, auto &output, double scale) {
    const auto &v = data.at(key);
    if (!v.is_array() || v.size() != output.size())
      throw std::runtime_error(std::string("Expected six values in ") + key);
    for (size_t i = 0; i < output.size(); ++i) {
      if (!v[i].is_number() || !std::isfinite(v[i].get<double>()))
        throw std::runtime_error(std::string("Invalid value in ") + key);
      output[i] = v[i].get<double>() * scale;
    }
  };
  values("joint_actual_position", f.joints, M_PI / 180.);
  values("actual_position", f.tcp, 1.);
  return f;
}

// JAKA places "len" first and counts the entire JSON object in bytes.
// A TCP read can contain a partial frame or several complete frames.
size_t frame_size(const std::string &buffer) {
  const auto comma = buffer.find(',');
  if (comma == std::string::npos && buffer.size() < 64) return 0;
  const auto colon = buffer.find(':');
  if (comma >= 64 || colon >= comma || buffer.compare(0, 6, "{\"len\"") != 0)
    throw std::runtime_error("Invalid JAKA port 10000 frame header");
  const auto first = buffer.find_first_not_of(" \t", colon + 1);
  size_t size = 0;
  if (first < comma) {
    const auto end = buffer.data() + comma;
    const auto result = std::from_chars(buffer.data() + first, end, size);
    if (result.ec == std::errc{} && result.ptr == end && size > comma && size <= 65536)
      return size;
  }
  throw std::runtime_error("Invalid JAKA port 10000 frame length");
}
}  // namespace

void ControllerFrame::require_ready() const {
  if (!error.empty()) throw std::runtime_error("Controller error " + error);
  if (!powered || !enabled || estop || protective_stop || limit || dragging || paused || program)
    throw std::runtime_error(
        std::string("Controller not ready: ") +
        (estop ? "emergency_stop" : protective_stop ? "protective_stop" : limit ? "on_soft_limit" :
         !powered ? "powered off" : !enabled ? "disabled" : dragging ? "drag_status" :
         paused ? "paused" : "program not idle"));
}

ControllerStatus::~ControllerStatus() { stop(); }

void ControllerStatus::start(const std::string &ip) {
  stopping_ = false;
  worker_ = std::thread(&ControllerStatus::receive, this, ip);
}

void ControllerStatus::stop() {
  stopping_ = true;
  updated_.notify_all();
  if (worker_.joinable()) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = {};
}

void ControllerStatus::receive(const std::string &ip) {
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(10000);
  auto warn_at = Clock::time_point{};
  while (!stopping_) {
    try {
      Socket socket;
      if (socket.fd < 0 || inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1)
        throw std::runtime_error("Cannot create JAKA status socket for " + ip);
      if (::connect(socket.fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0 &&
          errno != EINPROGRESS)
        throw std::system_error(errno, std::generic_category(), "JAKA status connect");
      if (!available(socket.fd, POLLOUT))
        throw std::runtime_error("JAKA status connection timed out");

      // Use the address selected by the controller route, including on multi-NIC hosts.
      sockaddr_in local{};
      socklen_t length = sizeof(local);
      char ip_text[INET_ADDRSTRLEN]{};
      if (getsockname(socket.fd, reinterpret_cast<sockaddr *>(&local), &length) ||
          !inet_ntop(AF_INET, &local.sin_addr, ip_text, sizeof(ip_text)))
        throw std::runtime_error("Cannot determine the local JAKA address");
      {
        std::lock_guard<std::mutex> lock(mutex_);
        local_ip_ = ip_text;
      }
      std::string pending;
      std::array<char, 16384> bytes;
      std::vector<ControllerFrame> batch;
      auto last_complete = Clock::now();
      while (!stopping_) {
        // Slow controllers can still publish telemetry. The action enforces
        // its own deadline independently of poll and reconnect timing.
        if (Clock::now() - last_complete > 3s)
          throw std::runtime_error("No complete JAKA port 10000 frame for 3 s");
        if (!available(socket.fd, POLLIN)) continue;
        batch.clear();
        const auto received = Clock::now();
        const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        for (;;) {
          const auto n = recv(socket.fd, bytes.data(), bytes.size(), 0);
          if (n < 0 && errno == EINTR) continue;
          if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
          if (n <= 0) throw std::runtime_error("JAKA status port 10000 disconnected");
          pending.append(bytes.data(), n);
          while (!pending.empty()) {
            const auto size = frame_size(pending);
            if (!size || size > pending.size()) break;
            auto frame = decode(Json::parse(pending.begin(), pending.begin() + size));
            frame.received = received;
            frame.stamp_ns = stamp;
            batch.push_back(std::move(frame));
            pending.erase(0, size);
          }
          if (Clock::now() - received >= max_age)
            throw std::runtime_error("JAKA status backlog exceeds 40 ms");
        }
        for (const auto &frame : batch) accept(frame, &frame == &batch.back());
        if (!batch.empty()) last_complete = received;
      }
    } catch (const std::exception &e) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = {};
        if (watching_since_ != Clock::time_point{} && !failure_) failure_ = std::current_exception();
      }
      updated_.notify_all();
      if (!stopping_ && Clock::now() >= warn_at) {
        RCLCPP_WARN(rclcpp::get_logger("jaka_driver"), "Status port 10000: %s. Reconnecting.", e.what());
        warn_at = Clock::now() + 5s;
      }
      std::unique_lock<std::mutex> lock(mutex_);
      updated_.wait_for(lock, 500ms, [&] { return stopping_.load(); });
    }
  }
}

void ControllerStatus::accept(const ControllerFrame &frame, bool last_in_batch) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (watching_since_ != Clock::time_point{} && frame.received >= watching_since_ && !failure_) {
    try {
      // Check the gap before replacing latest_, even if the SDK call spanned
      // the timeout. Never let a good frame overwrite an earlier fault.
      const auto previous = frames_ ? latest_.received : watching_since_;
      if (Clock::now() - previous >= status_timeout)
        throw std::runtime_error("TCP 10000 status gap exceeded the action timeout");
      frame.require_ready();
      if (last_in_batch) ++frames_;
    } catch (...) {
      failure_ = std::current_exception();
    }
  }
  if (last_in_batch) latest_ = frame;
  if (last_in_batch || failure_) updated_.notify_all();
}

bool ControllerStatus::wait_next(ControllerFrame &frame) {
  std::unique_lock<std::mutex> lock(mutex_);
  if (!updated_.wait_for(lock, 100ms, [&] { return latest_.received > frame.received; }))
    return false;
  frame = latest_;
  return Clock::now() - frame.received < max_age;
}

void ControllerStatus::check_locked() const {
  if (failure_) std::rethrow_exception(failure_);
  if (!frames_ || Clock::now() - latest_.received >= status_timeout)
    throw std::runtime_error("Stale TCP 10000 controller status");
}

std::string ControllerStatus::local_ip() {
  std::lock_guard<std::mutex> lock(mutex_);
  check_locked();
  return local_ip_;
}

Joints ControllerStatus::begin() {
  std::unique_lock<std::mutex> lock(mutex_);
  // During EDG, this channel monitors controller flags only. Position freshness
  // is enforced independently on every servo tick by the EDG watchdog.
  watching_since_ = Clock::now();
  frames_ = 0;
  failure_ = nullptr;
  if (!updated_.wait_for(lock, 3 * status_timeout, [&] { return failure_ || frames_ >= 3; }))
    throw std::runtime_error("Insufficient frames on JAKA port 10000. Check push settings and fields");
  check_locked();
  return latest_.joints;
}

Joints ControllerStatus::preflight() {
  const auto now = Clock::now();
  std::unique_lock<std::mutex> lock(mutex_);
  if (!updated_.wait_for(lock, status_timeout, [&] { return failure_ || latest_.received >= now; }))
    throw std::runtime_error("No new JAKA port 10000 frame after servo enable");
  check_locked();
  return latest_.joints;
}

void ControllerStatus::check() {
  std::lock_guard<std::mutex> lock(mutex_);
  check_locked();
}

void ControllerStatus::end() {
  std::lock_guard<std::mutex> lock(mutex_);
  watching_since_ = {};
}
}  // namespace jaka_driver
