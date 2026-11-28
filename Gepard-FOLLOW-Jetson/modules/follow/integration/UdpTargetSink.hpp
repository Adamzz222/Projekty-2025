#pragma once

// Optional Linux/POSIX boundary from an existing target estimator to the
// standalone follow service. This header does not detect, track, geolocate,
// select a target or control a vehicle. It needs C++17 and nlohmann_json only.

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>

#include <nlohmann/json.hpp>

namespace gepard::follow {

struct TargetObservation {
  // New unpredictable identifier at producer start; unchanged until restart.
  std::string session;
  // Strictly increasing within a session, including changes of selected target.
  std::uint64_t seq = 0;
  // Persistent track identity, not a detector class or index into this frame.
  std::string target_id;
  // Exposure/state-estimate epoch on this Linux host's CLOCK_MONOTONIC.
  // Keep the measurement timestamp: do not replace it with the send time.
  std::int64_t capture_mono_ns = 0;
  double lat_deg = 0.0;
  double lon_deg = 0.0;
  double alt_msl_m = 0.0;
  // Target ground velocity, north/east/down, metres per second.
  std::array<double, 3> velocity_ned_mps{};
  // Metres per second squared; key spelling follows the JSON v1 contract.
  std::optional<std::array<double, 3>> acceleration_ned_mps;
  // Compass heading in radians, clockwise from north, when estimated.
  std::optional<double> heading_rad;
  // Optional position variances [north, east, down], square metres. This is
  // our JSON contract, not a claim about MAVLink's position_cov semantics.
  std::optional<std::array<double, 3>> position_covariance_m2;
};

enum class SendStatus { Sent, InvalidObservation, PayloadTooLarge, WouldBlock, IoError };

struct SendResult {
  SendStatus status;
  int system_error = 0;
  explicit operator bool() const { return status == SendStatus::Sent; }
};

class UdpTargetSink {
 public:
  static constexpr std::size_t kMaxDatagramBytes = 4096;

  // Literal 127.0.0.1 only, matching the receiver. Both processes must share the
  // same Linux CLOCK_MONOTONIC domain; network hosts/VMs are unsupported.
  UdpTargetSink(const std::string& address, std::uint16_t port) {
    destination_.sin_family = AF_INET;
    destination_.sin_port = htons(port);
    if (port == 0 || address != "127.0.0.1" ||
        inet_pton(AF_INET, address.c_str(), &destination_.sin_addr) != 1) {
      throw std::invalid_argument("target sink requires 127.0.0.1 and nonzero port");
    }
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "target socket");
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    const int descriptor_flags = ::fcntl(fd_, F_GETFD, 0);
    if (flags < 0 || descriptor_flags < 0 ||
        ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0 ||
        ::fcntl(fd_, F_SETFD, descriptor_flags | FD_CLOEXEC) < 0) {
      const int error = errno;
      ::close(fd_);
      fd_ = -1;
      throw std::system_error(error, std::generic_category(), "nonblocking target socket");
    }
  }

  ~UdpTargetSink() { if (fd_ >= 0) ::close(fd_); }
  UdpTargetSink(const UdpTargetSink&) = delete;
  UdpTargetSink& operator=(const UdpTargetSink&) = delete;
  UdpTargetSink(UdpTargetSink&&) = delete;
  UdpTargetSink& operator=(UdpTargetSink&&) = delete;

  // One observation per datagram, with no queue, retry or restamping.
  // Sent means accepted by the local kernel, not received/accepted by follow.
  // Serialisation may throw (e.g. allocation failure or invalid UTF-8).
  SendResult send(const TargetObservation& observation) const {
    if (!valid(observation)) return {SendStatus::InvalidObservation};
    nlohmann::json payload = {
        {"schema_version", 1},
        {"session", observation.session},
        {"seq", observation.seq},
        {"target_id", observation.target_id},
        {"capture_mono_ns", observation.capture_mono_ns},
        {"lat_deg", observation.lat_deg},
        {"lon_deg", observation.lon_deg},
        {"alt_msl_m", observation.alt_msl_m},
        {"velocity_ned_mps", observation.velocity_ned_mps}};
    if (observation.acceleration_ned_mps)
      payload["acceleration_ned_mps"] = *observation.acceleration_ned_mps;
    if (observation.heading_rad) payload["heading_rad"] = *observation.heading_rad;
    if (observation.position_covariance_m2)
      payload["position_covariance_m2"] = *observation.position_covariance_m2;
    const std::string bytes = payload.dump();
    if (bytes.size() > kMaxDatagramBytes) return {SendStatus::PayloadTooLarge};
    const ssize_t sent = ::sendto(fd_, bytes.data(), bytes.size(), MSG_DONTWAIT,
                                  reinterpret_cast<const sockaddr*>(&destination_),
                                  sizeof(destination_));
    if (sent < 0) {
      const int error = errno;
      if (error == EAGAIN || error == EWOULDBLOCK) return {SendStatus::WouldBlock, error};
      return {SendStatus::IoError, error};
    }
    if (static_cast<std::size_t>(sent) != bytes.size()) return {SendStatus::IoError, EIO};
    return {SendStatus::Sent};
  }

 private:
  static bool finite(const std::array<double, 3>& values) {
    for (const double value : values) if (!std::isfinite(value)) return false;
    return true;
  }

  static bool valid(const TargetObservation& o) {
    if (o.session.empty() || o.target_id.empty() || o.capture_mono_ns <= 0 ||
        !std::isfinite(o.lat_deg) || o.lat_deg < -90.0 || o.lat_deg > 90.0 ||
        !std::isfinite(o.lon_deg) || o.lon_deg < -180.0 || o.lon_deg > 180.0 ||
        !std::isfinite(o.alt_msl_m) || !finite(o.velocity_ned_mps)) return false;
    if (o.acceleration_ned_mps && !finite(*o.acceleration_ned_mps)) return false;
    if (o.heading_rad && (!std::isfinite(*o.heading_rad) || *o.heading_rad < 0.0 ||
                          *o.heading_rad >= 6.2831853071795864769)) return false;
    if (o.position_covariance_m2) {
      if (!finite(*o.position_covariance_m2)) return false;
      for (const double variance : *o.position_covariance_m2) if (variance < 0.0) return false;
    }
    return true;
  }

  int fd_ = -1;
  sockaddr_in destination_{};
};

}  // namespace gepard::follow
