// Test-only producer: exercises the actual optional C++/UDP boundary.
#include "UdpTargetSink.hpp"

#include <ctime>
#include <iostream>
#include <limits>

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  const int port = std::stoi(argv[1]);
  if (port <= 0 || port > 65535) return 2;
  const std::string mode = argv[2];
  if (mode == "invalid_host") {
    try {
      gepard::follow::UdpTargetSink sink("127.0.0.2", static_cast<std::uint16_t>(port));
    } catch (const std::invalid_argument&) {
      return 0;
    }
    return 7;
  }
  timespec now{};
  if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) return 3;
  gepard::follow::TargetObservation observation;
  observation.session = "cpp-roundtrip-session";
  observation.seq = 7;
  observation.target_id = "car-1";
  observation.capture_mono_ns =
      static_cast<std::int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
  observation.lat_deg = 50.1234567;
  observation.lon_deg = 19.2345678;
  observation.alt_msl_m = 213.25;
  observation.velocity_ned_mps = {3.0, -2.0, 0.5};
  if (mode != "minimal") {
    observation.acceleration_ned_mps = {0.5, -0.25, 0.125};
    observation.heading_rad = 1.25;
    observation.position_covariance_m2 = {1.0, 2.0, 3.0};
  }
  if (mode == "expired") observation.capture_mono_ns -= 1000000000LL;
  if (mode == "invalid")
    observation.velocity_ned_mps[0] = std::numeric_limits<double>::quiet_NaN();
  gepard::follow::UdpTargetSink sink("127.0.0.1", static_cast<std::uint16_t>(port));
  const auto result = sink.send(observation);
  if (mode == "invalid")
    return result.status == gepard::follow::SendStatus::InvalidObservation ? 0 : 4;
  if (!result) return 5;
  if (mode == "duplicate" && !sink.send(observation)) return 6;
  std::cout << observation.capture_mono_ns << '\n';
  return 0;
}
