// Optional integration sketch, deliberately not registered in the main build.
// Compile as an object against Gepard's include paths; link with gepard_core
// if these functions are adopted by a future vision-source implementation.

#include "UdpTargetSink.hpp"

#include <gepard/geom.hpp>
#include <gepard/types.hpp>
#include "core/geo.hpp"

namespace gepard::follow::example {

// Produced by an identity tracker and explicit target selection after YOLO.
// The pixel must represent the chosen ground contact point of that object.
struct SelectedTrackContact {
  std::string persistent_id;
  bool confirmed = false;
  MonoNs capture_mono_ns = 0;
  double u = 0.0;
  double v = 0.0;
};

struct EstimatedTargetState {
  GeoPoint position;
  std::array<double, 3> velocity_ned_mps;
  std::optional<std::array<double, 3>> acceleration_ned_mps;
  std::optional<double> heading_rad;
  std::optional<std::array<double, 3>> position_covariance_m2;
};

// This interface is intentionally abstract. Phase 1 does not claim a tracker
// or a state estimator exists. Return nullopt until velocity/identity/quality
// are established. A returned state must describe the supplied capture epoch.
class ITargetStateEstimator {
 public:
  virtual ~ITargetStateEstimator() = default;
  virtual std::optional<EstimatedTargetState> update(
      const std::string& persistent_id, MonoNs capture_mono_ns,
      const GeoPoint& measured_position) = 0;
};

// This is an extension seam, not a callback installed in DetectService.
// camera_pose is synchronized to contact.capture_mono_ns and corrected for
// camera-to-navigation-sensor translation; quat remains body -> NED.
// The supplied ground plane must be valid under the target. Do not substitute
// home-relative FC altitude for camera_height_above_ground_m or ground MSL.
std::optional<SendResult> publishSelectedGroundContact(
    const SelectedTrackContact& contact, const CameraIntrinsics& calibration,
    const TelemetrySample& camera_pose, double camera_height_above_ground_m,
    double ground_alt_msl_m, ITargetStateEstimator& estimator,
    const std::string& producer_session, std::uint64_t sequence,
    const UdpTargetSink& sink) {
  if (!contact.confirmed || contact.persistent_id.empty() ||
      contact.capture_mono_ns <= 0 ||
      !std::isfinite(camera_height_above_ground_m) || camera_height_above_ground_m <= 0 ||
      !std::isfinite(ground_alt_msl_m) ||
      !std::isfinite(contact.u) || !std::isfinite(contact.v) ||
      calibration.width <= 0 || calibration.height <= 0 ||
      contact.u < 0 || contact.v < 0 || contact.u >= calibration.width ||
      contact.v >= calibration.height) return std::nullopt;

  // Reuse the existing undistortion, mount rotation and NED signs unchanged.
  const auto hit = geom::pixelToGround(calibration, camera_pose.quat,
                                      calibration.boresight_rpy_deg,
                                      camera_height_above_ground_m,
                                      contact.u, contact.v);
  if (!hit.ok) return std::nullopt;
  GeoPoint measurement = geo::offsetNE(camera_pose.pos.lat, camera_pose.pos.lon,
                                       hit.north_m, hit.east_m);
  // offsetNE only provides horizontal coordinates. MSL must be supplied from
  // the same justified ground-plane model used for the ray intersection.
  measurement.alt_msl = ground_alt_msl_m;
  const auto state = estimator.update(contact.persistent_id,
                                       contact.capture_mono_ns, measurement);
  if (!state) return std::nullopt;

  TargetObservation observation;
  observation.session = producer_session;
  observation.seq = sequence;
  observation.target_id = contact.persistent_id;
  observation.capture_mono_ns = contact.capture_mono_ns;
  observation.lat_deg = state->position.lat;
  observation.lon_deg = state->position.lon;
  observation.alt_msl_m = state->position.alt_msl;
  observation.velocity_ned_mps = state->velocity_ned_mps;
  observation.acceleration_ned_mps = state->acceleration_ned_mps;
  observation.heading_rad = state->heading_rad;
  observation.position_covariance_m2 = state->position_covariance_m2;
  return sink.send(observation);
}

}  // namespace gepard::follow::example
