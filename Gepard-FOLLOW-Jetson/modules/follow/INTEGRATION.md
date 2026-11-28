# Optional Gepard target-source integration

`follow` runs as a separate process. The first stage supplies target state from
GroundTruth and exercises the stock ArduPilot FOLLOW interface. The existing
YOLO implementation stays in Gepard. A complete image tracker, target selector
and motion estimator are **not implemented in this stage**.

The optional C++ boundary is `integration/UdpTargetSink.hpp`. It publishes one
target observation as a JSON UDP datagram to a receiver on the **same Linux
host**. It neither switches flight modes nor arms a vehicle. It has no ROS,
camera, CUDA or MAVLink dependency; it uses POSIX sockets and the
`nlohmann_json` dependency already used by Gepard.

## Where the future image source connects

```text
camera exposure -> existing YOLO -> identity tracker -> selected track
       -> synchronized pose + existing Gepard geometry
       -> target motion estimator -> UdpTargetSink -> follow process
```

Publish only after association establishes a persistent identity and the
estimator has a usable position and velocity. A detector class ID, a bounding
box's index in a frame, and `TargetStore::ranked()[0]` are not persistent track
identities. `TargetStore` aggregates observations for a static survey; its
historical centroid does not represent a moving target's current state.

`integration/integration_example.cpp` shows the extension point without
installing a callback into the current detection service. It reuses
`gepard::geom::pixelToGround` and `gepard::geo::offsetNE`, then calls an abstract
estimator supplied by the future image-source implementation. It deliberately
contains no substitute tracker or invented velocity. It is not an executable
and is not part of the root CMake build.

For geometry, use calibration for the actual frame, the existing body-to-NED
quaternion order `[w,x,y,z]`, and the pose at exposure time. Supply a justified
height above the local ground plane and its altitude above mean sea level.
Gepard's flat-plane projection cannot infer unknown terrain height. The FC's
home-relative altitude is not automatically AGL, and neither value is the
target's MSL altitude. Account for sensor translation if the camera and
navigation reference are not colocated. Use the selected object's ground
contact point; a generic box center is not necessarily on the ground plane.

## JSON v1 contract

Each datagram contains one UTF-8 JSON object, at most 4096 bytes. Required fields:

| Field | Meaning |
| --- | --- |
| `schema_version` | Integer `1` |
| `session` | Producer run identifier; generate a new UUID/string on restart |
| `seq` | Unsigned integer increasing within that session, across target changes |
| `target_id` | Persistent identity of the explicitly selected track |
| `capture_mono_ns` | Measurement/estimate epoch in local Linux `CLOCK_MONOTONIC` nanoseconds |
| `lat_deg`, `lon_deg` | WGS84 latitude/longitude, degrees |
| `alt_msl_m` | Target altitude above mean sea level, metres |
| `velocity_ned_mps` | Target ground velocity `[north,east,down]`, metres/second |

Optional fields are `acceleration_ned_mps` (NED, metres/second squared),
`heading_rad` (clockwise from north, radians in `[0,2π)`), and
`position_covariance_m2` (diagonal position variances `[north,east,down]`, square
metres). Omit unavailable optional estimates. Zero velocity is a measured or
estimated stationary target, not a placeholder for unknown velocity.
The diagonal covariance convention belongs to this JSON contract; it does
not assert matching semantics for MAVLink's `FOLLOW_TARGET.position_cov`.

The receiver pins the configured target ID and locks the first accepted
session. Producer restart requires an explicit receiver reset/restart before
the new session is accepted; becoming stale does not release that lock.
Changing the selected target is likewise an explicit receiver configuration
decision, not an automatic reaction to whichever detection arrives next.

Keep the exposure timestamp through detection, tracking and transport. Do not
replace it with `now()` when serializing, repeating or predicting a state. The
receiver checks age, ordering and source identity. Pose-to-frame skew and
observation age at publication are separate requirements.

Both processes must use the same Linux monotonic clock domain. Windows versus
WSL, different VMs, remote hosts and time-namespaced containers are unsupported
without an explicit clock-conversion protocol. The sink accepts only the
address `127.0.0.1` and a nonzero destination port. Configure that port to match
the follow receiver; it is not a MAVLink endpoint.

## Adopting the optional header

Include the header from the future source adapter and construct its sink once:

```cpp
#include "modules/follow/integration/UdpTargetSink.hpp"

// producer code supplies target_receiver_port from its configuration
gepard::follow::UdpTargetSink sink("127.0.0.1", target_receiver_port);
// after tracker + geometry + estimator produce a TargetObservation:
const auto result = sink.send(observation);
```

Add the repository root as an include path if using the include spelling above.
The header requires C++17 and `nlohmann/json.hpp`. The geometry example also
requires the existing `include/` and `src/` include paths, OpenCV headers, and
linkage to `gepard_core` when adopted. No root build change is needed merely to
keep these optional files alongside the standalone module.

The socket is nonblocking and has no retry queue. `Sent` means the local kernel
accepted the datagram; UDP provides no delivery or receiver-acceptance guarantee.
Count/log `WouldBlock`, `IoError` and invalid/oversized observation results;
do not wait inside the capture callback or accumulate stale retries. Constructor
failures and JSON serialization errors raise C++ exceptions for the owning
source service to handle. Construction can occur at service start, outside the
capture path.

Before connecting a future vision source, verify persistent identity through
occlusion, timestamp preservation, terrain/altitude provenance and estimator
quality in recorded-data tests. Stop publishing when the selected track is
lost. The follow process applies its own freshness policy; continually
republishing an old coordinate with a new timestamp defeats that policy.
