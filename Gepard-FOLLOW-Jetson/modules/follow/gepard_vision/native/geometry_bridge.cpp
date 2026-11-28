// C ABI only: original Gepard owns projection, distortion and geodesy.
// Compile beside unmodified src/core/geom.cpp and src/core/geo.cpp.
#include <gepard/geom.hpp>
#include "core/geo.hpp"
#include <cmath>

namespace {
gepard::CameraIntrinsics intrinsics(const double* k) {
  gepard::CameraIntrinsics result;
  result.fx = k[0]; result.fy = k[1]; result.cx = k[2]; result.cy = k[3];
  return result;
}
gepard::Quat quaternion(const double* q) { return {q[0], q[1], q[2], q[3]}; }
cv::Vec3d leverArm(const double* q, const double* offset) {
  return gepard::geom::rotBodyToNed(quaternion(q)) *
         cv::Vec3d(offset[0], offset[1], offset[2]);
}
}

extern "C" int gepard_pixel_to_ground(const double* k, const double* q,
    const double* bore, const double* offset, const double* position,
    double u, double v, double* output) {
  try {
    const cv::Vec3d lever = leverArm(q, offset);
    const auto hit = gepard::geom::pixelToGround(intrinsics(k), quaternion(q),
        bore, position[2] - lever[2], u, v);
    if (!hit.ok) return static_cast<int>(hit.why);
    output[0] = position[0] + lever[0] + hit.north_m;
    output[1] = position[1] + lever[1] + hit.east_m;
    output[2] = hit.slant_m;
    return 0;
  } catch (...) { return 100; }
}

extern "C" int gepard_ground_to_pixel(const double* k, const double* q,
    const double* bore, const double* offset, const double* position,
    double north, double east, double* output) {
  try {
    const cv::Vec3d lever = leverArm(q, offset);
    const auto R = gepard::geom::rotBodyToNed(quaternion(q)) *
                   gepard::geom::rotCamToBody(bore);
    const cv::Vec3d relative(north - position[0] - lever[0],
                            east - position[1] - lever[1], position[2] - lever[2]);
    const cv::Vec3d camera = R.t() * relative;
    if (!(camera[2] > 1e-6)) return 1;
    gepard::geom::rayToPixel(intrinsics(k), camera[0] / camera[2],
                            camera[1] / camera[2], output[0], output[1]);
    return 0;
  } catch (...) { return 100; }
}

extern "C" int gepard_offset_ne(double lat, double lon, double north,
                                double east, double* output) {
  try {
    const auto point = gepard::geo::offsetNE(lat, lon, north, east);
    output[0] = point.lat; output[1] = point.lon;
    return std::isfinite(point.lat) && std::isfinite(point.lon) ? 0 : 1;
  } catch (...) { return 100; }
}
