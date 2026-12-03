#pragma once
#include <cmath>
#include <stdexcept>

namespace atlas::sensors {
/// Native LiDAR frame, before deskew/world transformation. MID-360 manual
/// v1.2 p12: logo is +X; connector is -X. Raw recording precedes this mask.
struct LidarViewMaskConfig {
  bool enabled = false;
  double forward_yaw_degrees = 180.0;
  double horizontal_fov_degrees = 180.0;
  void validate() const {
    if (!std::isfinite(forward_yaw_degrees) || !std::isfinite(horizontal_fov_degrees) ||
        horizontal_fov_degrees <= 0 || horizontal_fov_degrees > 360)
      throw std::invalid_argument("Invalid native LiDAR view mask");
  }
  [[nodiscard]] bool keeps(double x, double y, double z) const {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
    if (!enabled || horizontal_fov_degrees >= 360.) return true;
    const double radius = std::hypot(x, y);
    if (radius < 1e-9) return true; // vertical ray has no horizontal azimuth
    constexpr double radians = 3.14159265358979323846 / 180.;
    const double yaw = forward_yaw_degrees * radians;
    return (x * std::cos(yaw) + y * std::sin(yaw)) / radius >=
        std::cos(horizontal_fov_degrees * .5 * radians) - 1e-12;
  }
};
} // namespace atlas::sensors
