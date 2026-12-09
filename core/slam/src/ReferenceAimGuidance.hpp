#pragma once

#include <atlas/slam/StructuralReference.hpp>
#include <Eigen/Geometry>
#include <cmath>
#include <numbers>

namespace atlas::slam {

/// Give one action at a time: turn toward the measured face, then adjust tilt.
/// Gravity defines left/right even when the operator rolls the handheld unit.
inline std::string reference_target_instruction(const PoseEstimate& pose, const std::array<double,3>& target,
                                                double front_yaw_degrees, bool needs_floor) {
  const Eigen::Vector3d delta = Eigen::Map<const Eigen::Vector3d>(target.data()) -
                                Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m);
  const Eigen::Quaterniond attitude(pose.qw, pose.qx, pose.qy, pose.qz);
  if (!delta.allFinite() || delta.norm() < .1 || !attitude.coeffs().allFinite() ||
      std::abs(attitude.squaredNorm() - 1.) > .001 || !std::isfinite(front_yaw_degrees)) return {};
  constexpr double radians = std::numbers::pi / 180.;
  const double yaw = front_yaw_degrees * radians;
  const Eigen::Vector3d forward = attitude * Eigen::Vector3d(std::cos(yaw), std::sin(yaw), 0.);
  const double horizontal = delta.head<2>().norm();
  if (forward.head<2>().norm() > .15 && horizontal > .15) {
    const double azimuth = std::atan2(forward.x() * delta.y() - forward.y() * delta.x(),
                                      forward.head<2>().dot(delta.head<2>()));
    // Either turn works directly behind the operator. Avoid alternating
    // arrows when handheld motion crosses the +/-180 degree boundary.
    if (std::abs(azimuth) > 165. * radians) return "Gira lentamente media vuelta.";
    if (azimuth > 18. * radians) return "Gira lentamente a la izquierda.";
    if (azimuth < -18. * radians) return "Gira lentamente a la derecha.";
  }
  const double elevation = std::atan2(delta.z(), horizontal) - std::atan2(forward.z(), forward.head<2>().norm());
  if (elevation > 18. * radians) return "Inclina lentamente el sensor hacia arriba.";
  if (elevation < -18. * radians) return "Inclina lentamente el sensor hacia abajo.";
  return needs_floor ? "Mantén la cara a la vista e incluye el piso."
                     : "Mantén el sensor estable en esta dirección.";
}

inline void add_reference_aim_instruction(StructuralReferenceStatus& status, const PoseEstimate& visible_pose,
                                          double front_yaw_degrees) {
  if (status.guidance == ReferenceGuidance::None) return;
  const bool needs_floor = status.guidance == ReferenceGuidance::FloorAndWall;
  std::string instruction, detail;
  if (status.guidance == ReferenceGuidance::Floor) {
    instruction = "Inclina lentamente el sensor hacia la unión de la pared con el piso.";
  } else {
    if (status.guidance_target)
      instruction = reference_target_instruction(visible_pose, *status.guidance_target, front_yaw_degrees, needs_floor);
    if (instruction.empty())
      instruction = needs_floor ? "Gira lentamente hasta ver una esquina y el piso."
                                : "Gira lentamente hasta ver dos caras de una esquina o un pilar.";
    detail = "Segunda cara (" + std::to_string(status.secondary_views) + "/3 vistas). ";
    if (needs_floor) detail += "Incluye la unión con el piso. ";
  }
  // The first line is the compact HUD. The full message also remains legible
  // on older clients and includes any capture, resume or rejection reason.
  status.message = instruction + "\n" + detail + status.message;
}

}  // namespace atlas::slam
