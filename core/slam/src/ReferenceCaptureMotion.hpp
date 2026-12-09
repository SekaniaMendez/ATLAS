#pragma once

#include <atlas/slam/ISlamEngine.hpp>
#include <Eigen/Geometry>
#include <numbers>

namespace atlas::slam {
// Limits for handheld reference acquisition only. Tracking, IMU initialization
// and geometric registration keep their own thresholds.
inline constexpr double reference_max_displacement_m = .08;
inline constexpr double reference_max_rotation_rad = 5. * std::numbers::pi / 180.;
inline constexpr double reference_peak_gyro_rad_s = .18;
inline constexpr double reference_peak_accel_m_s2 = 1.3;
inline constexpr double reference_rms_gyro_rad_s = .065;
inline constexpr double reference_rms_accel_m_s2 = .45;

enum class ReferenceMotionIssue {
  None, ImuCoverage, AngularSpeed, Acceleration, AngularVibration,
  AccelerationVibration, Displacement, Rotation, MissingGeometry, FrameGap, Movement
};

inline ReferenceMotionIssue reference_pose_motion(const PoseEstimate& start, const PoseEstimate& end) {
  const Eigen::Vector3d displacement(end.x_m-start.x_m, end.y_m-start.y_m, end.z_m-start.z_m);
  if (displacement.norm() > reference_max_displacement_m) return ReferenceMotionIssue::Displacement;
  const Eigen::Quaterniond a(start.qw,start.qx,start.qy,start.qz), b(end.qw,end.qx,end.qy,end.qz);
  if (a.angularDistance(b) > reference_max_rotation_rad) return ReferenceMotionIssue::Rotation;
  return ReferenceMotionIssue::None;
}

inline const char* reference_motion_message(ReferenceMotionIssue issue) {
  switch (issue) {
    case ReferenceMotionIssue::ImuCoverage: return "Espera muestras continuas de la IMU durante medio segundo";
    case ReferenceMotionIssue::AngularSpeed: return "El giro supera 0,18 rad/s";
    case ReferenceMotionIssue::Acceleration: return "La aceleración se aparta de la gravedad más de 1,3 m/s²";
    case ReferenceMotionIssue::AngularVibration: return "La vibración de giro supera 0,065 rad/s RMS";
    case ReferenceMotionIssue::AccelerationVibration: return "La vibración supera 0,45 m/s² RMS";
    case ReferenceMotionIssue::Displacement: return "El desplazamiento supera 8 cm";
    case ReferenceMotionIssue::Rotation: return "La orientación cambió más de 5°";
    case ReferenceMotionIssue::MissingGeometry: return "El sector ha perdido soporte geométrico";
    case ReferenceMotionIssue::FrameGap: return "Faltan barridos continuos del sector";
    default: return "Estabiliza el equipo en la mano";
  }
}
}
