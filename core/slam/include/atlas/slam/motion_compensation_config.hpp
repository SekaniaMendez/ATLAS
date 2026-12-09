#pragma once

#include <cstddef>

namespace atlas::slam {

/// Bounded, causal within-scan translation correction from accepted poses.
/// This does not integrate accelerometer position or replace pose estimation.
struct MotionCompensationConfig {
  bool enabled = true;
  size_t history_poses = 7;
  size_t minimum_poses = 5;
  double minimum_history_span_s = 0.25;
  double minimum_pose_interval_s = 0.03;
  double maximum_pose_interval_s = 0.15;
  double maximum_prediction_s = 0.15;
  double maximum_scan_s = 0.15;
  double maximum_fit_residual_m = 0.006;
  double maximum_recent_velocity_residual_m_s = 0.10;
  double minimum_acceleration_m_s2 = 0.15;
  double maximum_acceleration_m_s2 = 2.5;
  /// Maximum possible departure from the original constant-velocity deskew.
  /// Reject the whole model if exceeded; never silently clip acceleration.
  double maximum_correction_m = 0.035;
};

}  // namespace atlas::slam
