#pragma once
#include <atlas/slam/VoxelSlamEngine.hpp>
#include <string>

namespace atlas::apps {
/// Recovering scans may continue. Once the engine declares a fatal failure,
/// the producer must stop and close all recordings with the original reason.
inline std::string capture_stop_reason(const slam::SlamStats& stats, bool finished = false) {
  if (stats.fatal_error) return stats.message.empty() ? "SLAM reported an unspecified fatal error" : stats.message;
  if (finished && !stats.scans_accepted) return "No LiDAR scans accepted. " + stats.message;
  if (finished && stats.state == slam::TrackingState::Lost) {
    std::string reason = "Tracking lost at shutdown. " + stats.message;
    if (stats.recovery_active && !stats.recovery_last_reason.empty() &&
        stats.message.find(stats.recovery_last_reason) == std::string::npos)
      reason += ". Last recovery result: " + stats.recovery_last_reason;
    return reason;
  }
  return {};
}
}  // namespace atlas::apps
