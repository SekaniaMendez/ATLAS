#pragma once
#include "VoxelRegistration.hpp"
#include <atlas/slam/SparseVoxelMap.hpp>
#include <atlas/slam/voxel_slam_config.hpp>
#include <optional>
#include <string>

namespace atlas::slam {
struct RecoveryMatch {
  /// Best diagnostic result on rejection; only accepted authorizes recovery.
  RegistrationResult registration;
  bool accepted = false;
  bool ambiguous = false;
  std::string reason;
};
/// Fixed-frame, bounded local search against a frozen snapshot of stable
/// canvas geometry. It never changes a map, pose history, or temporal evidence.
class RecoveryMatcher {
 public:
  RecoveryMatcher(const SparseVoxelMap& stable_canvas, const PoseEstimate& anchor,
                  const VoxelSlamConfig& config);
  [[nodiscard]] bool ready() const { return ready_; }
  [[nodiscard]] const std::string& reason() const { return reason_; }
  /// A previously geometry-validated hypothesis may warm-start a fresh scan.
  /// It supplies only an extra seed: all current geometry/ambiguity gates and
  /// the original anchor's bounds still apply. Stale/different-clock hints
  /// are ignored, and neither the hint nor rejected queries alter reference_.
  [[nodiscard]] RecoveryMatch match(std::span<const sensors::LidarPoint> points,
                                    timesync::SensorTimestamp timestamp,
                                    std::optional<PoseEstimate> orientation_hint = std::nullopt,
                                    std::optional<PoseEstimate> validated_hypothesis = std::nullopt) const;
 private:
  [[nodiscard]] const char* quality_failure(const RegistrationResult&, const PoseEstimate& center,
                                           bool coarse_proposal = false) const;
  PoseEstimate anchor_;
  SparseVoxelMap reference_;
  VoxelRegistration search_, refine_, patch_refine_;
  double maximum_rmse_m_ = 0.04;
  bool ready_ = false;
  std::string reason_;
};
} // namespace atlas::slam
