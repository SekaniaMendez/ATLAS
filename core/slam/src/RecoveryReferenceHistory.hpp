#pragma once

#include "RecoveryMatcher.hpp"
#include <memory>
#include <vector>

namespace atlas::slam {

/// Small, immutable geometry snapshots in the existing project frame. The
/// caller records only healthy accepted keyframes of the confirmed canvas.
/// This is a local reference bank, not a loop-closure or new-frame mechanism.
class RecoveryReferenceHistory {
 public:
  struct Snapshot {
    PoseEstimate pose;
    std::vector<MapPoint> points;
  };
  static constexpr size_t kMaximumSnapshots = 2;
  static constexpr size_t kMaximumVoxels = 60'000;
  static constexpr size_t kMaximumReferenceBlocks = 2'048;
  static constexpr double kRadiusM = 15.0;

  /// At most once per 5 seconds, after 1 metre of travel or 10 seconds of age.
  /// Returns false without replacing history when the pose/reference is invalid
  /// or insufficient. Geometry is bounded during sampling, not only afterward.
  bool record(const SparseVoxelMap& stable_canvas, const PoseEstimate& accepted_pose,
              const VoxelSlamConfig& config);
  /// Newest first; each matcher searches within 1 m of its OWN recorded pose,
  /// retaining the current loss timestamp/segment for confirmation freshness.
  /// Other clocks, future snapshots and snapshots outside the local capture
  /// radius are excluded. The caller must reject disagreeing historical fits.
  [[nodiscard]] std::vector<std::unique_ptr<RecoveryMatcher>> make_matchers(
      const PoseEstimate& current_anchor, const VoxelSlamConfig& config) const;
  [[nodiscard]] size_t size() const { return snapshots_.size(); }
  [[nodiscard]] const std::vector<Snapshot>& snapshots() const { return snapshots_; }
  void clear() { snapshots_.clear(); }

 private:
  std::vector<Snapshot> snapshots_;
};

}  // namespace atlas::slam
