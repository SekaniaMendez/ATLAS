#pragma once
#include <atlas/slam/StructuralReference.hpp>
#include <optional>
#include <span>
#include <string>

namespace atlas::slam {

struct StructuralRevisitMatch {
  uint32_t reference_id = 0;
  uint64_t anchor_timestamp_ns = 0;
  PoseEstimate corrected_pose;
  double rmse_m = 0.0;
  uint32_t observability_rank = 3;
  /// Translation constraints in the odometry frame of the saved support.
  std::array<double,9> translation_projector{1,0,0,0,1,0,0,0,1};
  /// For rank one, rotation about this saved normal is unobservable.
  std::array<double,3> plane_normal{};
};

/// Align a fresh observation in the current map frame against measured support
/// from nearby saved references. The result estimates the sensor pose at the
/// observation time in the original reference frame. The caller supplies all
/// references, checks departure/return and confirms across disjoint windows.
[[nodiscard]] std::optional<StructuralRevisitMatch> match_structural_revisit(
    std::span<const StructuralReferenceRecord> references, std::span<const MapPoint> world_points,
    const PoseEstimate& observed_pose, std::string* reason = nullptr);

}  // namespace atlas::slam
