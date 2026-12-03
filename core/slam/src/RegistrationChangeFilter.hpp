#pragma once

#include "TemporalCanvas.hpp"
#include <atlas/sensors/LidarFrame.hpp>
#include <atlas/slam/ISlamEngine.hpp>
#include <array>
#include <list>
#include <span>
#include <unordered_map>
#include <vector>

namespace atlas::slam {

struct RegistrationChangeFilterConfig {
  bool enabled = true;
  double cell_size_m = 0.20;
  /// A crossed voxel is not entirely free. The query must be within this
  /// distance of the measured free segment in two independent accepted scans.
  double ray_tolerance_m = 0.05;
  double surface_margin_m = 0.35;
  double origin_margin_m = 0.85;
  double maximum_ray_length_m = 40.0;
  uint64_t evidence_lifetime_ns = 2'000'000'000;
  size_t maximum_cells = 200'000;
  size_t maximum_rays_per_scan = 1'200;
  size_t maximum_steps_per_ray = 512;
};

struct RegistrationChangeSelection {
  std::vector<sensors::LidarPoint> points;
  /// Indices into the original scan, for preserving correspondence with other
  /// per-return data. Source points, timestamps, tags and colors are unchanged.
  std::vector<size_t> kept_indices;
  size_t excluded_points = 0;
};

struct RegistrationChangeFilterStats {
  size_t evidence_cells = 0;
  uint64_t reliable_scans = 0;
  uint64_t skipped_scans = 0;
  uint64_t capacity_skipped_cells = 0;
};

/// Conservative geometric change candidates, not semantic object labels.
/// Only accepted reliable poses may teach free space. A new endpoint entering
/// that recently traversed space is withheld from registration/map admission.
/// Missing returns, unseen cells and occluded background are never evidence.
///
/// The caller must disable selection for initialization, long/uncertain pose
/// predictions and recovery searches, and reset evidence after a tracking gap.
/// This helper does not modify map geometry and cannot recover tracking itself.
class RegistrationChangeFilter {
 public:
  explicit RegistrationChangeFilter(RegistrationChangeFilterConfig config = {});
  RegistrationChangeFilter(const RegistrationChangeFilter&) = delete;
  RegistrationChangeFilter& operator=(const RegistrationChangeFilter&) = delete;
  void observe(uint64_t timestamp_ns, std::span<const RayObservation> rays,
               bool reliable_pose);
  [[nodiscard]] RegistrationChangeSelection select(
      std::span<const sensors::LidarPoint> points, const PoseEstimate& predicted,
      bool reliable_prediction = true) const;
  void reset();
  [[nodiscard]] RegistrationChangeFilterStats stats() const;

 private:
  struct FreePass {
    // Cell-local finite segments retain exact measured visibility and avoid
    // precision loss from storing distant project coordinates as floats.
    std::array<float, 3> begin{}, end{};
    uint64_t timestamp_ns = 0;
    bool valid = false;
  };
  struct Cell {
    std::array<FreePass, 4> passes;
    size_t next = 0;
    uint64_t last_seen_ns = 0;
    std::list<VoxelKey>::iterator recency;
  };
  RegistrationChangeFilterConfig config_;
  SparseVoxelMap grid_;
  std::unordered_map<VoxelKey, Cell, VoxelKeyHash> cells_;
  // One node per cell, sorted by last accepted observation time. Refreshing
  // moves a node, never queues duplicate expirations or scans the entire map.
  std::list<VoxelKey> recency_;
  uint64_t last_update_ns_ = 0;
  bool has_update_ = false;
  size_t ray_phase_ = 0;
  RegistrationChangeFilterStats stats_;
};

}  // namespace atlas::slam
