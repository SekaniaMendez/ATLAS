#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <atlas/slam/temporal_canvas_config.hpp>
#include <span>
#include <unordered_map>
#include <vector>

namespace atlas::slam {

/// Both positions are in the fixed map frame. The origin is the sensor position
/// at this return's acquisition time, not a shared end-of-scan approximation.
struct RayObservation {
  MapPoint origin;
  MapPoint point;
  /// A moving endpoint still bounds visibility but must not become static map.
  bool admit_endpoint = true;
};

struct TemporalCanvasStats {
  size_t candidate_cells = 0;
  size_t stable_cells = 0;
  size_t provisional_matching_cells = 0;
  uint64_t promoted_cells = 0;
  uint64_t cleared_cells = 0;
  uint64_t contradicted_candidates = 0;
  uint64_t expired_candidates = 0;
  uint64_t skipped_scans = 0;
  uint64_t color_conflicts = 0;
  uint64_t capacity_deferred_candidates = 0;
  uint64_t capacity_limited_scans = 0;
  size_t capacity_deferred_last_scan = 0;
};

/// Single SLAM-worker owner. Candidates never overwrite confirmed geometry.
/// Evidence is tied to distinct accepted scans and original measured samples;
/// no object identity or semantics are inferred. MapPoint retains optional RGB.
class TemporalCanvas {
 public:
  explicit TemporalCanvas(TemporalCanvasConfig config, size_t canvas_block_limit = SIZE_MAX,
                          size_t matching_block_limit = SIZE_MAX, size_t canvas_byte_limit = SIZE_MAX,
                          size_t matching_byte_limit = SIZE_MAX);
  TemporalCanvas(const TemporalCanvas&) = delete;
  TemporalCanvas& operator=(const TemporalCanvas&) = delete;
  void update(uint64_t timestamp_ns, std::span<const RayObservation> observations,
              bool reliable_pose, SparseVoxelMap& canvas, SparseVoxelMap& matching);
  /// Call only after relocalization against unchanged stable geometry has been
  /// confirmed. Keep measured stable samples, but do not carry confirmations or
  /// contradictions across the lost-tracking interval. Timestamp ordering and
  /// cumulative diagnostics remain intact.
  void reset_after_tracking_gap(SparseVoxelMap& canvas, SparseVoxelMap& matching);
  [[nodiscard]] TemporalCanvasStats stats() const { return stats_; }

 private:
  struct Cell {
    MapPoint point;
    uint64_t first_seen_ns = 0, last_seen_ns = 0, first_free_ns = 0;
    uint32_t observations = 0, contradictions = 0;
    bool stable = false;
    bool reference_only = false;
    uint64_t last_color_ns = 0;
    uint32_t consistent_colors = 0;
    bool color_hold = false;
    size_t candidate_index = SIZE_MAX;
  };
  using Cells = std::unordered_map<VoxelKey, Cell, VoxelKeyHash>;
  // Returns true if this observation introduced conflicting color evidence.
  bool observe_cell(Cell& cell, const MapPoint& point, uint64_t timestamp, bool inserted) const;
  bool ready_to_promote(const Cell& cell) const;
  void remove_support(const VoxelKey& key, SparseVoxelMap& canvas, SparseVoxelMap& matching);
  void forget_evidence_block(const VoxelKey& key);
  void forget_candidate(Cell& cell);
  TemporalCanvasConfig config_;
  size_t canvas_block_limit_, matching_block_limit_;
  size_t canvas_byte_limit_, matching_byte_limit_;
  Cells cells_;
  // Node addresses survive unordered_map rehashes. Only unconfirmed evidence
  // expires with age; stable geometry must not incur a full-map pass per scan.
  std::vector<Cells::value_type*> candidates_;
  // Occupancy of ALL temporal evidence, including candidates not yet in either
  // geometry map. Counts only accelerate empty-block rejection during ray tests.
  std::unordered_map<BlockKey, size_t, BlockKeyHash> evidence_blocks_;
  uint64_t last_update_ns_ = 0;
  bool has_update_ = false;
  size_t ray_phase_ = 0;
  TemporalCanvasStats stats_;
};

}  // namespace atlas::slam
