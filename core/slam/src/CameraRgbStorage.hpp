#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <limits>
#include <span>

namespace atlas::slam {
class DirectionalMapView;
/// A presentation result cannot enter TemporalCanvas as a colored LidarPoint.
struct ProjectedCameraColor {
  size_t point_index = 0;
  std::array<uint8_t, 3> rgb{};
  uint64_t camera_timestamp_ns = 0;
  uint64_t point_timestamp_ns = 0;
  uint32_t pixel = 0;
  float depth_m = 0;
};

/// Bounded presentation cache tied to the exact stable geometric representative.
/// No access to TemporalCanvas, matching maps, map mutation or persistence.
class CameraPreviewCache {
 public:
  static constexpr size_t default_maximum_voxels = 2'000'000;
  explicit CameraPreviewCache(size_t maximum_voxels = default_maximum_voxels);
  void clear();
  void prune(const SparseVoxelMap& canvas);
  void update(const SparseVoxelMap& canvas, std::span<const MapPoint> points,
              std::span<const ProjectedCameraColor> colors);
  void apply(const SparseVoxelMap& canvas, std::span<MapPoint> display_points) const;
  /// Only colored representatives still present in canvas; no intensity fallback.
  [[nodiscard]] std::vector<MapPoint> colored_points(const SparseVoxelMap& canvas,
      size_t maximum = std::numeric_limits<size_t>::max(), const DirectionalMapView* coverage = nullptr) const;
  [[nodiscard]] size_t size() const { return colors_.size(); }
  /// New color updates refused by the display RAM limit; never an archive limit.
  [[nodiscard]] uint64_t dropped_updates() const { return dropped_updates_; }
 private:
  struct Entry { MapPoint representative; std::array<uint8_t, 3> rgb; };
  std::unordered_map<VoxelKey, Entry, VoxelKeyHash> colors_;
  struct ColoredBlock {
    uint64_t revision = 0;
    std::array<uint64_t, kVoxelsPerBlock / 64> occupied{};
  };
  std::unordered_map<BlockKey, ColoredBlock, BlockKeyHash> block_revisions_;
  size_t maximum_voxels_;
  uint64_t last_canvas_revision_ = UINT64_MAX;
  uint64_t dropped_updates_ = 0;
};
}  // namespace atlas::slam
