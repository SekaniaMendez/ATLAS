#pragma once

#include "CameraRgbStorage.hpp"
#include <filesystem>
#include <functional>
#include <memory>
#include <string>

namespace atlas::slam {
/// Durable, provisional RGB keyed to the exact current geometric representative.
/// SQLite uses a bounded page cache; accepted colors have no RAM entry cap.
/// Externally synchronize with canvas. An empty path uses a temporary disk DB;
/// a named path is new-only and remains available for recovery after capture.
class CameraRgbArchive {
 public:
  explicit CameraRgbArchive(std::filesystem::path new_path = {});
  ~CameraRgbArchive();
  CameraRgbArchive(const CameraRgbArchive&) = delete;
  CameraRgbArchive& operator=(const CameraRgbArchive&) = delete;
  void clear();
  void prune(const SparseVoxelMap& canvas);
  void update(const SparseVoxelMap& canvas, std::span<const MapPoint> points,
              std::span<const ProjectedCameraColor> colors);
  void apply(const SparseVoxelMap& canvas, std::span<MapPoint> points) const;
  [[nodiscard]] size_t size() const;
  [[nodiscard]] size_t count(const SparseVoxelMap& canvas, bool include_uncolored);
  /// One current measured representative per occupied voxel, in canvas order.
  /// Missing color is gray (140,140,140) with has_color=false. Black can be valid.
  /// Optional coverage filters the output stream without pruning stored colors.
  void for_each(const SparseVoxelMap& canvas, bool include_uncolored,
                const std::function<void(const MapPoint&)>& visitor,
                const DirectionalMapView* coverage = nullptr) const;
  void checkpoint();
  [[nodiscard]] bool healthy() const noexcept;
  [[nodiscard]] std::string last_error() const;
  [[nodiscard]] size_t page_cache_bytes() const noexcept;
  static constexpr size_t page_cache_kib = 8192;
 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace atlas::slam
