#include "CameraRgbStorage.hpp"
#include "DirectionalMapView.hpp"
#include <algorithm>
#include <bit>
#include <stdexcept>

namespace atlas::slam {
namespace {
bool same_representative(const MapPoint& a, const MapPoint& b) {
  return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m &&
      a.reflectivity == b.reflectivity;
}
}
CameraPreviewCache::CameraPreviewCache(size_t maximum_voxels) : maximum_voxels_(maximum_voxels) {
  if (!maximum_voxels || maximum_voxels > 5'000'000)
    throw std::invalid_argument("RGB display cache must hold 1..5000000 voxels");
}
void CameraPreviewCache::clear() {
  colors_.clear(); block_revisions_.clear(); last_canvas_revision_ = UINT64_MAX;
}
void CameraPreviewCache::prune(const SparseVoxelMap& canvas) {
  if (last_canvas_revision_ == canvas.revision()) return;
  for (auto it = block_revisions_.begin(); it != block_revisions_.end();) {
    const auto* block = canvas.find_block(it->first);
    if (block && block->revision == it->second.revision) { ++it; continue; }
    bool remaining = false;
    // A distant/sparse block may contain only one colored voxel. Visit those
    // exact slots instead of issuing 512 hash lookups for every changed block.
    for (size_t word = 0; word < it->second.occupied.size(); ++word) {
      uint64_t bits = it->second.occupied[word];
      while (bits) {
        const unsigned bit = std::countr_zero(bits);
        bits &= bits - 1;
        const auto index = static_cast<uint16_t>(word * 64 + bit);
        const auto key = SparseVoxelMap::key_for_address({it->first, index});
        const auto color = key ? colors_.find(*key) : colors_.end();
        if (color == colors_.end() || !block || block->voxels[index].samples.empty() ||
            !same_representative(block->voxels[index].samples.back(), color->second.representative)) {
          if (color != colors_.end()) colors_.erase(color);
          it->second.occupied[word] &= ~(uint64_t{1} << bit);
        } else remaining = true;
      }
    }
    if (!remaining) it = block_revisions_.erase(it);
    else { it->second.revision = block->revision; ++it; }
  }
  last_canvas_revision_ = canvas.revision();
}
void CameraPreviewCache::update(const SparseVoxelMap& canvas, std::span<const MapPoint> points,
                               std::span<const ProjectedCameraColor> colors) {
  prune(canvas);
  const double max_distance2 = canvas.config().voxel_size_m * canvas.config().voxel_size_m;
  for (const auto& color : colors) {
    if (color.point_index >= points.size()) continue;
    const auto& point = points[color.point_index];
    const auto key = canvas.voxel_key_for(point);
    if (!key) continue;
    const auto* voxel = canvas.find(*key);
    if (!voxel || voxel->samples.empty()) continue;
    const auto& representative = voxel->samples.back();
    const double dx = point.x_m - representative.x_m;
    const double dy = point.y_m - representative.y_m;
    const double dz = point.z_m - representative.z_m;
    if (dx * dx + dy * dy + dz * dz > max_distance2) continue;
    if (colors_.size() >= maximum_voxels_ && !colors_.contains(*key)) { ++dropped_updates_; continue; }
    colors_.insert_or_assign(*key, Entry{representative, color.rgb});
    const auto address = SparseVoxelMap::address_for(*key);
    auto& state = block_revisions_[address.block];
    state.revision = canvas.find_block(address.block)->revision;
    state.occupied[address.local_index / 64] |= uint64_t{1} << (address.local_index % 64);
  }
}
void CameraPreviewCache::apply(const SparseVoxelMap& canvas, std::span<MapPoint> points) const {
  for (auto& point : points) {
    const auto key = canvas.voxel_key_for(point);
    if (!key) continue;
    const auto found = colors_.find(*key);
    if (found == colors_.end() || !same_representative(point, found->second.representative)) continue;
    const auto* voxel = canvas.find(*key);
    if (!voxel || voxel->samples.empty() || !same_representative(voxel->samples.back(), point)) continue;
    point.rgb = found->second.rgb;
    point.has_color = true;
    // Presentation copies intentionally carry no temporal color evidence.
    point.color_timestamp_ns = 0;
  }
}
std::vector<MapPoint> CameraPreviewCache::colored_points(const SparseVoxelMap& canvas, size_t maximum,
                                                         const DirectionalMapView* coverage) const {
  std::vector<MapPoint> result;
  if (!maximum) return result;
  result.reserve(std::min(maximum, colors_.size()));
  const auto append_observed = [&](const auto& item) {
    const auto& [key, entry] = item;
    if (coverage && !coverage->contains(key)) return;
    const auto* voxel = canvas.find(key);
    if (!voxel || voxel->samples.empty() ||
        !same_representative(voxel->samples.back(), entry.representative)) return;
    auto point = entry.representative;
    point.rgb = entry.rgb;
    point.has_color = true;
    point.color_timestamp_ns = 0;
    result.push_back(point);
  };
  if (colors_.size() <= maximum) {
    for (const auto& entry : colors_) append_observed(entry);
  } else {
    // VoxelKeyHash mixes all three coordinates. Visiting buckets samples
    // across the map without a full scan of potentially millions of colors.
    for (size_t bucket = 0; bucket < colors_.bucket_count() && result.size() < maximum; ++bucket)
      for (auto it = colors_.begin(bucket); it != colors_.end(bucket) && result.size() < maximum; ++it)
        append_observed(*it);
  }
  // Stable ordering of the selected representatives.
  std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) {
    if (a.x_m != b.x_m) return a.x_m < b.x_m;
    if (a.y_m != b.y_m) return a.y_m < b.y_m;
    return a.z_m < b.z_m;
  });
  return result;
}
}  // namespace atlas::slam
