#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <bit>
#include <span>
#include <unordered_map>

namespace atlas::slam {
/// Output coverage only: never participates in registration or map admission.
/// A stable cell becomes visible after an accepted native-view observation.
/// Its current measured representative can subsequently be fused from any view.
/// Erased cells lose coverage; an unobserved/recreated cell is not inherited.
class DirectionalMapView {
 public:
  explicit DirectionalMapView(bool enabled) : enabled_(enabled) {}
  bool enabled() const { return enabled_; }
  size_t size(const SparseVoxelMap& map) const {
    return enabled_ ? covered_count_ : map.voxel_count();
  }
  bool contains(const SparseVoxelMap& map, const MapPoint& point) const {
    if (!enabled_) return true;
    const auto key = map.voxel_key_for(point);
    return key && contains(*key);
  }
  bool contains(const VoxelKey& key) const {
    if (!enabled_) return true;
    const auto address = SparseVoxelMap::address_for(key);
    const auto found = covered_.find(address.block);
    return found != covered_.end() &&
        (found->second[address.local_index / 64] & (uint64_t{1} << (address.local_index % 64)));
  }
  /// Consume the same change batch as the map owner, before new observations.
  /// Work is bounded by changed blocks, not the accumulated full canvas.
  void apply_changes(const SparseVoxelMap& map, const MapChanges& changes) {
    if (!enabled_) return;
    if (changes.reset) { covered_.clear(); covered_count_ = 0; }
    for (const auto& changed : changes.blocks) {
      const auto found = covered_.find(changed.key);
      if (found == covered_.end()) continue;
      const auto* block = changed.removed ? nullptr : map.find_block(changed.key);
      bool any = false;
      // Inspect only previously visible occupied cells, not all 512 slots and
      // their empty-space hash lookups for every insertion-modified block.
      for (size_t word = 0; word < found->second.size(); ++word) {
        auto bits = found->second[word];
        while (bits) {
          const auto bit = std::countr_zero(bits);
          const auto mask = uint64_t{1} << bit;
          if (!block || block->voxels[word * 64 + bit].samples.empty()) {
            found->second[word] &= ~mask;
            --covered_count_;
          }
          bits &= bits - 1;
        }
        any = any || found->second[word] != 0;
      }
      if (!any) covered_.erase(found);
    }
  }
  void observe(const SparseVoxelMap& map, std::span<const MapPoint> visible_world_points) {
    if (!enabled_) return;
    for (const auto& point : visible_world_points) {
      const auto key = map.voxel_key_for(point);
      if (!key || !map.find(*key)) continue;
      const auto address = SparseVoxelMap::address_for(*key);
      auto& bits = covered_[address.block][address.local_index / 64];
      const auto mask = uint64_t{1} << (address.local_index % 64);
      if (!(bits & mask)) { bits |= mask; ++covered_count_; }
    }
  }
  /// Same block/local-cell order as the original full-map scan. With a view
  /// mask, skip empty/uncovered slots instead of touching every voxel payload
  /// and doing a visibility hash lookup for each retained point.
  template <typename Visit>
  void for_each(const SparseVoxelMap& map, Visit visit) const {
    for (const auto& [key, block] : map.blocks()) {
      if (!enabled_) {
        for (const auto& voxel : block.voxels)
          if (!voxel.samples.empty()) visit(voxel.samples.back());
        continue;
      }
      const auto found = covered_.find(key);
      if (found == covered_.end()) continue;
      for (size_t word = 0; word < found->second.size(); ++word) {
        auto bits = found->second[word];
        while (bits) {
          const auto& voxel = block.voxels[word * 64 + std::countr_zero(bits)];
          if (!voxel.samples.empty()) visit(voxel.samples.back());
          bits &= bits - 1;
        }
      }
    }
  }
  /// New-only archive/export snapshot, retaining the exact current representative
  /// (including RGB and its evidence timestamp), not synthetic voxel centers.
  SparseVoxelMap snapshot(const SparseVoxelMap& map) const {
    SparseVoxelMap result(map.config());
    for_each(map, [&](const MapPoint& point) { (void)result.insert(point); });
    return result;
  }
 private:
  bool enabled_;
  std::unordered_map<BlockKey, std::array<uint64_t, kVoxelsPerBlock / 64>, BlockKeyHash> covered_;
  size_t covered_count_ = 0;
};
} // namespace atlas::slam
