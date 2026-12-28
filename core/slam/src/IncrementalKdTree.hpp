#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <span>

namespace atlas::slam {

/// Incremental kd-tree over occupied integer voxel keys. The corresponding
/// stable Voxel owns the samples, so overwriting its ring costs no tree edits.
/// A null voxel marks a deletion. Rebuilds compact only the affected subtree.
class IncrementalKdTree {
 public:
  explicit IncrementalKdTree(const SparseVoxelMap& map);
  void update(const VoxelKey& key, const Voxel* voxel);
  [[nodiscard]] std::vector<VoxelNeighbor> neighbors(const VoxelKey& center, uint32_t radius) const;
  [[nodiscard]] size_t estimated_bytes() const noexcept {
    return sizeof(*this) + nodes_.capacity() * sizeof(Node);
  }

 private:
  using Id = uint32_t;
  static constexpr Id none = UINT32_MAX;
  struct Node {
    const Voxel* voxel;
    VoxelKey key, low, high;
    Id child[2]{none, none};
    uint32_t size = 1, live = 1;
    uint8_t axis = 0;
  };
  [[nodiscard]] uint32_t size(Id id) const { return id == none ? 0 : nodes_[id].size; }
  [[nodiscard]] uint32_t live(Id id) const { return id == none ? 0 : nodes_[id].live; }
  Id allocate(const VoxelNeighbor& cell, uint8_t axis);
  Id build(std::span<VoxelNeighbor> cells);
  void collect(Id id, std::vector<VoxelNeighbor>& cells);
  Id edit(Id id, const VoxelNeighbor& cell, uint8_t axis);
  void search(Id id, const VoxelKey& center, int64_t radius, std::vector<VoxelNeighbor>& result) const;

  std::vector<Node> nodes_;
  Id root_ = none;
  Id free_ = none;
};

}  // namespace atlas::slam
