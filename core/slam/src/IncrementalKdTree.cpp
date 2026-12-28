#include "IncrementalKdTree.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <tuple>

namespace atlas::slam {
namespace {

void include(VoxelKey& low, VoxelKey& high, const VoxelKey& p) {
  low.x = std::min(low.x, p.x); low.y = std::min(low.y, p.y); low.z = std::min(low.z, p.z);
  high.x = std::max(high.x, p.x); high.y = std::max(high.y, p.y); high.z = std::max(high.z, p.z);
}

int32_t coordinate(const VoxelKey& p, uint8_t axis) {
  return axis == 0 ? p.x : axis == 1 ? p.y : p.z;
}

// A total order keeps points on the splitting plane reachable during updates.
bool before(const VoxelKey& a, const VoxelKey& b, uint8_t axis) {
  const auto x = coordinate(a, axis), y = coordinate(b, axis);
  return x == y ? std::tie(a.z, a.y, a.x) < std::tie(b.z, b.y, b.x) : x < y;
}

}  // namespace

IncrementalKdTree::IncrementalKdTree(const SparseVoxelMap& map) {
  std::vector<VoxelNeighbor> cells;
  cells.reserve(map.voxel_count());
  for (const auto& [key, block] : map.blocks()) {
    for (uint16_t i = 0; i < kVoxelsPerBlock; ++i) {
      const auto& voxel = block.voxels[i];
      if (voxel.hit_count) cells.push_back({SparseVoxelMap::key_for_address({key, i}).value(), &voxel});
    }
  }
  nodes_.reserve(cells.size());
  root_ = build(cells);
}

IncrementalKdTree::Id IncrementalKdTree::allocate(const VoxelNeighbor& cell, uint8_t axis) {
  Node node{cell.voxel, cell.key, cell.key, cell.key};
  node.axis = axis;
  if (free_ != none) {
    const Id id = free_;
    free_ = nodes_[id].child[0];
    nodes_[id] = node;
    return id;
  }
  if (nodes_.size() >= none) throw std::length_error("Incremental kd-tree exhausted node ids");
  nodes_.push_back(node);
  return static_cast<Id>(nodes_.size() - 1);
}

IncrementalKdTree::Id IncrementalKdTree::build(std::span<VoxelNeighbor> cells) {
  if (cells.empty()) return none;
  auto low = cells.front().key, high = low;
  for (const auto& cell : cells) include(low, high, cell.key);
  const int64_t dx = int64_t(high.x) - low.x, dy = int64_t(high.y) - low.y, dz = int64_t(high.z) - low.z;
  const uint8_t axis = dz > std::max(dx, dy) ? 2 : dy > dx ? 1 : 0;
  const size_t mid = cells.size() / 2;
  std::nth_element(cells.begin(), cells.begin() + mid, cells.end(), [axis](const auto& a, const auto& b) {
    return before(a.key, b.key, axis);
  });
  const Id id = allocate(cells[mid], axis);
  nodes_[id].low = low;
  nodes_[id].high = high;
  nodes_[id].size = nodes_[id].live = static_cast<uint32_t>(cells.size());
  nodes_[id].child[0] = build(cells.first(mid));
  nodes_[id].child[1] = build(cells.subspan(mid + 1));
  return id;
}

void IncrementalKdTree::collect(Id id, std::vector<VoxelNeighbor>& cells) {
  if (id == none) return;
  auto& node = nodes_[id];
  if (node.voxel) cells.push_back({node.key, node.voxel});
  collect(node.child[0], cells);
  collect(node.child[1], cells);
  node.child[0] = free_;
  free_ = id;
}

IncrementalKdTree::Id IncrementalKdTree::edit(Id id, const VoxelNeighbor& cell, uint8_t axis) {
  if (id == none) return cell.voxel ? allocate(cell, axis) : none;
  if (nodes_[id].key == cell.key) {
    nodes_[id].voxel = cell.voxel;
  } else {
    const auto split = nodes_[id].axis;
    const unsigned side = before(cell.key, nodes_[id].key, split) ? 0 : 1;
    // The recursive insertion may reallocate the pool. Retain only indices.
    const Id child = edit(nodes_[id].child[side], cell, (split + 1) % 3);
    nodes_[id].child[side] = child;
  }
  auto& node = nodes_[id];
  const Id left = node.child[0], right = node.child[1];
  node.size = 1 + size(left) + size(right);
  node.live = (node.voxel != nullptr) + live(left) + live(right);
  if (cell.voxel) include(node.low, node.high, cell.key);
  // Loose bounds after erasure remain conservative until the next rebuild.
  const bool sparse = uint64_t(node.live) * 3 < uint64_t(node.size) * 2;
  const bool skewed = node.size >= 8 &&
      uint64_t(std::max(size(left), size(right))) * 4 > uint64_t(node.size) * 3;
  if (!sparse && !skewed) return id;
  std::vector<VoxelNeighbor> cells;
  cells.reserve(node.live);
  collect(id, cells);
  return build(cells);
}

void IncrementalKdTree::update(const VoxelKey& key, const Voxel* voxel) {
  root_ = edit(root_, {key, voxel}, 0);
}

void IncrementalKdTree::search(Id id, const VoxelKey& center, int64_t radius,
                               std::vector<VoxelNeighbor>& result) const {
  if (id == none) return;
  const auto& n = nodes_[id];
  if (int64_t(n.low.x) - center.x > radius || int64_t(center.x) - n.high.x > radius ||
      int64_t(n.low.y) - center.y > radius || int64_t(center.y) - n.high.y > radius ||
      int64_t(n.low.z) - center.z > radius || int64_t(center.z) - n.high.z > radius) return;
  if (n.voxel && std::abs(int64_t(n.key.x) - center.x) <= radius &&
      std::abs(int64_t(n.key.y) - center.y) <= radius &&
      std::abs(int64_t(n.key.z) - center.z) <= radius)
    result.push_back({n.key, n.voxel});
  search(n.child[0], center, radius, result);
  search(n.child[1], center, radius, result);
}

std::vector<VoxelNeighbor> IncrementalKdTree::neighbors(const VoxelKey& center, uint32_t radius) const {
  std::vector<VoxelNeighbor> result;
  search(root_, center, radius, result);
  // Preserve the hash implementation's order, including equal-distance ties.
  std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) {
    return std::tie(a.key.z, a.key.y, a.key.x) < std::tie(b.key.z, b.key.y, b.key.x);
  });
  return result;
}

}  // namespace atlas::slam
