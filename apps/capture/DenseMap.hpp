#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_map>

namespace atlas::dense {

using Millimetres = std::array<int32_t, 3>;

// Each stable 50 mm cell owns eight 25 mm children. At priority locations
// allocate a second level lazily. The first level retains its original
// three-scan confirmation even when no individual finer cell has support.
class DenseMap {
  // Codes from adaptive.py identify mutually exclusive sources of detail.
  // All nonzero codes share the same spatial resolution and evidence rules.
  static constexpr int32_t region_rank = 2, yolo_rank = 3;

  struct Sample {
    uint8_t x, y, z, intensity;
    int distance2(const Sample& p) const {
      const int dx = x - p.x, dy = y - p.y, dz = z - p.z;
      return dx * dx + dy * dy + dz * dz;
    }
    Millimetres position(slam::VoxelKey key) const {
      return {static_cast<int32_t>(int64_t(key.x) * 50 + x),
              static_cast<int32_t>(int64_t(key.y) * 50 + y),
              static_cast<int32_t>(int64_t(key.z) * 50 + z)};
    }
    size_t child() const { return x / 25 + 2 * (y / 25) + 4 * (z / 25); }
    // 12.5 mm boundaries in half-millimetre units, no rounding to 12 or 13.
    size_t leaf() const {
      return (2 * x / 25 % 2) + 2 * (2 * y / 25 % 2) + 4 * (2 * z / 25 % 2);
    }
  };
  struct Evidence {
    uint32_t last = 0;
    Sample first{}, second{};
    static constexpr uint32_t finished = UINT32_MAX;

    // At most one return per scan, never across tracking gaps. The medoid
    // of three observations is the one opposite the longest side.
    const Sample* accept(const Sample& sample, uint32_t scan, uint32_t segment_start) {
      if (last >= scan) return nullptr;
      if (!last || last < segment_start || scan - last > 10) {
        first = sample;
        second.x = 255; // valid offsets are 0..49
        last = scan;
        return nullptr;
      }
      if (second.x == 255) {
        second = sample;
        last = scan;
        return nullptr;
      }
      last = finished;
      const int ab = first.distance2(second), ac = first.distance2(sample), bc = second.distance2(sample);
      return ab >= ac && ab >= bc ? &sample : ac >= bc ? &second : &first;
    }
  };
  using Octants = std::array<Evidence, 8>;
  struct Detail {
    uint8_t rank = 0;
    std::array<std::unique_ptr<Octants>, 8> branches;
    Evidence& leaf(const Sample& p) {
      auto& branch = branches[p.child()];
      if (!branch) branch = std::make_unique<Octants>();
      return (*branch)[p.leaf()];
    }
  };
  struct Block {
    Octants coarse;
    std::unique_ptr<Detail> detail;
  };
  std::unordered_map<slam::VoxelKey, Block, slam::VoxelKeyHash> cells_;

  static int32_t floor_cell(int32_t mm) { return mm / 50 - (mm % 50 < 0); }
  static slam::VoxelKey key(const Millimetres& p) {
    return {floor_cell(p[0]), floor_cell(p[1]), floor_cell(p[2])};
  }
  static uint8_t offset(int32_t mm) { return static_cast<uint8_t>((mm % 50 + 50) % 50); }

 public:
  struct Example {
    std::array<Millimetres, 3> points;
    std::array<uint8_t, 3> intensities;
    int selected;
  };
  struct Stats {
    size_t geometry_cells = 0, region_cells = 0, yolo_cells = 0;
    size_t geometry_added = 0, region_added = 0, yolo_added = 0;
    std::optional<Example> example;
  };
  const Stats& stats() const { return stats_; }
  size_t size() const { return cells_.size(); }

  void seed(const Millimetres& p, int32_t rank = 0) {
    if (rank < 0 || rank > yolo_rank) throw std::runtime_error("Invalid refinement priority");
    auto [it, inserted] = cells_.try_emplace(key(p));
    auto& block = it->second;
    if (inserted && rank) {
      block.detail = std::make_unique<Detail>();
      block.detail->rank = static_cast<uint8_t>(rank);
      if (rank == yolo_rank) ++stats_.yolo_cells;
      else if (rank == region_rank) ++stats_.region_cells;
      else ++stats_.geometry_cells;
    }
    if ((block.detail ? block.detail->rank : 0) != rank)
      throw std::runtime_error("Inconsistent priority within a 50 mm cell");
    const Sample sample{offset(p[0]), offset(p[1]), offset(p[2]), 0};
    block.coarse[sample.child()].last = Evidence::finished;
    if (block.detail) block.detail->leaf(sample).last = Evidence::finished;
  }

  template<class Emit>
  void observe(const Millimetres& p, uint8_t intensity, uint32_t scan,
               uint32_t segment_start, Emit emit) {
    const auto cell = key(p);
    const auto it = cells_.find(cell);
    if (it == cells_.end()) return;
    const Sample sample{offset(p[0]), offset(p[1]), offset(p[2]), intensity};
    auto& block = it->second;
    auto* detail = block.detail.get();
    if (const auto* best = block.coarse[sample.child()].accept(sample, scan, segment_start)) {
      // This sample already represents one fine leaf, including when both
      // levels reach their third observation during the very same scan.
      if (detail) detail->leaf(*best).last = Evidence::finished;
      emit(best->position(cell), best->intensity, detail ? detail->rank : 0);
    }
    if (!detail) return;
    auto& leaf = detail->leaf(sample);
    if (const auto* best = leaf.accept(sample, scan, segment_start)) {
      if (detail->rank == yolo_rank) ++stats_.yolo_added;
      else if (detail->rank == region_rank) ++stats_.region_added;
      else ++stats_.geometry_added;
      if (!stats_.example && leaf.first.distance2(leaf.second) && leaf.first.distance2(sample) &&
          leaf.second.distance2(sample)) {
        stats_.example = Example{
            {leaf.first.position(cell), leaf.second.position(cell), sample.position(cell)},
            {leaf.first.intensity, leaf.second.intensity, sample.intensity},
            best == &leaf.first ? 0 : best == &leaf.second ? 1 : 2};
      }
      emit(best->position(cell), best->intensity, detail->rank);
    }
  }

 private:
  Stats stats_;
};

}  // namespace atlas::dense
