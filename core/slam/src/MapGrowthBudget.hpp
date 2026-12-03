#pragma once

#include <atlas/slam/SparseVoxelMap.hpp>
#include <string>
#include <unordered_map>

namespace atlas::slam {

/// Preflight a scan before inserting any geometry. A new row or block is
/// charged once even when many returns from the scan occupy it.
class MapGrowthBudget {
 public:
  MapGrowthBudget(const SparseVoxelMap& map, size_t blocks, size_t bytes)
      : map_(map), block_limit_(blocks), byte_limit_(bytes) {}

  bool fits_worst_case(size_t points) const {
    const auto bytes = map_.block_storage_bytes();
    return map_.block_count() <= block_limit_ && bytes <= byte_limit_ &&
        points <= block_limit_ - map_.block_count() &&
        points <= (byte_limit_ - bytes) /
            (SparseVoxelMap::kResidentBlockBytes + SparseVoxelMap::kVoxelRowBytes);
  }

  void include(const VoxelKey& key) {
    const auto address = SparseVoxelMap::address_for(key);
    const auto* block = map_.find_block(address.block);
    if (block && block->voxels.has_row(address.local_index)) return;
    auto [it, first] = rows_.try_emplace(address.block, 0);
    if (first && !block) ++new_blocks_;
    const auto bit = uint64_t{1} << (address.local_index / kVoxelBlockSide);
    if (!(it->second & bit)) {
      it->second |= bit;
      ++new_rows_;
    }
  }

  bool fits() const { return blocks_needed() <= block_limit_ && bytes_needed() <= byte_limit_; }

  std::string failure(const char* name) const {
    return std::string(name) + " map capacity exceeded: scan requires " +
        std::to_string(blocks_needed()) + "/" + std::to_string(block_limit_) +
        " blocks and " + std::to_string(bytes_needed()) + "/" + std::to_string(byte_limit_) +
        " bytes of block storage; save and start a new session";
  }

 private:
  size_t blocks_needed() const { return map_.block_count() + new_blocks_; }
  size_t bytes_needed() const {
    return map_.block_storage_bytes() + new_blocks_ * SparseVoxelMap::kResidentBlockBytes +
        new_rows_ * SparseVoxelMap::kVoxelRowBytes;
  }
  const SparseVoxelMap& map_;
  size_t block_limit_, byte_limit_, new_blocks_ = 0, new_rows_ = 0;
  std::unordered_map<BlockKey, uint64_t, BlockKeyHash> rows_;
};

}  // namespace atlas::slam
