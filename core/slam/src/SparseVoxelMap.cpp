#include <atlas/slam/SparseVoxelMap.hpp>
#include "IncrementalKdTree.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace atlas::slam {
namespace {

uint64_t mix(uint64_t value) noexcept {
  value += 0x9e3779b97f4a7c15ULL;
  value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31U);
}

size_t hash_coordinates(int32_t x, int32_t y, int32_t z) noexcept {
  // Unsigned conversions have defined behavior for negative coordinates.
  return static_cast<size_t>(mix(mix(static_cast<uint32_t>(x)) ^
      mix(static_cast<uint32_t>(y) + 0x517cc1b727220a95ULL) ^
      mix(static_cast<uint32_t>(z) + 0x6eed0e9da4d94a4fULL)));
}

bool is_finite(const MapPoint& point) noexcept {
  return std::isfinite(point.x_m) && std::isfinite(point.y_m) && std::isfinite(point.z_m);
}

std::optional<int32_t> cell_index(double coordinate, double cell_size) noexcept {
  const double cell = std::floor(coordinate / cell_size);
  if (!std::isfinite(cell) || cell < std::numeric_limits<int32_t>::min() ||
      cell > std::numeric_limits<int32_t>::max()) return std::nullopt;
  return static_cast<int32_t>(cell);
}

int32_t block_index(int32_t cell) noexcept {
  // C++ integer division truncates toward zero; the grid needs floor division.
  return cell / kVoxelBlockSide - (cell % kVoxelBlockSide < 0 ? 1 : 0);
}

void validate_bounds(const std::optional<MapBounds>& bounds) {
  if (bounds && !bounds->is_valid())
    throw std::invalid_argument("SparseVoxelMap bounds must be a finite non-empty box");
}

}  // namespace

SparseVoxelMap::KdCache::KdCache() = default;
SparseVoxelMap::KdCache::~KdCache() = default;
SparseVoxelMap::KdCache::KdCache(KdCache&&) noexcept = default;
SparseVoxelMap::KdCache& SparseVoxelMap::KdCache::operator=(KdCache&&) noexcept = default;
SparseVoxelMap::KdCache::KdCache(const KdCache&) {}
SparseVoxelMap::KdCache& SparseVoxelMap::KdCache::operator=(const KdCache&) {
  index.reset();
  return *this;
}

void SparseVoxelMap::update_index(const VoxelKey& key, const Voxel* voxel) {
  // Geometry is already committed. Drop a failed cache and let the next
  // indexed query rebuild it, preserving insert/erase and notification semantics.
  try {
    kd_.index->update(key, voxel);
  } catch (const std::bad_alloc&) {
    kd_.index.reset();
  } catch (const std::length_error&) {
    kd_.index.reset();
  }
}

VoxelRows::VoxelRows(const VoxelRows& other) {
  for (size_t i = 0; i < rows_.size(); ++i)
    if (other.rows_[i]) rows_[i] = std::make_unique<Row>(*other.rows_[i]);
}

VoxelRows& VoxelRows::operator=(VoxelRows other) noexcept {
  rows_.swap(other.rows_);
  return *this;
}

Voxel& VoxelRows::ensure(size_t index) {
  auto& row = rows_[index / kVoxelBlockSide];
  if (!row) row = std::make_unique<Row>();
  return (*row)[index % kVoxelBlockSide];
}

bool VoxelRows::release_if_empty(size_t index) noexcept {
  auto& row = rows_[index / kVoxelBlockSide];
  if (!row || std::any_of(row->begin(), row->end(), [](const Voxel& voxel) {
        return voxel.hit_count != 0;
      })) return false;
  row.reset();
  return true;
}

size_t VoxelKeyHash::operator()(const VoxelKey& key) const noexcept {
  return hash_coordinates(key.x, key.y, key.z);
}

size_t BlockKeyHash::operator()(const BlockKey& key) const noexcept {
  return hash_coordinates(key.x, key.y, key.z);
}

bool MapBounds::is_valid() const noexcept {
  return std::isfinite(min_x_m) && std::isfinite(min_y_m) && std::isfinite(min_z_m) &&
         std::isfinite(max_x_m) && std::isfinite(max_y_m) && std::isfinite(max_z_m) &&
         min_x_m < max_x_m && min_y_m < max_y_m && min_z_m < max_z_m &&
         std::isfinite(max_x_m - min_x_m) && std::isfinite(max_y_m - min_y_m) &&
         std::isfinite(max_z_m - min_z_m);
}

bool MapBounds::contains(const MapPoint& point) const noexcept {
  return point.x_m >= min_x_m && point.x_m < max_x_m && point.y_m >= min_y_m &&
         point.y_m < max_y_m && point.z_m >= min_z_m && point.z_m < max_z_m;
}

std::array<double, 3> MapBounds::dimensions_m() const noexcept {
  return {max_x_m - min_x_m, max_y_m - min_y_m, max_z_m - min_z_m};
}

SparseVoxelMap::SparseVoxelMap(SparseVoxelMapConfig config) : config_(std::move(config)) {
  if (!std::isfinite(config_.voxel_size_m) ||
      config_.voxel_size_m < std::numeric_limits<double>::min() ||
      !std::isfinite(config_.voxel_size_m * 2147483648.0))
    throw std::invalid_argument("SparseVoxelMap voxel_size_m must be normal, positive and give a finite grid");
  if (config_.max_samples_per_voxel == 0 ||
      config_.max_samples_per_voxel > std::vector<MapPoint>{}.max_size())
    throw std::invalid_argument("SparseVoxelMap requires a positive bounded sample capacity");
  validate_bounds(config_.bounds);
}

void SparseVoxelMap::require_revision_capacity() const {
  if (revision_ == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("SparseVoxelMap revision exhausted");
}

void SparseVoxelMap::set_bounds(std::optional<MapBounds> bounds) {
  validate_bounds(bounds);
  require_revision_capacity();
  config_.bounds = bounds;
  ++revision_;
  bounds_changed_pending_ = true;
}

std::optional<VoxelKey> SparseVoxelMap::voxel_key_for(const MapPoint& point) const noexcept {
  if (!is_finite(point)) return std::nullopt;
  const auto x = cell_index(point.x_m, config_.voxel_size_m);
  const auto y = cell_index(point.y_m, config_.voxel_size_m);
  const auto z = cell_index(point.z_m, config_.voxel_size_m);
  if (!x || !y || !z) return std::nullopt;
  return VoxelKey{*x, *y, *z};
}

VoxelAddress SparseVoxelMap::address_for(const VoxelKey& key) noexcept {
  const BlockKey block{block_index(key.x), block_index(key.y), block_index(key.z)};
  const auto x = key.x - block.x * kVoxelBlockSide;
  const auto y = key.y - block.y * kVoxelBlockSide;
  const auto z = key.z - block.z * kVoxelBlockSide;
  return {block, static_cast<uint16_t>(x + 8 * y + 64 * z)};
}

std::optional<VoxelKey> SparseVoxelMap::key_for_address(const VoxelAddress& address) noexcept {
  if (address.local_index >= kVoxelsPerBlock) return std::nullopt;
  const int64_t x = static_cast<int64_t>(address.block.x) * 8 + address.local_index % 8;
  const int64_t y = static_cast<int64_t>(address.block.y) * 8 + (address.local_index / 8) % 8;
  const int64_t z = static_cast<int64_t>(address.block.z) * 8 + address.local_index / 64;
  if (x < INT32_MIN || x > INT32_MAX || y < INT32_MIN || y > INT32_MAX ||
      z < INT32_MIN || z > INT32_MAX) return std::nullopt;
  return VoxelKey{static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z)};
}

MapBounds SparseVoxelMap::voxel_bounds(const VoxelKey& key) const noexcept {
  const double s = config_.voxel_size_m;
  return {key.x * s, key.y * s, key.z * s,
          (static_cast<double>(key.x) + 1.0) * s,
          (static_cast<double>(key.y) + 1.0) * s,
          (static_cast<double>(key.z) + 1.0) * s};
}

MapPoint SparseVoxelMap::voxel_center(const VoxelKey& key) const noexcept {
  const double s = config_.voxel_size_m;
  return {.x_m = (static_cast<double>(key.x) + 0.5) * s,
          .y_m = (static_cast<double>(key.y) + 0.5) * s,
          .z_m = (static_cast<double>(key.z) + 0.5) * s};
}

VoxelInsertResult SparseVoxelMap::insert(const MapPoint& point) {
  if (!is_finite(point)) return VoxelInsertResult::InvalidPoint;
  if (config_.bounds && !config_.bounds->contains(point)) return VoxelInsertResult::OutsideBounds;
  const auto key = voxel_key_for(point);
  if (!key) return VoxelInsertResult::CoordinateOutOfRange;
  require_revision_capacity();

  const auto address = address_for(*key);
  auto [iterator, new_block] = blocks_.try_emplace(address.block);
  auto& block = iterator->second;
  const bool new_row = !block.voxels.has_row(address.local_index);
  // Queue before changing geometry, then roll back if sample allocation fails.
  // Existing blocks preserve content and notifications on allocation failure.
  const bool queue_change = !block.change_pending && !removed_blocks_.contains(address.block);
  bool queued = false;
  Voxel* slot = nullptr;
  try {
    if (queue_change) {
      pending_blocks_.push_back(address.block);
      queued = true;
    }
    slot = &block.voxels.ensure(address.local_index);
    if (slot->samples.size() < config_.max_samples_per_voxel) {
      slot->samples.push_back(point);
    } else {
      slot->samples[slot->hit_count % config_.max_samples_per_voxel] = point;
    }
  } catch (...) {
    if (queued) pending_blocks_.pop_back();
    if (new_row) block.voxels.release_if_empty(address.local_index);
    if (new_block) blocks_.erase(iterator);
    throw;
  }
  if (new_row) ++allocated_rows_;
  if (slot->hit_count == 0) {
    ++voxel_count_;
    ++block.occupied_voxel_count;
  }
  ++slot->hit_count;
  ++accepted_hit_count_;
  block.revision = ++revision_;
  block.change_pending = true;
  removed_blocks_.erase(address.block);
  if (kd_.index && slot->hit_count == 1) update_index(*key, slot);
  return VoxelInsertResult::Inserted;
}

void SparseVoxelMap::replace_samples(const VoxelKey& key, std::vector<MapPoint> samples) {
  const auto address = address_for(key);
  auto it = blocks_.find(address.block);
  auto& block = it->second;
  auto& voxel = block.voxels.ensure(address.local_index);
  require_revision_capacity();
  const bool remove_block = samples.empty() && block.occupied_voxel_count == 1;
  if (remove_block) removed_blocks_.emplace(address.block, revision_ + 1);
  try {
    if (!block.change_pending) pending_blocks_.push_back(address.block);
  } catch (...) {
    if (remove_block) removed_blocks_.erase(address.block);
    throw;
  }
  accepted_hit_count_ -= voxel.hit_count;
  voxel.samples = std::move(samples);
  voxel.hit_count = voxel.samples.size();
  accepted_hit_count_ += voxel.hit_count;
  if (!voxel.hit_count) {
    --voxel_count_;
    --block.occupied_voxel_count;
    if (kd_.index) update_index(key, nullptr);
    if (block.voxels.release_if_empty(address.local_index)) --allocated_rows_;
  }
  block.revision = ++revision_;
  block.change_pending = true;
  if (remove_block) blocks_.erase(it);
}

bool SparseVoxelMap::erase(const VoxelKey& key) {
  if (!find(key)) return false;
  replace_samples(key, {});
  return true;
}

size_t SparseVoxelMap::erase_samples(const VoxelKey& key,
                                    const std::function<bool(const MapPoint&)>& predicate) {
  const auto* voxel = find(key);
  if (!voxel) return 0;
  std::vector<MapPoint> survivors;
  survivors.reserve(voxel->samples.size());
  for (const auto& point : voxel->samples)
    if (!predicate(point)) survivors.push_back(point);
  const size_t removed = voxel->samples.size() - survivors.size();
  if (removed) replace_samples(key, std::move(survivors));
  return removed;
}

const VoxelBlock* SparseVoxelMap::find_block(const BlockKey& key) const noexcept {
  const auto iterator = blocks_.find(key);
  return iterator == blocks_.end() ? nullptr : &iterator->second;
}

const Voxel* SparseVoxelMap::find(const VoxelKey& key) const noexcept {
  const auto address = address_for(key);
  const auto* block = find_block(address.block);
  if (!block) return nullptr;
  const auto& voxel = block->voxels[address.local_index];
  return voxel.hit_count == 0 ? nullptr : &voxel;
}

const Voxel* SparseVoxelMap::find_at(const MapPoint& point) const noexcept {
  const auto key = voxel_key_for(point);
  return key ? find(*key) : nullptr;
}

std::vector<VoxelNeighbor> SparseVoxelMap::neighbors(const VoxelKey& center, uint32_t radius) const {
  if (radius > 8) throw std::invalid_argument("SparseVoxelMap neighborhood radius must be <=8");
  std::vector<VoxelNeighbor> result;
  const int64_t r = radius;
  const VoxelKey first{
      static_cast<int32_t>(std::max<int64_t>(INT32_MIN, static_cast<int64_t>(center.x) - r)),
      static_cast<int32_t>(std::max<int64_t>(INT32_MIN, static_cast<int64_t>(center.y) - r)),
      static_cast<int32_t>(std::max<int64_t>(INT32_MIN, static_cast<int64_t>(center.z) - r))};
  const VoxelKey last{
      static_cast<int32_t>(std::min<int64_t>(INT32_MAX, static_cast<int64_t>(center.x) + r)),
      static_cast<int32_t>(std::min<int64_t>(INT32_MAX, static_cast<int64_t>(center.y) + r)),
      static_cast<int32_t>(std::min<int64_t>(INT32_MAX, static_cast<int64_t>(center.z) + r))};
  const auto first_block = address_for(first).block, last_block = address_for(last).block;
  const size_t nx = static_cast<size_t>(last_block.x - first_block.x + 1);
  const size_t ny = static_cast<size_t>(last_block.y - first_block.y + 1);
  // A radius of at most eight spans at most three blocks on each axis. Cache
  // only this query: mutations between queries must be immediately observable.
  // For the usual radius two this replaces 125 hash lookups with at most eight.
  std::array<const VoxelBlock*, 27> blocks{};
  size_t index = 0;
  for (int32_t z = first_block.z; z <= last_block.z; ++z)
    for (int32_t y = first_block.y; y <= last_block.y; ++y)
      for (int32_t x = first_block.x; x <= last_block.x; ++x)
        blocks[index++] = find_block({x, y, z});

  // Keep the original z/y/x neighbor order, including across block boundaries.
  // Registration tie-breaking and floating-point fits rely on that order.
  for (int64_t z = first.z; z <= last.z; ++z) {
    const auto bz = block_index(static_cast<int32_t>(z));
    const size_t z_block = static_cast<size_t>(bz - first_block.z) * nx * ny;
    const size_t z_local = static_cast<size_t>(z - static_cast<int64_t>(bz) * 8) * 64;
    for (int64_t y = first.y; y <= last.y; ++y) {
      const auto by = block_index(static_cast<int32_t>(y));
      const size_t yz_block = z_block + static_cast<size_t>(by - first_block.y) * nx;
      const size_t yz_local = z_local + static_cast<size_t>(y - static_cast<int64_t>(by) * 8) * 8;
      for (int64_t x = first.x; x <= last.x; ++x) {
        const auto bx = block_index(static_cast<int32_t>(x));
        const auto* block = blocks[yz_block + static_cast<size_t>(bx - first_block.x)];
        if (!block) continue;
        const auto& voxel = block->voxels[yz_local + static_cast<size_t>(x - static_cast<int64_t>(bx) * 8)];
        const VoxelKey key{static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z)};
        if (voxel.hit_count != 0) result.push_back({key, &voxel});
      }
    }
  }
  return result;
}

std::vector<VoxelNeighbor> SparseVoxelMap::kd_neighbors(const VoxelKey& center, uint32_t radius) const {
  if (radius > 8) throw std::invalid_argument("SparseVoxelMap neighborhood radius must be <=8");
  if (!kd_.index) kd_.index = std::make_unique<IncrementalKdTree>(*this);
  return kd_.index->neighbors(center, radius);
}

MapChanges SparseVoxelMap::take_changes() {
  MapChanges result{revision_, reset_pending_, bounds_changed_pending_, {}};
  result.blocks.reserve(pending_blocks_.size());
  for (const auto& key : pending_blocks_) {
    const auto it = blocks_.find(key);
    if (it == blocks_.end()) result.blocks.push_back({key, removed_blocks_.at(key), true});
    else {
      result.blocks.push_back({key, it->second.revision, false});
      it->second.change_pending = false;
    }
  }
  pending_blocks_.clear();
  removed_blocks_.clear();
  reset_pending_ = false;
  bounds_changed_pending_ = false;
  return result;
}

VoxelMapMemoryStats SparseVoxelMap::memory_stats() const noexcept {
  VoxelMapMemoryStats result;
  result.block_count = blocks_.size();
  result.occupied_voxel_count = voxel_count_;
  result.allocated_voxel_slots = allocated_rows_ * kVoxelBlockSide;
  result.block_storage_bytes = block_storage_bytes();
  for (const auto& [key, block] : blocks_) {
    (void)key;
    for (const auto& voxel : block.voxels) {
      result.retained_sample_count += voxel.samples.size();
      result.sample_capacity_bytes += voxel.samples.capacity() * sizeof(MapPoint);
    }
  }
  result.kd_index_bytes = kd_.index ? kd_.index->estimated_bytes() : 0;
  result.estimated_bytes = sizeof(*this) + result.kd_index_bytes + result.block_storage_bytes + result.sample_capacity_bytes +
      blocks_.bucket_count() * sizeof(void*) + pending_blocks_.capacity() * sizeof(BlockKey);
  result.estimated_bytes += removed_blocks_.bucket_count() * sizeof(void*) +
      removed_blocks_.size() * sizeof(decltype(removed_blocks_)::value_type);
  return result;
}

void SparseVoxelMap::reserve_blocks(size_t block_capacity) { blocks_.reserve(block_capacity); }

void SparseVoxelMap::clear() {
  require_revision_capacity();
  kd_.index.reset();
  blocks_.clear();
  pending_blocks_.clear();
  removed_blocks_.clear();
  voxel_count_ = 0;
  allocated_rows_ = 0;
  accepted_hit_count_ = 0;
  ++revision_;
  reset_pending_ = true;
}

}  // namespace atlas::slam
