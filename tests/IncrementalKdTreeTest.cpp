#include "StorageTestSupport.hpp"
#include "VoxelRegistration.hpp"

#include <iostream>
#include <random>
#include <utility>

namespace {
using namespace atlas;
using namespace atlas::slam;

void compare(const SparseVoxelMap& map, VoxelKey center, uint32_t radius) {
  const auto expected = map.neighbors(center, radius);
  const auto actual = map.kd_neighbors(center, radius);
  REQUIRE(actual.size() == expected.size());
  for (size_t i = 0; i < actual.size(); ++i) {
    REQUIRE(actual[i].key == expected[i].key);
    REQUIRE(actual[i].voxel == expected[i].voxel);
  }
}

void edits_match_hash() {
  SparseVoxelMap map({.voxel_size_m = 1., .max_samples_per_voxel = 3});
  REQUIRE(map.memory_stats().kd_index_bytes == 0);
  compare(map, {}, 0);
  REQUIRE(map.memory_stats().kd_index_bytes > 0);
  rejects([&] { (void)map.kd_neighbors({}, 9); });

  // Ordered insertions induce skew. Deleting most of the line then forces
  // compaction and reuses pool entries for subsequent insertions.
  for (int x = -1024; x < 1024; ++x)
    REQUIRE(map.insert(map.voxel_center({x, -7, 0})) == VoxelInsertResult::Inserted);
  for (int x = -1024; x < 1024; x += 8) compare(map, {x, -7, 0}, 8);
  for (int x = -1024; x < 1024; ++x)
    if (x % 5) REQUIRE(map.erase({x, -7, 0}));
  for (int x = -1024; x < 1024; x += 8) compare(map, {x, -7, 0}, 8);

  std::mt19937 random(8611);
  std::uniform_int_distribution<int> coord(-10, 10);
  for (size_t i = 0; i < 6000; ++i) {
    const VoxelKey key{coord(random), coord(random), coord(random)};
    if (i % 4 == 0) map.erase(key);
    else REQUIRE(map.insert(map.voxel_center(key)) == VoxelInsertResult::Inserted);
    if (i % 17 == 0) compare(map, key, i % 9);
    if (i % 50 == 0) (void)map.take_changes();
  }
  for (int32_t x : {INT32_MIN, INT32_MAX}) {
    const VoxelKey edge{x, x, x};
    REQUIRE(map.insert(map.voxel_center(edge)) == VoxelInsertResult::Inserted);
    compare(map, edge, 8);
    REQUIRE(map.erase(edge));
    compare(map, edge, 8);
  }

  const VoxelKey cell{100, 2, 3};
  for (int i = 0; i < 5; ++i) {
    auto sample = map.voxel_center(cell);
    sample.reflectivity = static_cast<uint8_t>(i);
    REQUIRE(map.insert(sample) == VoxelInsertResult::Inserted);
  }
  REQUIRE(map.erase_samples(cell, [](const MapPoint& p) { return p.reflectivity == 3; }) == 1);
  compare(map, cell, 0);
  REQUIRE(map.erase_samples(cell, [](const MapPoint&) { return true; }) == 2);
  compare(map, cell, 0);
  REQUIRE(map.insert(map.voxel_center(cell)) == VoxelInsertResult::Inserted);
  compare(map, cell, 0);
  const auto revision = map.revision();
  (void)map.take_changes();
  compare(map, {}, 8);
  REQUIRE(map.take_changes().blocks.empty() && map.revision() == revision);

  SparseVoxelMap copy(map);
  REQUIRE(copy.memory_stats().kd_index_bytes == 0);
  compare(copy, {}, 8);
  copy = map;
  map.clear();
  REQUIRE(map.memory_stats().kd_index_bytes == 0);
  compare(map, {}, 8);
  compare(copy, {}, 8);
  auto moved = std::move(copy);
  compare(moved, {}, 8);
  map = std::move(moved);
  compare(map, {}, 8);
  REQUIRE(map.erase(cell));
  compare(map, cell, 0);
}

void same_registration() {
  SparseVoxelMap map({.voxel_size_m = 0.2, .max_samples_per_voxel = 8});
  std::vector<sensors::LidarPoint> scan;
  auto add = [&](double x, double y, double z) {
    REQUIRE(map.insert({x, y, z}) == VoxelInsertResult::Inserted);
    scan.push_back({.x_m = float(x - .07), .y_m = float(y + .04), .z_m = float(z - .03)});
  };
  for (int i = -12; i <= 12; ++i) for (int j = -12; j <= 12; ++j) {
    add(.2 * i, .2 * j, -1.4);
    add(3., .2 * i, .2 * j + 1.);
    add(.2 * i, 3., .2 * j + 1.);
  }
  const VoxelRegistration hash;
  const VoxelRegistration kd({.search_backend = RegistrationSearchBackend::IncrementalKdTree});
  const auto revision = map.revision();
  for (bool stable : {false, true}) {
    const auto a = stable ? hash.align_stable(scan, {}, map) : hash.align(scan, {}, map);
    if (!stable) REQUIRE(map.memory_stats().kd_index_bytes == 0);
    const auto b = stable ? kd.align_stable(scan, {}, map) : kd.align(scan, {}, map);
    REQUIRE(map.memory_stats().kd_index_bytes > 0);
    REQUIRE(a.accepted && b.accepted);
    REQUIRE(a.iterations == b.iterations && a.correspondences == b.correspondences);
    REQUIRE(a.rmse_m == b.rmse_m && a.condition_number == b.condition_number);
    REQUIRE(a.pose.x_m == b.pose.x_m && a.pose.y_m == b.pose.y_m && a.pose.z_m == b.pose.z_m);
    REQUIRE(a.pose.qx == b.pose.qx && a.pose.qy == b.pose.qy &&
            a.pose.qz == b.pose.qz && a.pose.qw == b.pose.qw);
  }
  REQUIRE(map.revision() == revision);
}

}  // namespace

int main() {
  try {
    edits_match_hash();
    same_registration();
    std::cout << "Incremental kd-tree agrees with the hash on mutable windows and pose estimates\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
