#include "StorageTestSupport.hpp"
#include "TemporalCanvas.hpp"
#include "../apps/slam_demo/SyntheticRoom.hpp"
#include <atlas/storage/VoxelMapArchive.hpp>
#include <algorithm>
#include <iostream>
#include <limits>

namespace {
using namespace atlas::slam;
constexpr uint64_t tick = 100'000'000;
const MapPoint origin{.x_m = 0.0625, .y_m = 0.0625, .z_m = 0.0625};
const MapPoint body{.x_m = 2.0625, .y_m = 0.0625, .z_m = 0.0625, .reflectivity = 99};
const MapPoint wall{.x_m = 4.0625, .y_m = 0.0625, .z_m = 0.0625, .reflectivity = 50};

void body_leaves_canvas_and_wall_survives() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({});
  uint64_t time = 0;
  auto observe = [&](MapPoint p, bool reliable = true, size_t copies = 1) {
    std::vector<RayObservation> rays(copies, {origin, p});
    temporal.update(time += tick, rays, reliable, canvas, matching);
  };
  observe(wall, true, 100);
  REQUIRE(canvas.voxel_count() == 0); // 100 returns != 100 independent scans
  observe(wall); observe(wall);
  REQUIRE(canvas.find_at(wall) && temporal.stats().stable_cells == 1);

  // A foreground surface occludes the wall. Even many observations cannot clear it.
  for (int i = 0; i < 8; ++i) observe(body);
  REQUIRE(canvas.find_at(body) && canvas.find_at(wall));
  REQUIRE(temporal.stats().cleared_cells == 0);
  // Preserve neighboring evidence in the SAME coarse matching voxel.
  const MapPoint adjacent{.x_m = 2.31, .y_m = 0.18, .z_m = 0.0625};
  REQUIRE(matching.insert(adjacent) == VoxelInsertResult::Inserted);
  // Unreliable poses cannot clear or age anything, even after a long gap.
  const auto revision = canvas.revision();
  time += 10'000'000'000;
  for (int i = 0; i < 4; ++i) observe(wall, false, 100);
  REQUIRE(canvas.revision() == revision && canvas.find_at(body));
  observe(wall, true, 100);
  observe(wall);
  REQUIRE(canvas.find_at(body)); // two independent contradictions are insufficient
  observe(wall);
  REQUIRE(canvas.find_at(body) == nullptr && canvas.find_at(wall));
  const auto* remaining = matching.find_at(adjacent);
  REQUIRE(remaining && remaining->samples.size() == 1);
  REQUIRE(remaining->samples[0].x_m == adjacent.x_m);
  REQUIRE(temporal.stats().cleared_cells == 1 && temporal.stats().skipped_scans == 4);
  REQUIRE(canvas.voxel_count() == 1 && temporal.stats().candidate_cells == 0);
  const auto changes = canvas.take_changes();
  REQUIRE(std::any_of(changes.blocks.begin(), changes.blocks.end(), [](auto c) { return c.removed; }));
  TempDirectory temp;
  atlas::storage::VoxelMapArchive::save(temp.path / "clean", canvas);
  const auto restored = atlas::storage::VoxelMapArchive::load(temp.path / "clean");
  REQUIRE(!restored.find_at(body) && restored.find_at(wall));
}

void evidence_and_occlusion_guards() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({});
  uint64_t time = 0;
  auto update = [&](std::vector<RayObservation> rays, uint64_t dt = tick) {
    temporal.update(time += dt, rays, true, canvas, matching);
  };
  for (int i = 0; i < 3; ++i) update({{origin, body}});
  const auto original = canvas.find_at(body)->samples[0];
  auto shifted = body; shifted.x_m += 0.02; shifted.reflectivity = 1;
  for (int i = 0; i < 5; ++i) update({{origin, shifted}});
  REQUIRE(canvas.find_at(body)->samples[0].reflectivity == original.reflectivity);
  REQUIRE(canvas.find_at(body)->samples[0].x_m == original.x_m);
  // No observations do not prove free space. Close surface returns do not either.
  update({}, 3'000'000'000);
  auto near = body; near.x_m += 0.13;
  for (int i = 0; i < 4; ++i) update({{origin, near}});
  REQUIRE(canvas.find_at(body));
  // Sparse contradictions spanning beyond the evidence window cannot accumulate.
  for (int i = 0; i < 4; ++i) update({{origin, wall}}, 2'100'000'000);
  REQUIRE(canvas.find_at(body));
  // A candidate may expire, but this must not erase confirmed geometry nearby.
  const MapPoint fleeting{.x_m = -2.0625, .y_m = 0.0625, .z_m = 0.0625};
  REQUIRE(matching.insert(fleeting) == VoxelInsertResult::Inserted); // provisional seed support
  update({{origin, fleeting}});
  REQUIRE(!canvas.find_at(fleeting));
  update({}, 3'000'000'000);
  REQUIRE(matching.find_at(fleeting) && !canvas.find_at(fleeting) && canvas.find_at(body));
  REQUIRE(temporal.stats().provisional_matching_cells == 1);
  REQUIRE(temporal.stats().expired_candidates > 0);
  // Negative-axis traversal and per-return origin (sensor moved to the far side).
  const MapPoint far{.x_m = -4.0625, .y_m = 0.0625, .z_m = 0.0625};
  for (int i = 0; i < 3; ++i)
    update({{{.x_m = 6.0625, .y_m = 0.0625, .z_m = 0.0625}, far}});
  REQUIRE(!canvas.find_at(body) && !matching.find_at(fleeting));
  const auto revision = canvas.revision();
  rejects([&] { temporal.update(time, {}, true, canvas, matching); });
  REQUIRE(canvas.revision() == revision);

  TemporalCanvas limited({.maximum_cells = 1});
  SparseVoxelMap small({.voxel_size_m = 0.125});
  SparseVoxelMap reference({.voxel_size_m = 0.5});
  const std::vector<RayObservation> two{{origin, wall}, {origin, body}};
  limited.update(tick, two, true, small, reference);
  REQUIRE(small.voxel_count() == 0 && limited.stats().candidate_cells == 1);
  REQUIRE(limited.stats().capacity_deferred_last_scan == 1);

  TemporalCanvas block_limited({}, 1, 1);
  block_limited.update(tick, two, true, small, reference);
  block_limited.update(2 * tick, two, true, small, reference);
  rejects([&] { block_limited.update(3 * tick, two, true, small, reference); });
  REQUIRE(small.voxel_count() == 0 && reference.voxel_count() == 0);
}

void scan_capacity_charges_new_rows_once_and_rejects_atomically(bool limit_matching) {
  SparseVoxelMap canvas({.voxel_size_m = 0.125});
  SparseVoxelMap matching({.voxel_size_m = 0.125});
  const auto limit = SparseVoxelMap::kResidentBlockBytes + SparseVoxelMap::kVoxelRowBytes;
  TemporalCanvas temporal({}, SIZE_MAX, SIZE_MAX, limit_matching ? SIZE_MAX : limit,
                          limit_matching ? limit : SIZE_MAX);
  const MapPoint first{.x_m = -0.95};
  const MapPoint same_row{.x_m = -0.8};
  const MapPoint third{.x_m = -0.6};
  MapPoint new_row = first;
  new_row.y_m = 0.17;
  const std::vector<RayObservation> first_scan{{first, first}, {same_row, same_row}, {first, first}};
  for (int i = 1; i <= 3; ++i) temporal.update(i * tick, first_scan, true, canvas, matching);
  REQUIRE(canvas.voxel_count() == 2 && canvas.block_storage_bytes() == limit);
  REQUIRE(matching.voxel_count() == 2 && matching.block_storage_bytes() == limit);
  const auto revision = canvas.revision();
  const std::vector<RayObservation> next{{third, third}, {new_row, new_row}};
  for (int i = 4; i <= 5; ++i) temporal.update(i * tick, next, true, canvas, matching);
  // The existing row could fit the third point. Neither grid may publish it
  // if the same scan would also require a row beyond the byte budget.
  try {
    temporal.update(6 * tick, next, true, canvas, matching);
    REQUIRE(false);
  } catch (const std::length_error& error) {
    REQUIRE(std::string(error.what()).starts_with(limit_matching ? "Matching map capacity" : "Temporal canvas map capacity"));
  }
  REQUIRE(canvas.revision() == revision && matching.revision() == revision);
  REQUIRE(canvas.find_at(first) && !canvas.find_at(third) && !matching.find_at(new_row));
  // Withdrawing the extra row lets the exact same timestamp promote the third point.
  temporal.update(6 * tick, std::vector<RayObservation>{{third, third}}, true, canvas, matching);
  REQUIRE(canvas.voxel_count() == 3 && matching.voxel_count() == 3);
}

void candidate_pressure_preserves_map_and_allows_growth() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({.maximum_cells = 1});
  uint64_t time = 0;
  auto update = [&](std::vector<RayObservation> rays) {
    temporal.update(time += tick, rays, true, canvas, matching);
    REQUIRE(temporal.stats().candidate_cells + temporal.stats().provisional_matching_cells <= 1);
    REQUIRE(temporal.stats().stable_cells == canvas.voxel_count());
  };
  for (int n = 0; n < 3; ++n) update({{origin, wall}});
  const auto original = canvas.find_at(wall)->samples.front();
  // Stable cells do not consume the transient pool. Duplicate returns provide
  // only one confirmation, and a full pool must not block that confirmation.
  update(std::vector<RayObservation>(100, {origin, body}));
  REQUIRE(!canvas.find_at(body) && temporal.stats().candidate_cells == 1);
  const MapPoint other{.x_m = -2.0625, .y_m = 0.0625, .z_m = 0.0625};
  update({{origin, other}, {origin, other}, {origin, body}, {origin, wall}});
  REQUIRE(!canvas.find_at(body) && temporal.stats().capacity_deferred_last_scan == 1);
  update({{origin, other}, {origin, body}, {origin, other}, {origin, wall}});
  REQUIRE(canvas.find_at(body) && temporal.stats().candidate_cells == 0);
  REQUIRE(temporal.stats().capacity_deferred_candidates == 2);
  REQUIRE(temporal.stats().capacity_limited_scans == 2);
  REQUIRE(canvas.find_at(wall)->samples.front().x_m == original.x_m);
  REQUIRE(canvas.find_at(wall)->samples.front().reflectivity == original.reflectivity);
  for (int n = 0; n < 3; ++n) update({{origin, other}});
  REQUIRE(canvas.voxel_count() == 3 && temporal.stats().candidate_cells == 0);
  REQUIRE(temporal.stats().capacity_deferred_last_scan == 0);
  REQUIRE(temporal.stats().cleared_cells == 0);
}

void expiration_precedes_capacity_and_preserves_seed_support() {
  for (bool seed : {false, true}) {
    SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
    SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
    TemporalCanvas temporal({.candidate_lifetime_ns = tick, .maximum_cells = 1});
    if (seed) REQUIRE(matching.insert(body) == VoxelInsertResult::Inserted);
    temporal.update(tick, std::vector<RayObservation>{{origin, body}}, true, canvas, matching);
    temporal.update(4 * tick, std::vector<RayObservation>{{origin, wall}}, true, canvas, matching);
    REQUIRE(temporal.stats().expired_candidates == 1);
    if (!seed) {
      REQUIRE(temporal.stats().capacity_deferred_last_scan == 0);
      REQUIRE(temporal.stats().candidate_cells == 1);
      REQUIRE(temporal.stats().provisional_matching_cells == 0);
    } else {
      REQUIRE(matching.find_at(body) && !canvas.find_at(body));
      REQUIRE(temporal.stats().capacity_deferred_last_scan == 1);
      REQUIRE(temporal.stats().candidate_cells == 0);
      REQUIRE(temporal.stats().provisional_matching_cells == 1);
      for (uint64_t n = 5; n <= 7; ++n)
        temporal.update(n * tick, std::vector<RayObservation>{{origin, body}}, true, canvas, matching);
      REQUIRE(canvas.find_at(body) && temporal.stats().stable_cells == 1);
      REQUIRE(temporal.stats().provisional_matching_cells == 0);
      temporal.update(8 * tick, std::vector<RayObservation>{{origin, wall}}, true, canvas, matching);
      REQUIRE(temporal.stats().candidate_cells == 1);
      REQUIRE(temporal.stats().capacity_deferred_last_scan == 0);
    }
  }
}

void deferred_endpoints_keep_ray_and_occlusion_evidence() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({.maximum_cells = 1});
  for (uint64_t n = 1; n <= 3; ++n)
    temporal.update(n * tick, std::vector<RayObservation>{{origin, body}}, true, canvas, matching);
  const MapPoint other{.x_m = -2.0625, .y_m = 0.0625, .z_m = 0.0625};
  temporal.update(4 * tick, std::vector<RayObservation>{{origin, other}}, true, canvas, matching);
  // The observed body must remain protected even if another ray crosses it
  // while the pool is full. Rejected new candidates still count as ray evidence.
  for (uint64_t n = 5; n <= 7; ++n) {
    temporal.update(n * tick, std::vector<RayObservation>{{origin, wall}, {origin, body}}, true, canvas, matching);
    REQUIRE(canvas.find_at(body) && temporal.stats().capacity_deferred_last_scan == 1);
  }
  for (uint64_t n = 8; n <= 10; ++n) {
    temporal.update(n * tick, std::vector<RayObservation>{{origin, wall}}, true, canvas, matching);
    REQUIRE(temporal.stats().capacity_deferred_last_scan == 1);
    if (n < 10) REQUIRE(canvas.find_at(body));
  }
  REQUIRE(!canvas.find_at(body) && !matching.find_at(body));
  REQUIRE(!canvas.find_at(wall) && temporal.stats().cleared_cells == 1);
  temporal.reset_after_tracking_gap(canvas, matching);
  REQUIRE(temporal.stats().candidate_cells == 0 && temporal.stats().capacity_deferred_last_scan == 0);
  REQUIRE(temporal.stats().capacity_limited_scans == 6);
}

void indexed_evidence_survives_expiration_reset_and_block_reuse() {
  for (const double sign : {-1.0, 1.0}) {
    SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
    SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
    TemporalCanvas temporal({.candidate_lifetime_ns = tick});
    auto near = body, other = body, distant = wall;
    near.x_m *= sign; other.x_m = 2.4375 * sign; distant.x_m *= sign;
    const auto near_key = *canvas.voxel_key_for(near), other_key = *canvas.voxel_key_for(other);
    REQUIRE(SparseVoxelMap::address_for(near_key).block == SparseVoxelMap::address_for(other_key).block);
    uint64_t time = 0;
    auto update = [&](std::vector<RayObservation> rays, uint64_t elapsed = tick) {
      temporal.update(time += elapsed, rays, true, canvas, matching);
      REQUIRE(temporal.stats().stable_cells == canvas.voxel_count());
    };
    for (int n = 0; n < 3; ++n) update({{origin, near}});
    update({{origin, near}, {origin, other}});
    REQUIRE(temporal.stats().candidate_cells == 1);
    update({}, 3 * tick); // Expire one candidate, keep its stable block neighbor.
    REQUIRE(temporal.stats().candidate_cells == 0 && canvas.find_at(near));
    for (int n = 0; n < 3; ++n) update({{origin, distant, false}});
    REQUIRE(!canvas.find_at(near) && temporal.stats().cleared_cells == 1);

    // Reuse a completely emptied evidence block, then remove a provisional
    // seed on recovery. Neither removal may hide the remaining stable cell.
    for (int n = 0; n < 3; ++n) update({{origin, near}});
    REQUIRE(matching.insert(other) == VoxelInsertResult::Inserted);
    update({{origin, near}, {origin, other}});
    update({}, 3 * tick);
    REQUIRE(temporal.stats().provisional_matching_cells == 1);
    temporal.reset_after_tracking_gap(canvas, matching);
    REQUIRE(temporal.stats().candidate_cells == 0 && temporal.stats().provisional_matching_cells == 0);
    REQUIRE(canvas.find_at(near));
    for (int n = 0; n < 3; ++n) update({{origin, distant, false}});
    REQUIRE(!canvas.find_at(near) && temporal.stats().cleared_cells == 2);
    for (int n = 0; n < 3; ++n) update({{origin, other}});
    REQUIRE(canvas.find_at(other) && temporal.stats().stable_cells == 1);
  }
}

void indexed_candidates_survive_rehash_and_swap_removal() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({});
  std::vector<RayObservation> batch;
  // Thousands of insertions force several cell-table rehashes. Every pointer
  // in the dense expiration index must still refer to its original node.
  for (int y = -20; y <= 20; ++y)
    for (int z = -20; z <= 20; ++z)
      batch.push_back({origin, {.x_m = 8.0625, .y_m = y * .125 + .0625,
                                .z_m = z * .125 + .0625}});
  temporal.update(tick, batch, true, canvas, matching);
  REQUIRE(temporal.stats().candidate_cells == batch.size());
  // Confirm alternate cells; candidate swap-removals must not skip another
  // pending cell or accidentally preserve it after the expiration interval.
  std::vector<RayObservation> selected;
  for (size_t i = 0; i < batch.size(); i += 2) selected.push_back(batch[i]);
  temporal.update(2 * tick, selected, true, canvas, matching);
  temporal.update(3 * tick, selected, true, canvas, matching);
  REQUIRE(canvas.voxel_count() == selected.size());
  REQUIRE(temporal.stats().candidate_cells == batch.size() - selected.size());
  temporal.update(30 * tick, {}, true, canvas, matching);
  REQUIRE(temporal.stats().candidate_cells == 0);
  REQUIRE(temporal.stats().expired_candidates == batch.size() - selected.size());
  REQUIRE(temporal.stats().stable_cells == selected.size());
  for (const auto& ray : selected) REQUIRE(canvas.find_at(ray.point));
  temporal.reset_after_tracking_gap(canvas, matching);
  REQUIRE(temporal.stats().stable_cells == selected.size());
}

void ray_corner_is_not_free_evidence() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125});
  SparseVoxelMap matching({.voxel_size_m = 0.5});
  TemporalCanvas temporal({});
  // x=y rays touch this cell's corner but do not traverse its interior.
  const MapPoint beside{.x_m = 0.63, .y_m = 0.62, .z_m = 0.0625};
  const MapPoint diagonal{.x_m = 4.0625, .y_m = 4.0625, .z_m = 0.0625};
  const std::vector<RayObservation> initial{{origin, beside}}, later{{origin, diagonal}};
  for (uint64_t n = 1; n <= 3; ++n) temporal.update(n * tick, initial, true, canvas, matching);
  for (uint64_t n = 4; n <= 9; ++n) temporal.update(n * tick, later, true, canvas, matching);
  REQUIRE(canvas.find_at(beside) && temporal.stats().cleared_cells == 0);
}

void withheld_dynamic_endpoints_keep_visibility_without_map_admission() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({});
  const std::vector<RayObservation> initial{{origin, body}};
  for (uint64_t scan = 1; scan <= 3; ++scan)
    temporal.update(scan * tick, initial, true, canvas, matching);
  REQUIRE(canvas.find_at(body));
  // A moving surface now returns behind the old body position. Its endpoint
  // is excluded, but the measured ray genuinely traverses the old position.
  const std::vector<RayObservation> changed{{origin, wall, false}};
  for (uint64_t scan = 4; scan <= 10; ++scan)
    temporal.update(scan * tick, changed, true, canvas, matching);
  REQUIRE(!canvas.find_at(body) && !matching.find_at(body));
  REQUIRE(!canvas.find_at(wall) && !matching.find_at(wall));
  REQUIRE(temporal.stats().cleared_cells == 1);
  REQUIRE(temporal.stats().candidate_cells == 0);

  // A withheld foreground endpoint still blocks visibility: it must never
  // provide free-space evidence behind itself, or promote into either map.
  SparseVoxelMap background({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap reference({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas occluded({});
  const std::vector<RayObservation> initial_wall{{origin, wall}};
  for (uint64_t scan = 1; scan <= 3; ++scan)
    occluded.update(scan * tick, initial_wall, true, background, reference);
  const std::vector<RayObservation> foreground{{origin, body, false}};
  for (uint64_t scan = 4; scan <= 10; ++scan)
    occluded.update(scan * tick, foreground, true, background, reference);
  REQUIRE(background.find_at(wall) && reference.find_at(wall));
  REQUIRE(!background.find_at(body) && !reference.find_at(body));
  REQUIRE(occluded.stats().cleared_cells == 0 && occluded.stats().candidate_cells == 0);
}

void tracking_gap_discards_old_evidence_but_keeps_stable_geometry() {
  SparseVoxelMap canvas({.voxel_size_m = 0.125, .max_samples_per_voxel = 1});
  SparseVoxelMap matching({.voxel_size_m = 0.5, .max_samples_per_voxel = 8});
  TemporalCanvas temporal({});
  uint64_t time = 0;
  auto black_wall = wall;
  black_wall.has_color = true;
  black_wall.color_timestamp_ns = tick;
  auto colored_body = body;
  colored_body.has_color = true;
  colored_body.rgb = {180, 40, 40};
  colored_body.color_timestamp_ns = tick;
  auto update = [&](std::vector<RayObservation> rays, uint64_t dt = tick) {
    temporal.update(time += dt, rays, true, canvas, matching);
  };
  for (size_t i = 0; i < 3; ++i) {
    colored_body.color_timestamp_ns = (i + 1) * tick;
    update({{origin, colored_body}, {origin, black_wall}});
  }
  REQUIRE(canvas.voxel_count() == 2);
  const auto stable_body = canvas.find_at(body)->samples.front();
  const auto stable_wall = canvas.find_at(wall)->samples.front();
  REQUIRE(stable_wall.has_color && stable_wall.rgb == (std::array<uint8_t, 3>{0, 0, 0}));
  // This seed shares a coarse matching voxel with the stable colored body.
  const MapPoint old_seed{.x_m = 2.3125, .y_m = 0.1875, .z_m = 0.0625, .reflectivity = 77};
  REQUIRE(matching.insert(old_seed) == VoxelInsertResult::Inserted);
  update({{origin, colored_body}, {origin, black_wall}, {origin, old_seed}});
  update({}, 3'000'000'000ULL);
  REQUIRE(temporal.stats().provisional_matching_cells == 1);
  const MapPoint candidate{.x_m = -2.0625, .y_m = 0.0625, .z_m = 0.0625, .reflectivity = 66};
  REQUIRE(matching.insert(candidate) == VoxelInsertResult::Inserted);
  update({{origin, black_wall}, {origin, candidate}});
  update({{origin, black_wall}});
  REQUIRE(canvas.find_at(body)); // Two contradictions before the gap.
  REQUIRE(temporal.stats().candidate_cells == 1);
  const auto before = temporal.stats();
  const auto revision = canvas.revision();

  temporal.reset_after_tracking_gap(canvas, matching);
  const auto after = temporal.stats();
  REQUIRE(canvas.revision() == revision && canvas.voxel_count() == 2);
  auto same_point = [](const MapPoint& a, const MapPoint& b) {
    return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m &&
        a.reflectivity == b.reflectivity && a.rgb == b.rgb &&
        a.has_color == b.has_color && a.color_timestamp_ns == b.color_timestamp_ns;
  };
  REQUIRE(same_point(canvas.find_at(body)->samples.front(), stable_body));
  REQUIRE(same_point(canvas.find_at(wall)->samples.front(), stable_wall));
  const auto* shared = matching.find_at(body);
  REQUIRE(shared && std::any_of(shared->samples.begin(), shared->samples.end(),
      [&](const auto& point) { return same_point(point, stable_body); }));
  const auto seed_key = canvas.voxel_key_for(old_seed);
  REQUIRE(std::none_of(shared->samples.begin(), shared->samples.end(),
      [&](const auto& point) { return canvas.voxel_key_for(point) == seed_key; }));
  REQUIRE(!matching.find_at(candidate));
  REQUIRE(after.stable_cells == 2 && after.candidate_cells == 0 && after.provisional_matching_cells == 0);
  REQUIRE(after.promoted_cells == before.promoted_cells && after.cleared_cells == before.cleared_cells &&
      after.contradicted_candidates == before.contradicted_candidates && after.expired_candidates == before.expired_candidates &&
      after.skipped_scans == before.skipped_scans && after.color_conflicts == before.color_conflicts);
  rejects([&] { temporal.update(time, {}, true, canvas, matching); });
  rejects([&] { temporal.update(time - tick, {}, true, canvas, matching); });

  // Old contradictions and confirmation counts cannot cross the gap. It takes
  // three fresh scans to clear the body and to promote the returning candidate.
  update({{origin, black_wall}, {origin, candidate}});
  REQUIRE(canvas.find_at(body) && !canvas.find_at(candidate));
  update({{origin, black_wall}, {origin, candidate}});
  REQUIRE(canvas.find_at(body) && !canvas.find_at(candidate));
  update({{origin, black_wall}, {origin, candidate}});
  REQUIRE(!canvas.find_at(body) && canvas.find_at(candidate) && canvas.find_at(wall));
  REQUIRE(temporal.stats().cleared_cells == before.cleared_cells + 1);
}

size_t body_points(const VoxelSlamEngine& engine) {
  const auto points = engine.map_points(1'000'000);
  return std::count_if(points.begin(), points.end(), [](const MapPoint& p) {
    return p.x_m > 1.40 && p.x_m < 1.60 && std::abs(p.y_m) < 0.36 && std::abs(p.z_m) < 0.46;
  });
}

void engine_restores_canvas() {
  atlas::demo::SlamDemoConfig scene;
  scene.points_per_scan = 6000;
  scene.velocity_m_s = {0, 0, 0}; scene.yaw_rate_rad_s = 0;
  scene.range_noise_stddev_m = 0; scene.motion_during_scan = false;
  atlas::demo::SyntheticRoom room(scene);
  VoxelSlamConfig config;
  config.use_imu = false;
  // Isolate temporal promotion/deletion. The pre-registration change filter
  // deliberately withholds newly appearing foreground geometry for longer.
  config.geometric_change_filter_enabled = false;
  VoxelSlamEngine engine(config);
  auto feed = [&](size_t index, bool object, bool invalid = false) {
    auto frame = room.frame(index);
    for (auto& p : frame.points) {
      // A small foreground panel physically occludes returns from the room.
      if (object && p.x_m > 1.5F) {
        const float scale = 1.5F / p.x_m;
        if (std::abs(p.y_m * scale) < 0.3F && std::abs(p.z_m * scale) < 0.4F) {
          p.x_m *= scale; p.y_m *= scale; p.z_m *= scale; p.reflectivity = 220;
        }
      }
      if (invalid) p.x_m += 100;
    }
    engine.on_lidar_frame(frame); engine.wait_until_idle();
  };
  for (size_t i = 0; i < 4; ++i) feed(i, false);
  REQUIRE(engine.stats().map_voxels > 1000 && body_points(engine) == 0);
  for (size_t i = 4; i < 10; ++i) feed(i, true);
  const auto occupied = body_points(engine);
  REQUIRE(occupied > 5);
  const auto before = engine.stats();
  feed(10, false, true);
  REQUIRE(engine.stats().map_voxels == before.map_voxels);
  REQUIRE(engine.stats().cleared_voxels == before.cleared_voxels);
  // Bounded ray sampling needs several scans to revisit every beam three times.
  for (size_t i = 11; i < 27; ++i) feed(i, false);
  engine.finish();
  std::cout << "Moving foreground: initial=" << occupied << " remaining=" << body_points(engine)
            << " cleared=" << engine.stats().cleared_voxels << " status=" << engine.stats().message << '\n';
  REQUIRE(engine.stats().state == TrackingState::Tracking);
  REQUIRE(body_points(engine) == 0 && engine.stats().cleared_voxels >= occupied);
  REQUIRE(room.evaluate_map(engine.map_points(engine.stats().map_voxels)).surface_rmse_m < 0.02);
  TempDirectory temp;
  engine.save_map(temp.path / "map");
  engine.export_ply(temp.path / "map.ply");
  const auto saved = atlas::storage::VoxelMapArchive::load(temp.path / "map");
  REQUIRE(saved.voxel_count() == engine.stats().map_voxels);
  engine.reset();
  REQUIRE(engine.stats().candidate_voxels == 0 && engine.stats().cleared_voxels == 0);
  REQUIRE(engine.map_points(100).empty());
}
}  // namespace

int main() {
  try {
    body_leaves_canvas_and_wall_survives();
    evidence_and_occlusion_guards();
    scan_capacity_charges_new_rows_once_and_rejects_atomically(false);
    scan_capacity_charges_new_rows_once_and_rejects_atomically(true);
    candidate_pressure_preserves_map_and_allows_growth();
    expiration_precedes_capacity_and_preserves_seed_support();
    deferred_endpoints_keep_ray_and_occlusion_evidence();
    indexed_evidence_survives_expiration_reset_and_block_reuse();
    indexed_candidates_survive_rehash_and_swap_removal();
    ray_corner_is_not_free_evidence();
    withheld_dynamic_endpoints_keep_visibility_without_map_admission();
    engine_restores_canvas();
    tracking_gap_discards_old_evidence_but_keeps_stable_geometry();
    std::cout << "Temporal canvas: confirmation, occlusion, deletion, pose guards and exports passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
