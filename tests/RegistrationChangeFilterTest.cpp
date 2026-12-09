#include "StorageTestSupport.hpp"
#include "RegistrationChangeFilter.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <limits>

namespace {
using namespace atlas::slam;
using atlas::sensors::LidarPoint;
constexpr uint64_t tick = 100'000'000;
const MapPoint origin{.x_m = .1, .y_m = .1, .z_m = .1};
const MapPoint wall{.x_m = 4.1, .y_m = .1, .z_m = .1};

LidarPoint point(double x, double y = .1, double z = .1) {
  return {.x_m = static_cast<float>(x), .y_m = static_cast<float>(y),
           .z_m = static_cast<float>(z)};
}
PoseEstimate pose(uint64_t time) {
  PoseEstimate result;
  result.timestamp.nanoseconds = time;
  result.state = TrackingState::Tracking;
  return result;
}
void learn(RegistrationChangeFilter& filter, std::span<const RayObservation> rays) {
  filter.observe(tick, rays, true);
  filter.observe(2 * tick, rays, true);
}

void entering_free_space_is_withheld_but_fixed_surfaces_remain() {
  RegistrationChangeFilter filter;
  const std::vector<RayObservation> rays{{origin, wall},
      {origin, {.x_m = .1, .y_m = 4.1, .z_m = .1}},
      {origin, {.x_m = .1, .y_m = .1, .z_m = 4.1}}};
  learn(filter, rays);
  // The first return now belongs to an opening gate crossing previously empty
  // space. The three fixed orthogonal supports are kept unchanged.
  auto moved_gate = point(2.1);
  moved_gate.offset_ns = 1234;
  moved_gate.tag = 16;
  moved_gate.rgb = {10, 20, 30};
  moved_gate.has_color = true;
  const std::vector<LidarPoint> points{moved_gate, point(4.1), point(.1, 4.1), point(.1, .1, 4.1)};
  const auto selection = filter.select(points, pose(3 * tick));
  REQUIRE(selection.excluded_points == 1);
  REQUIRE(selection.kept_indices == std::vector<size_t>({1, 2, 3}));
  REQUIRE(selection.points.size() == 3);
  REQUIRE(selection.points[0].x_m == points[1].x_m);
  REQUIRE(filter.stats().reliable_scans == 2);
}

void ray_geometry_not_whole_voxels_and_endpoint_margins() {
  RegistrationChangeFilter filter;
  const std::vector<RayObservation> rays{{origin, wall}};
  learn(filter, rays);
  const std::vector<LidarPoint> points{
      point(2.1),          // near both actual free rays: changed
      point(2.1, .19),     // SAME 20cm cell, 9cm away: no evidence
      point(3.9),          // within 35cm of measured endpoint: protected
      point(.5),           // sensor/body margin: protected
      point(5.1),          // behind measured wall: unknown
      point(-2.1)};        // never observed direction: unknown
  const auto selected = filter.select(points, pose(3 * tick));
  REQUIRE(selected.excluded_points == 1);
  REQUIRE(selected.kept_indices == std::vector<size_t>({1, 2, 3, 4, 5}));

  RegistrationChangeFilter diagonal;
  const std::vector<RayObservation> corner{{{.x_m = .1, .y_m = .1, .z_m = .1},
                                           {.x_m = 4.1, .y_m = 4.1, .z_m = .1}}};
  learn(diagonal, corner);
  const std::vector<LidarPoint> side{point(2.19, 2.01)};
  // A diagonal crossing a cell corner doesn't establish side-cell visibility.
  REQUIRE(diagonal.select(side, pose(3 * tick)).excluded_points == 0);
}

void compensate_sensor_motion_and_preserve_unknown_areas() {
  RegistrationChangeFilter filter;
  const std::vector<RayObservation> rays{{origin, wall}};
  learn(filter, rays);
  auto moving_pose = pose(3 * tick);
  moving_pose.x_m = .3;
  moving_pose.qz = std::sin(.5 * 1.57079632679489661923);
  moving_pose.qw = std::cos(.5 * 1.57079632679489661923);
  const Eigen::Quaterniond rotation(moving_pose.qw, 0, 0, moving_pose.qz);
  auto sensor_point = [&](Eigen::Vector3d world) {
    const auto local = rotation.conjugate() * (world - Eigen::Vector3d(.3, 0, 0));
    return point(local.x(), local.y(), local.z());
  };
  const std::vector<LidarPoint> scan{sensor_point({4.1, .1, .1}),
      sensor_point({2.1, .1, .1}), sensor_point({4.1, 2.1, .1})};
  const auto selected = filter.select(scan, moving_pose);
  REQUIRE(selected.excluded_points == 1);
  REQUIRE(selected.kept_indices == std::vector<size_t>({0, 2}));
  // The known wall remains static under ego-motion compensation. New surfaces
  // with no measured free-space evidence remain eligible for mapping.
}

void independent_scans_reliable_poses_and_finite_visibility() {
  RegistrationChangeFilter filter;
  const std::vector<RayObservation> repeated(100, {origin, wall});
  filter.observe(tick, repeated, true);
  const std::vector<LidarPoint> query{point(2.1)};
  REQUIRE(filter.select(query, pose(2 * tick)).excluded_points == 0);
  // Dense rays in one scan don't supply temporal confirmation. A bad pose
  // cannot supply the second observation, and absence doesn't teach free space.
  filter.observe(2 * tick, repeated, false);
  REQUIRE(filter.stats().reliable_scans == 1 && filter.stats().skipped_scans == 1);
  filter.observe(3 * tick, {}, true);
  REQUIRE(filter.select(query, pose(4 * tick)).excluded_points == 0);
  filter.observe(4 * tick, repeated, true);
  REQUIRE(filter.select(query, pose(5 * tick)).excluded_points == 1);
  REQUIRE(filter.select(query, pose(5 * tick), false).excluded_points == 0);
  REQUIRE(filter.select(query, pose(30 * tick)).excluded_points == 0);
  REQUIRE(filter.select(query, pose(4 * tick)).excluded_points == 0);
  rejects([&] { filter.observe(4 * tick, repeated, true); });
  filter.reset();
  REQUIRE(filter.stats().evidence_cells == 0);
  REQUIRE(filter.select(query, pose(5 * tick)).excluded_points == 0);

  // An occluding surface does not prove its background free.
  RegistrationChangeFilter occluded;
  const std::vector<RayObservation> foreground{{origin, {.x_m = 2.1, .y_m = .1, .z_m = .1}}};
  learn(occluded, foreground);
  const std::vector<LidarPoint> background{point(3.1)};
  REQUIRE(occluded.select(background, pose(3 * tick)).excluded_points == 0);
}

void budgets_fail_conservatively_and_metadata_survives() {
  RegistrationChangeFilter tiny({.maximum_cells = 2});
  const std::vector<RayObservation> rays{{origin, wall}};
  learn(tiny, rays);
  REQUIRE(tiny.stats().evidence_cells <= 2);
  REQUIRE(tiny.stats().capacity_skipped_cells > 0);
  auto original = point(2.1);
  original.offset_ns = 739;
  original.reflectivity = 87;
  original.tag = 21;
  original.rgb = {1, 2, 3};
  original.has_color = true;
  original.color_timestamp_ns = 19;
  const std::vector<LidarPoint> scan{original};
  const auto result = tiny.select(scan, pose(3 * tick));
  REQUIRE(result.points.size() == 1); // outside the bounded evidence allocation
  const auto& retained = result.points.front();
  REQUIRE(retained.offset_ns == 739 && retained.reflectivity == 87 && retained.tag == 21);
  REQUIRE(retained.rgb == original.rgb && retained.has_color && retained.color_timestamp_ns == 19);
  auto invalid_pose = pose(3 * tick);
  invalid_pose.qw = std::numeric_limits<double>::quiet_NaN();
  REQUIRE(tiny.select(scan, invalid_pose).excluded_points == 0);
  RegistrationChangeFilter disabled({.enabled = false});
  learn(disabled, rays);
  REQUIRE(disabled.stats().evidence_cells == 0);
  REQUIRE(disabled.select(scan, pose(3 * tick)).excluded_points == 0);
  rejects([] { RegistrationChangeFilter invalid({.ray_tolerance_m = .2}); });
}
void expiration_uses_latest_observation_without_rescanning_stable_evidence() {
  RegistrationChangeFilter filter({.evidence_lifetime_ns = 3 * tick});
  const std::vector<RayObservation> x{{origin, wall}};
  auto side = wall; side.x_m = origin.x_m; side.y_m = wall.x_m;
  const std::vector<RayObservation> y{{origin, side}};
  filter.observe(tick, x, true);
  const auto nx = filter.stats().evidence_cells;
  REQUIRE(nx > 0);
  filter.observe(2 * tick, y, true);
  const auto both = filter.stats().evidence_cells;
  REQUIRE(both > nx);
  filter.observe(3 * tick, x, true); // refresh the oldest cells to the back
  filter.observe(5 * tick, {}, true);
  REQUIRE(filter.stats().evidence_cells == both); // exact TTL is still valid
  filter.observe(6 * tick, {}, true);
  REQUIRE(filter.stats().evidence_cells == nx); // y expires before refreshed x
  filter.observe(7 * tick, x, true); // x now expires and is recreated
  REQUIRE(filter.stats().evidence_cells == nx);
  REQUIRE(filter.select(std::vector<LidarPoint>{point(2.1)}, pose(8 * tick)).excluded_points == 0);
  filter.reset();
  REQUIRE(filter.stats().evidence_cells == 0);
  filter.observe(tick, y, true);
  filter.observe(5 * tick, {}, true);
  REQUIRE(filter.stats().evidence_cells == 0);
}

}  // namespace

int main() {
  try {
    entering_free_space_is_withheld_but_fixed_surfaces_remain();
    ray_geometry_not_whole_voxels_and_endpoint_margins();
    compensate_sensor_motion_and_preserve_unknown_areas();
    independent_scans_reliable_poses_and_finite_visibility();
    budgets_fail_conservatively_and_metadata_survives();
    expiration_uses_latest_observation_without_rescanning_stable_evidence();
    std::cout << "Registration change filter tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
