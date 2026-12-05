#include "../core/slam/src/VoxelRegistration.hpp"
#include "StorageTestSupport.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

namespace {

using namespace atlas;
std::vector<sensors::LidarPoint> observe(const std::vector<slam::MapPoint>& world,
                                       const Eigen::Quaterniond& rotation,
                                       const Eigen::Vector3d& translation) {
  std::vector<sensors::LidarPoint> result;
  for (const auto& point : world) {
    const Eigen::Vector3d sensor = rotation.conjugate() *
        (Eigen::Vector3d(point.x_m, point.y_m, point.z_m) - translation);
    result.push_back({.x_m = static_cast<float>(sensor.x()),
                      .y_m = static_cast<float>(sensor.y()),
                      .z_m = static_cast<float>(sensor.z())});
  }
  return result;
}

std::vector<slam::MapPoint> patch_centers() {
  std::vector<slam::MapPoint> result;
  for (int i = 0; i < 60; ++i)
    result.push_back({1.6 * (i % 5 - 2), 1.6 * ((i / 5) % 4 - 1.5), 1.6 * (i / 20 - 1)});
  return result;
}

void intersecting_surfaces_use_local_planes_without_changing_the_frame() {
  const auto centers = patch_centers();
  std::vector<slam::MapPoint> surfaces;
  for (size_t i = 0; i < centers.size(); ++i) {
    const auto& center = centers[i];
    auto add = [&](Eigen::Vector3d local) {
      // Cycle plane normals through all three axes to constrain all six DOF.
      if (i % 3 == 1) local = Eigen::Vector3d(local.z(), local.x(), local.y());
      else if (i % 3 == 2) local = Eigen::Vector3d(local.y(), local.z(), local.x());
      surfaces.push_back({center.x_m + local.x(), center.y_m + local.y(), center.z_m + local.z()});
    };
    // Six close samples belong to one face; six farther samples lie on its
    // perpendicular neighbor, as at a doorway edge. The twelve-point fit is
    // nonplanar, while the nearest six still measure a real planar patch.
    for (double x : {-.22, .22}) for (double y : {-.22, 0., .22}) add({x, y, 0});
    for (double y : {-.2, 0., .2}) for (double z : {-.2, .2}) add({.35, y, z});
  }
  const Eigen::Vector3d translation(.03, -.025, .02);
  const Eigen::Quaterniond rotation(Eigen::AngleAxisd(.008, Eigen::Vector3d(1, -2, 3).normalized()));
  const auto queries = observe(centers, rotation, translation);
  for (bool change_frame : {false, true}) {
    const Eigen::Quaterniond global_rotation = change_frame
        ? Eigen::Quaterniond(Eigen::AngleAxisd(.31, Eigen::Vector3d(1, -2, 3).normalized()))
        : Eigen::Quaterniond::Identity();
    const Eigen::Vector3d global_translation = change_frame ? Eigen::Vector3d(10, -7, 4)
                                                          : Eigen::Vector3d::Zero();
    slam::SparseVoxelMap map({.voxel_size_m = .2, .max_samples_per_voxel = 8});
    for (const auto& point : surfaces) {
      const Eigen::Vector3d transformed = global_rotation *
          Eigen::Vector3d(point.x_m, point.y_m, point.z_m) + global_translation;
      map.insert({transformed.x(), transformed.y(), transformed.z()});
    }
    const auto revision = map.revision();
    slam::PoseEstimate initial;
    initial.x_m = global_translation.x(); initial.y_m = global_translation.y();
    initial.z_m = global_translation.z();
    initial.qx = global_rotation.x(); initial.qy = global_rotation.y();
    initial.qz = global_rotation.z(); initial.qw = global_rotation.w();
    const slam::VoxelRegistration registration;
    const auto result = registration.align(queries, initial, map);
    REQUIRE(result.accepted && result.failure == slam::RegistrationFailure::None);
    REQUIRE(result.query_count == 60 && result.correspondences >= 50);
    REQUIRE(!result.degenerate && result.rmse_m < .001);
    const Eigen::Vector3d recovered(result.pose.x_m, result.pose.y_m, result.pose.z_m);
    const Eigen::Quaterniond recovered_rotation(result.pose.qw, result.pose.qx,
                                                 result.pose.qy, result.pose.qz);
    REQUIRE((recovered - (global_rotation * translation + global_translation)).norm() < .001);
    REQUIRE(recovered_rotation.angularDistance(global_rotation * rotation) < .001);
    REQUIRE(map.revision() == revision);
  }
}

void smaller_neighborhoods_cannot_invent_planes_in_lines_or_volumes() {
  const auto centers = patch_centers();
  const auto queries = observe(centers, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
  for (bool volume : {false, true}) {
    slam::SparseVoxelMap map({.voxel_size_m = .05, .max_samples_per_voxel = 8});
    for (const auto& center : centers) {
      auto add = [&](const Eigen::Vector3d& local) {
        map.insert({center.x_m + local.x(), center.y_m + local.y(), center.z_m + local.z()});
      };
      if (volume) {
        // The inner six and full twelve form isotropic octahedra. No six-point
        // subset selected by distance is planar; three arbitrary points are.
        for (double radius : {.25, .35}) for (int axis = 0; axis < 3; ++axis)
          for (double sign : {-1., 1.}) {
            Eigen::Vector3d local = Eigen::Vector3d::Zero(); local[axis] = sign * radius;
            add(local);
          }
      } else {
        for (int i = 0; i < 12; ++i) {
          const double t = (static_cast<double>(i) - 5.5) * .05;
          add({t, .37 * t, .23 * t});
        }
      }
    }
    // These are populated neighborhoods, not missing-support fixtures.
    const auto key = map.voxel_key_for(centers.front());
    REQUIRE(key && map.neighbors(*key, 8).size() >= 6);
    const auto revision = map.revision();
    for (size_t minimum : {size_t(6), size_t(3)}) {
      const slam::VoxelRegistration registration({.minimum_plane_neighbors = minimum,
                                                   .neighbor_radius_voxels = 8});
      const auto result = registration.align(queries, {}, map);
      REQUIRE(!result.accepted);
      REQUIRE(result.failure == slam::RegistrationFailure::InsufficientCorrespondences);
      REQUIRE(result.correspondences == 0);
      REQUIRE(result.pose.x_m == 0 && result.pose.y_m == 0 && result.pose.z_m == 0);
      REQUIRE(map.revision() == revision);
    }
  }
}

void dense_moving_patch_cannot_dominate_static_references() {
  std::vector<slam::MapPoint> room;
  for (int i = -15; i <= 15; ++i) for (int j = -15; j <= 15; ++j) {
    const double a = .2 * i, b = .2 * j;
    room.push_back({a, b, -1.4});
    room.push_back({3., a, b + 1.6});
    room.push_back({a, 3., b + 1.6});
  }
  slam::SparseVoxelMap map({.voxel_size_m = .2, .max_samples_per_voxel = 8});
  for (const auto& p : room) map.insert(p);
  auto scan = observe(room, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
  // A small, densely observed panel has moved independently of the sensor.
  // Duplicated returns must not turn its sampling density into stronger evidence
  // than the surrounding stationary room. No dynamic mask is supplied here.
  for (int i = -3; i <= 3; ++i) for (int j = -3; j <= 3; ++j)
    map.insert({-2., .2 * i, 1.2 + .2 * j});
  for (int repeat = 0; repeat < 100; ++repeat)
    for (int i = -3; i <= 3; ++i) for (int j = -3; j <= 3; ++j)
      scan.push_back({.x_m = -1.92F, .y_m = float(.2*i), .z_m = float(1.2+.2*j)});
  slam::VoxelRegistrationConfig config;
  config.max_query_points = 10000;
  config.max_iterations = 40;
  const auto revision = map.revision();
  const auto balanced = slam::VoxelRegistration(config).align(scan, {}, map);
  config.balance_reference_regions = false;
  const auto unbalanced = slam::VoxelRegistration(config).align(scan, {}, map);
  REQUIRE(balanced.accepted);
  REQUIRE(balanced.reference_regions > 30);
  REQUIRE(balanced.effective_correspondences < double(balanced.correspondences));
  const Eigen::Vector3d translation(balanced.pose.x_m, balanced.pose.y_m, balanced.pose.z_m);
  REQUIRE(translation.norm() < .02);
  REQUIRE(!unbalanced.accepted || std::abs(unbalanced.pose.x_m) > std::abs(balanced.pose.x_m) * 2);
  REQUIRE(map.revision() == revision);
}

}  // namespace

int main() {
  try {
    intersecting_surfaces_use_local_planes_without_changing_the_frame();
    smaller_neighborhoods_cannot_invent_planes_in_lines_or_volumes();
    dense_moving_patch_cannot_dominate_static_references();
    std::vector<slam::MapPoint> room, floor;
    for (int a = -15; a <= 15; ++a) {
      for (int b = -15; b <= 15; ++b) {
        const double x = 0.2 * a, y = 0.2 * b;
        room.push_back({x, y, -1.4});
        floor.push_back({x, y, -1.4});
        room.push_back({3.0, x, y + 1.6});
        room.push_back({x, 3.0, y + 1.6});
      }
    }
    slam::SparseVoxelMap map({.voxel_size_m = 0.2, .max_samples_per_voxel = 8});
    for (const auto& point : room) map.insert(point);
    const auto revision_before = map.revision();
    const Eigen::Vector3d translation(0.12, -0.08, 0.06);
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(
        0.025, Eigen::Vector3d(1.0, -2.0, 3.0).normalized()));
    auto scan = observe(room, rotation, translation);
    // Unrelated distant observations exercise correspondence rejection.
    for (size_t i = 0; i < scan.size(); i += 13) scan[i].z_m += 20.0F;
    const slam::VoxelRegistration registration;
    const auto result = registration.align(scan, {}, map);
    REQUIRE(result.accepted);
    REQUIRE(result.failure == slam::RegistrationFailure::None);
    REQUIRE(result.query_count == 2500);
    REQUIRE(!result.degenerate);
    REQUIRE(result.correspondences >= 40);
    REQUIRE(result.rmse_m < 0.005);
    const slam::VoxelRegistrationConfig defaults;
    REQUIRE(result.last_translation_step_m <= defaults.convergence_translation_m);
    REQUIRE(result.last_rotation_step_rad <= defaults.convergence_rotation_rad);
    const Eigen::Vector3d recovered(result.pose.x_m, result.pose.y_m, result.pose.z_m);
    const Eigen::Quaterniond recovered_rotation(
        result.pose.qw, result.pose.qx, result.pose.qy, result.pose.qz);
    REQUIRE((recovered - translation).norm() < 0.005);
    REQUIRE(recovered_rotation.angularDistance(rotation) < 0.002);
    const auto stable_result = registration.align_stable(scan, {}, map);
    REQUIRE(stable_result.accepted && stable_result.rmse_m < .005);
    REQUIRE((Eigen::Vector3d(stable_result.pose.x_m, stable_result.pose.y_m, stable_result.pose.z_m)
             - translation).norm() < .005);
    REQUIRE(Eigen::Quaterniond(stable_result.pose.qw, stable_result.pose.qx,
                              stable_result.pose.qy, stable_result.pose.qz)
                .angularDistance(rotation) < .002);
    REQUIRE(map.revision() == revision_before);
    // A mask must remove only those original queries: excluding a return that
    // was not selected cannot shift the uniform indices of all other points.
    slam::VoxelRegistrationConfig sampled_config;
    sampled_config.max_query_points = 1000;
    const slam::VoxelRegistration sampled(sampled_config);
    const auto sampled_original = sampled.align(scan, {}, map);
    std::vector<uint8_t> mask(scan.size(), 1);
    mask[1] = 0; // selected indices start 0, 2, 5 for this 2883-point scan
    const auto sampled_masked = sampled.align(scan, {}, map, mask);
    REQUIRE(sampled_original.accepted && sampled_masked.accepted);
    REQUIRE(sampled_original.query_count == sampled_masked.query_count);
    REQUIRE(sampled_original.correspondences == sampled_masked.correspondences);
    REQUIRE(sampled_original.pose.x_m == sampled_masked.pose.x_m);
    REQUIRE(sampled_original.pose.qw == sampled_masked.pose.qw);
    std::fill(mask.begin(), mask.end(), 0);
    REQUIRE(sampled.align(scan, {}, map, mask).failure == slam::RegistrationFailure::InsufficientPoints);
    mask.pop_back();
    REQUIRE(sampled.align(scan, {}, map, mask).failure == slam::RegistrationFailure::InvalidInput);
    // Stationary scans must not gradually destroy planar support when each
    // voxel's recent-sample ring fills with repeated observations.
    for (int repeat = 0; repeat < 12; ++repeat)
      for (const auto& point : room) map.insert(point);
    const auto repeated = registration.align(scan, {}, map);
    REQUIRE(repeated.accepted);
    REQUIRE(repeated.correspondences >= result.correspondences * 9 / 10);
    const Eigen::Vector3d repeated_position(repeated.pose.x_m, repeated.pose.y_m, repeated.pose.z_m);
    REQUIRE((repeated_position - translation).norm() < 0.005);
    const slam::VoxelRegistration limited({.max_translation_correction_m = 0.02});
    const auto too_far = limited.align(scan, {}, map);
    REQUIRE(!too_far.accepted);
    REQUIRE(too_far.failure == slam::RegistrationFailure::ExcessiveCorrection);
    REQUIRE(too_far.pose.x_m == 0.0);
    REQUIRE(!limited.align_stable(scan, {}, map).accepted);
    const slam::VoxelRegistration one_iteration({.max_iterations = 1});
    const auto unconverged = one_iteration.align(scan, {}, map);
    REQUIRE(!unconverged.accepted);
    REQUIRE(unconverged.failure == slam::RegistrationFailure::DidNotConverge);
    REQUIRE(std::isfinite(unconverged.last_translation_step_m));
    REQUIRE(std::isfinite(unconverged.last_rotation_step_rad));
    REQUIRE(unconverged.last_translation_step_m > defaults.convergence_translation_m ||
            unconverged.last_rotation_step_rad > defaults.convergence_rotation_rad);
    REQUIRE(unconverged.pose.x_m == 0.0 && unconverged.pose.qw == 1.0);

    auto outside_map = scan;
    for (auto& point : outside_map) point.x_m += 30.0F;
    const auto unsupported = registration.align(outside_map, {}, map);
    REQUIRE(!unsupported.accepted);
    REQUIRE(unsupported.failure == slam::RegistrationFailure::InsufficientCorrespondences);
    REQUIRE(unsupported.query_count == 2500);
    REQUIRE(unsupported.correspondences == 0);
    REQUIRE(!registration.align_stable(outside_map, {}, map).accepted);

    slam::SparseVoxelMap wall_map({.voxel_size_m = 0.2, .max_samples_per_voxel = 8});
    for (const auto& point : floor) wall_map.insert(point);
    const auto wall_scan = observe(floor, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
    const auto degenerate = registration.align(wall_scan, {}, wall_map);
    REQUIRE(!degenerate.accepted);
    REQUIRE(degenerate.degenerate);
    REQUIRE(degenerate.failure == slam::RegistrationFailure::DegenerateGeometry);
    REQUIRE(degenerate.pose.x_m == 0.0);
    const auto stable_wall = registration.align_stable(wall_scan, {}, wall_map);
    REQUIRE(!stable_wall.accepted && stable_wall.degenerate);

    slam::PoseEstimate invalid_pose;
    invalid_pose.qw = std::numeric_limits<double>::quiet_NaN();
    REQUIRE(registration.align(scan, invalid_pose, map).failure == slam::RegistrationFailure::InvalidInput);
    REQUIRE(registration.align({}, {}, map).failure == slam::RegistrationFailure::InsufficientPoints);
    const slam::SparseVoxelMap empty_map;
    REQUIRE(registration.align(scan, {}, empty_map).failure == slam::RegistrationFailure::EmptyMap);
    rejects([] { slam::VoxelRegistration invalid({.neighbor_radius_voxels = 9}); });
    rejects([] { slam::VoxelRegistration invalid({.huber_delta_m = 0.0}); });
    rejects([] {
      slam::VoxelRegistration invalid({
          .max_condition_number = std::numeric_limits<double>::infinity()});
    });
    std::cout << "Registration recovers six-axis motion, rejects a single plane and preserves the map\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
