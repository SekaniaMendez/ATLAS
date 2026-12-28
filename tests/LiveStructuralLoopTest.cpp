#include "StorageTestSupport.hpp"
#include <atlas/slam/VoxelSlamEngine.hpp>
#include <atlas/storage/VoxelMapArchive.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iterator>
#include <sstream>
#include <unordered_map>

namespace {
using namespace atlas;
constexpr uint64_t scan_ns = 100'000'000;
constexpr auto clock_source = timesync::ClockSource::Unsynchronized;

slam::VoxelSlamConfig configuration(bool close_loops) {
  slam::VoxelSlamConfig config;
  config.structural_references_enabled = true;
  config.live_loop_closure_enabled = close_loops;
  config.output_view_mask.enabled = true;
  config.temporal_canvas.enabled = false;
  config.geometric_change_filter_enabled = false;
  config.minimum_range_m = .2;
  // Preserve every corrected point in the complete RGB export even when the
  // camera receives no usable frames during the loop.
  config.camera_preview.enabled = true;
  config.camera_preview.persist_colors_for_export = true;
  config.camera_preview.clock_uncertainty_ns = 0;
  config.camera_preview.lidar_clock = clock_source;
  config.camera_preview.valid_for_ns = 60'000'000'000;
  config.camera_preview.expected_rotation = {1,0,0,0,1,0,0,0,1};
  config.registration.max_query_points = 350;
  config.input_voxel_size_m = .06;
  config.maximum_speed_m_s = 4.;
  return config;
}

sensors::LidarFrame scan(int index, bool partial) {
  sensors::LidarFrame frame;
  frame.timestamp = {1'000'000'000 + index * scan_ns, clock_source};
  frame.duration_ns = scan_ns;
  // Hold a measured corner, walk 3.78 m, then return to the physical origin.
  const double outbound = std::clamp((index - 118) * .14, 0., 3.78);
  const double inbound = std::clamp((181 - index) * .14, 0., 3.78);
  const double position_y = std::min(outbound, inbound);
  const double imposed_bias = std::clamp((index - 145) / 36., 0., 1.) * .087;
  const double tangent_bias = partial ? .65*imposed_bias : 0.;
  const double height_bias = partial ? .70*imposed_bias : 0.;
  auto add = [&](double x, double y, double z) {
    frame.points.push_back({float(x), float(y - position_y), float(z), scan_ns});
  };
  // These measurements dominate ordinary registration. Systematically bias
  // them on the return. The independent frontal reference remains stationary.
  for (int a = -22; a <= 22; ++a) for (int b = -20; b <= 20; ++b) {
    const double u = a * .11, v = b * .10;
    add(4 + imposed_bias, u + 1. + tangent_bias, v + height_bias);
    add(5 + u + imposed_bias, -2.4 + tangent_bias, v + height_bias);
    add(5 + u + imposed_bias, v + 1. + tangent_bias, -1.4 + height_bias);
  }
  for (int a = -15; a <= 15; ++a) for (int b = -15; b <= 15; ++b) {
    const double u = a * .075, v = b * .075;
    add(-2.8, u, v + .3);
    if (!partial) add(-1.6 + u, 1.8, v + .3);
    add(-1.6 + u, v, -1.);
  }
  return frame;
}

Eigen::Isometry3d transform(const slam::PoseEstimate& p) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::Quaterniond(p.qw,p.qx,p.qy,p.qz).toRotationMatrix();
  t.translation() = Eigen::Vector3d(p.x_m,p.y_m,p.z_m);
  return t;
}

void test_return(bool partial) {
  slam::VoxelSlamEngine corrected(configuration(true)), original(configuration(false));
  uint64_t imu_ns = 900'000'000;
  for (int index = 0; index < 255; ++index) {
    const auto frame = scan(index, partial);
    for (; imu_ns <= frame.timestamp.nanoseconds + scan_ns + 10'000'000; imu_ns += 5'000'000) {
      imu::ImuSample imu;
      imu.timestamp = {imu_ns, clock_source};
      imu.accel_z_m_s2 = 9.80665F;
      original.on_imu_sample(imu);
      corrected.on_imu_sample(imu);
    }
    for (auto* engine : {&original, &corrected}) {
      engine->on_lidar_frame(frame);
      engine->wait_until_idle();
    }
  }
  // Check the live published frame before finish or export.
  const auto stats = corrected.stats();
  std::cout << "Saved reference rank " << corrected.reference_status().observability_rank
            << ", attempts " << stats.live_loop_attempts << ", result " << stats.live_loop_last_reason << '\n';
  REQUIRE(stats.live_loop_closures == 1 && stats.live_loop_last_reference_id == 1);
  REQUIRE(stats.live_loop_attempts >= 2 && original.stats().live_loop_closures == 0);
  REQUIRE(stats.live_loop_last_reference_rank == (partial ? 2 : 3));
  REQUIRE(stats.live_loop_partial_closures == (partial ? 1 : 0));
  const Eigen::Vector3d initial_error = transform(*original.latest_pose()).translation();
  const Eigen::Vector3d final_error = transform(*corrected.latest_pose()).translation();
  const double before = partial ? std::hypot(initial_error.x(), initial_error.z()) : initial_error.norm();
  const double after = partial ? std::hypot(final_error.x(), final_error.z()) : final_error.norm();
  if (partial)
    std::cout << "Partial return XYZ (m): " << initial_error.transpose() << " -> " << final_error.transpose() << '\n';
  REQUIRE(before > .045 && after < .015);
  if (partial) {
    REQUIRE(std::abs(initial_error.y()) > .025);
    REQUIRE(std::abs(initial_error.y() - final_error.y()) < .001);
    REQUIRE(std::abs(initial_error.z()) > .015 && std::abs(final_error.z()) < .005);
  }
  const auto baseline = original.trajectory(), trajectory = corrected.trajectory();
  REQUIRE(trajectory.size() == baseline.size());
  std::unordered_map<uint64_t, Eigen::Isometry3d> transforms;
  for (size_t i = 0; i < trajectory.size(); ++i)
    transforms.emplace(baseline[i].timestamp.nanoseconds, transform(trajectory[i]) * transform(baseline[i]).inverse());
  const auto points = corrected.map_points(1000000), raw = original.map_points(1000000);
  REQUIRE(!points.empty() && points.size() == raw.size());
  size_t moved = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector3d p(raw[i].x_m,raw[i].y_m,raw[i].z_m);
    const Eigen::Vector3d q(points[i].x_m,points[i].y_m,points[i].z_m);
    REQUIRE((transforms.at(raw[i].observation_timestamp_ns) * p - q).norm() < 1e-7);
    if ((p - q).norm() > .02) ++moved;
  }
  REQUIRE(moved > 100);
  corrected.finish();
  TempDirectory temp;
  corrected.export_trajectory(temp.path / "trajectory.csv");
  corrected.export_ply(temp.path / "map.ply");
  corrected.export_full_rgb_ply(temp.path / "full.ply");
  corrected.save_map(temp.path / "archive");
  const auto archive = storage::VoxelMapArchive::load(temp.path / "archive");
  for (const auto& p : points) REQUIRE(archive.find_at(p));
  corrected.export_session_report(temp.path / "session.txt");
  std::ifstream report_file(temp.path / "session.txt"), archive_report_file(temp.path / "archive/slam_session.txt");
  const std::string report{std::istreambuf_iterator<char>(report_file), {}};
  const std::string archive_report{std::istreambuf_iterator<char>(archive_report_file), {}};
  REQUIRE(report == archive_report);
  REQUIRE(report.find("archive_output_voxels=" + std::to_string(archive.voxel_count()) + "\n") != std::string::npos);
  REQUIRE(report.find("live_loop_closures=1\n") != std::string::npos);
  REQUIRE(report.find("live_loop_last_reference_rank=" + std::to_string(partial ? 2 : 3) + "\n") != std::string::npos);
  std::ifstream ply(temp.path / "map.ply"), full(temp.path / "full.ply");
  std::string line;
  while (std::getline(ply,line) && line != "end_header") {}
  while (std::getline(full,line) && line != "end_header") {}
  for (const auto& point : points) {
    double x, y, z, fx, fy, fz;
    unsigned intensity, fi, r, g, b, valid;
    REQUIRE(std::getline(ply,line));
    std::istringstream row(line);
    REQUIRE(row >> x >> y >> z >> intensity);
    REQUIRE(std::hypot(x-point.x_m, y-point.y_m, z-point.z_m) < 1e-8);
    REQUIRE(full >> fx >> fy >> fz >> fi >> r >> g >> b >> valid);
    REQUIRE(fx == x && fy == y && fz == z && fi == intensity && valid == 0);
  }
  REQUIRE(!(full >> line));
  std::ifstream csv(temp.path / "trajectory.csv");
  std::getline(csv,line);
  for (const auto& pose : trajectory) {
    REQUIRE(std::getline(csv,line));
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    uint64_t timestamp; double x,y,z;
    REQUIRE(row >> timestamp >> x >> y >> z);
    REQUIRE(timestamp == pose.timestamp.nanoseconds && std::hypot(x-pose.x_m,y-pose.y_m,z-pose.z_m)<1e-8);
  }
  std::cout << "Synthetic return, position error " << before << " -> " << after
            << " m, " << moved << " map points corrected\n";
}
}

int main() { test_return(false); test_return(true); }
