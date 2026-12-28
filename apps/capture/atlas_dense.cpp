// Offline helper for tools/capture/reconstruct.py. Native int32 streams:
// stdin = seed XYZ in mm, stdout = additional measured XYZ in mm + intensity.
// In adaptive mode both record layouts append one int32 priority per point.
#include "DenseMap.hpp"
#include "ImuTracker.hpp"
#include "LiDARFilter.hpp"
#include <atlas/storage/Capture.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace {
using namespace atlas;
using namespace atlas::dense;
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Path = std::filesystem::path;
using Report = std::map<std::string, std::string>;
using Knots = std::vector<slam::ImuTracker::Knot>;

struct Pose {
  uint64_t t, segment;
  Vec p;
  Quat q;
  uint32_t segment_start;
};

Report read_report(const Path& file) {
  Report result;
  std::ifstream stream(file);
  for (std::string line; std::getline(stream, line);) {
    const auto split = line.find('=');
    if (split != std::string::npos) result.emplace(line.substr(0, split), line.substr(split + 1));
  }
  if (!stream.eof() || result.empty()) throw std::runtime_error("Cannot read " + file.string());
  return result;
}

std::vector<Pose> read_poses(const Path& file) {
  std::ifstream stream(file);
  std::string line;
  if (!std::getline(stream, line) || line != "timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id")
    throw std::runtime_error("Expected ATLAS trajectory with segment_id");
  std::vector<Pose> poses;
  uint32_t start = 1;
  while (std::getline(stream, line)) {
    Pose pose{};
    const bool valid = std::count(line.begin(), line.end(), ',') == 8;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    if (!valid || !(row >> pose.t >> pose.p.x() >> pose.p.y() >> pose.p.z()
                 >> pose.q.x() >> pose.q.y() >> pose.q.z() >> pose.q.w() >> pose.segment)
        || !(row >> std::ws).eof() || !pose.p.allFinite() || !pose.q.coeffs().allFinite()
        || std::abs(pose.q.norm() - 1.) > 1e-5 || poses.size() >= UINT32_MAX - 1
        || (!poses.empty() && (pose.t <= poses.back().t || pose.segment < poses.back().segment)))
      throw std::runtime_error("Invalid or unordered trajectory");
    pose.q.normalize();
    if (!poses.empty() && (pose.segment != poses.back().segment || pose.t - poses.back().t > 150'000'000))
      start = static_cast<uint32_t>(poses.size() + 1);
    pose.segment_start = start;
    poses.push_back(pose);
  }
  if (!stream.eof() || poses.size() < 2) throw std::runtime_error("Incomplete trajectory");
  return poses;
}

sensors::LidarViewMaskConfig mask(const Report& r, const std::string& prefix) {
  sensors::LidarViewMaskConfig result;
  result.enabled = r.at(prefix + "enabled") == "1";
  result.forward_yaw_degrees = std::stod(r.at(prefix + "forward_yaw_degrees"));
  result.horizontal_fov_degrees = std::stod(r.at(prefix + "horizontal_fov_degrees"));
  result.validate();
  return result;
}

// Interpolate the small rotational correction between accepted poses at IMU
// knots, then SLERP within each IMU interval. Both endpoints remain anchored
// to the exported trajectory, including any structural loop corrections.
Knots corrected_path(const Pose& a, const Pose& b, const slam::ImuTracker& imu) {
  auto path = imu.path(a.t, b.t);
  if (!path) return {};
  const Quat residual = b.q * (a.q * path->back().rotation).conjugate();
  for (auto& knot : *path) {
    const double fraction = double(knot.time_ns - a.t) / double(b.t - a.t);
    knot.rotation = (Quat::Identity().slerp(fraction, residual) * a.q * knot.rotation).normalized();
  }
  return std::move(*path);
}

void reconstruct(const Path& dir, bool adaptive) {
  const auto report = read_report(dir / "slam_session.txt");
  const auto poses = read_poses(dir / "trayectoria.csv");
  const auto clock = std::stoi(report.at("clock_source"));
  const double near_m = std::stod(report.at("minimum_range_m"));
  const double far_m = std::stod(report.at("maximum_range_m"));
  if (!(near_m > 0 && far_m > near_m && std::isfinite(far_m)) ||
      std::stod(report.at("canvas_voxel_size_m")) != .05 ||
      std::stoull(report.at("scan_duration_ns")) != 100'000'000 ||
      std::stoull(report.at("scans_accepted")) != poses.size())
    throw std::runtime_error("Expected matching 5 cm ATLAS map and 100 ms trajectory");
  storage::CaptureReader reader(dir / "raw");
  preprocessing::LiDARFilter filter(static_cast<float>(near_m),
      reader.metadata().starts_with("source=MID-360 raw bus\n"), mask(report, "view_mask_"));
  const auto output = mask(report, "output_view_mask_");
  slam::VoxelSlamConfig config;
  auto rotation = report.at("imu_to_lidar_rotation_xyzw");
  std::replace(rotation.begin(), rotation.end(), ',', ' ');
  std::istringstream extrinsics(rotation);
  double norm = 0;
  for (double& x : config.imu_to_lidar_rotation_xyzw) {
    if (!(extrinsics >> x) || !std::isfinite(x)) throw std::runtime_error("Invalid IMU extrinsics");
    norm += x * x;
  }
  if (std::abs(norm - 1.) > 1e-5) throw std::runtime_error("Invalid IMU rotation");
  slam::ImuTracker imu(config);
  DenseMap map;
  Millimetres seed;
  while (std::cin.read(reinterpret_cast<char*>(seed.data()), sizeof(seed))) {
    int32_t rank = 0;
    if (adaptive && !std::cin.read(reinterpret_cast<char*>(&rank), sizeof(rank)))
      throw std::runtime_error("Missing refinement priority");
    map.seed(seed, rank);
  }
  if (!std::cin.eof() || std::cin.gcount() || !map.size()) throw std::runtime_error("Invalid seed cloud");

  uint64_t transformed = 0, skipped = 0, added = 0;
  auto emit = [&](const Millimetres& p, uint8_t intensity, int32_t rank) {
    const int32_t record[]{p[0], p[1], p[2], intensity, rank};
    std::cout.write(reinterpret_cast<const char*>(record), (adaptive ? 5 : 4) * sizeof(int32_t));
    ++added;
  };
  // A short queue covers ordinary packet reordering between LiDAR and IMU.
  // Gaps without gyro support are skipped, never extrapolated.
  std::deque<sensors::LidarFrame> pending;
  std::optional<uint32_t> sensor;
  std::optional<uint64_t> last_packet;
  const auto check_sensor = [&](const auto& packet) {
    if (!sensor) sensor = packet.sensor_id;
    if (*sensor != packet.sensor_id || int(packet.timestamp.source) != clock)
      throw std::runtime_error("Unexpected sensor or clock change during reconstruction");
  };
  size_t scan = 1;
  size_t cached = 0;
  Knots path;
  auto process = [&](const sensors::LidarFrame& frame) {
    for (const auto& point : frame.points) {
      const Vec sensor(point.x_m, point.y_m, point.z_m);
      if (sensor.squaredNorm() > far_m * far_m || !output.keeps(sensor.x(), sensor.y(), sensor.z())) continue;
      if (point.offset_ns > frame.duration_ns)
        throw std::runtime_error("LiDAR point outside packet interval");
      const uint64_t t = frame.timestamp.nanoseconds + point.offset_ns;
      while (scan < poses.size() && poses[scan].t < t) ++scan;
      if (scan >= poses.size() || t <= poses[scan-1].t || poses[scan].segment_start > scan) {
        ++skipped;
        continue;
      }
      const auto& a = poses[scan-1];
      const auto& b = poses[scan];
      if (cached != scan) {
        path = corrected_path(a, b, imu);
        cached = scan;
      }
      if (path.empty()) { ++skipped; continue; }
      const double u = double(t - a.t) / double(b.t - a.t);
      const Vec world = (a.p + u * (b.p - a.p) + slam::ImuTracker::at(path, t) * sensor) * 1000.;
      if (!world.allFinite() || world.minCoeff() < INT32_MIN || world.maxCoeff() > INT32_MAX)
        throw std::runtime_error("Dense point outside LAS range");
      Millimetres xyz;
      for (int i = 0; i < 3; ++i) xyz[i] = static_cast<int32_t>(std::nearbyint(world[i]));
      map.observe(xyz, point.reflectivity, static_cast<uint32_t>(scan), b.segment_start, emit);
      ++transformed;
    }
  };
  while (auto event = reader.next()) {
    if (const auto* sample = std::get_if<imu::ImuSample>(&event->data)) {
      check_sensor(*sample);
      imu.add(*sample);
    } else if (const auto* frame = std::get_if<sensors::LidarFrame>(&event->data)) {
      check_sensor(*frame);
      const auto begin = frame->timestamp.nanoseconds;
      if (frame->duration_ns > config.max_scan_duration_ns || begin > UINT64_MAX - frame->duration_ns)
        throw std::runtime_error("Invalid LiDAR packet interval");
      if (last_packet && begin <= *last_packet) {
        if (*last_packet - begin > config.max_scan_duration_ns)
          throw std::runtime_error("LiDAR clock moved backwards");
        continue; // Same duplicate / late packet policy as the odometry engine.
      }
      last_packet = begin;
      pending.push_back(filter.filter(*frame).frame);
    }
    while (!pending.empty()) {
      const auto& front = pending.front();
      const auto t = front.timestamp.nanoseconds;
      const auto latest = imu.latest_time();
      if (pending.size() < 2048 && (latest <= t || latest - t < uint64_t(front.duration_ns) + 150'000'000)) break;
      process(front);
      pending.pop_front();
    }
  }
  for (const auto& frame : pending) process(frame);
  std::cout.flush();
  if (!std::cout || !transformed) throw std::runtime_error("No aligned returns or failed output");
  std::cerr << "transformed=" << transformed << " skipped=" << skipped << " added=" << added;
  if (adaptive) {
    const auto& stats = map.stats();
    std::cerr << " roots=" << map.size() << " geometry_cells=" << stats.geometry_cells
              << " region_cells=" << stats.region_cells << " yolo_cells=" << stats.yolo_cells
              << " geometry_added=" << stats.geometry_added << " region_added=" << stats.region_added
              << " yolo_added=" << stats.yolo_added;
    if (stats.example) {
      const auto& e = *stats.example;
      std::cerr << " selected=" << e.selected << " example_mm=[";
      for (size_t i = 0; i < e.points.size(); ++i) {
        const auto& p = e.points[i];
        std::cerr << (i ? ",[" : "[") << p[0] << ',' << p[1] << ',' << p[2] << ','
                  << unsigned(e.intensities[i]) << ']';
      }
      std::cerr << ']';
    }
  }
  std::cerr << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const bool adaptive = argc == 3 && std::string(argv[2]) == "--adaptive";
    if (argc != 2 && !adaptive)
      throw std::runtime_error("Use tools/capture/reconstruct.py with a session directory");
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    reconstruct(argv[1], adaptive);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "atlas_dense: " << e.what() << '\n';
    return 1;
  }
}
