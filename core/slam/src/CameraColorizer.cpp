#include "CameraColorizer.hpp"
#include "CameraPreview.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace atlas::slam {
namespace {
bool valid_image(const sensors::CameraRgbFrame& frame, uint64_t maximum_pixels) {
  const uint64_t pixels = uint64_t(frame.width) * frame.height;
  if (!frame.width || !frame.height || pixels > maximum_pixels ||
      frame.rgb.size() != pixels * 3 || !frame.timestamp_ns) return false;
  for (double v : frame.intrinsics) if (!std::isfinite(v)) return false;
  if (frame.intrinsics[0] <= 0 || frame.intrinsics[1] <= 0 ||
      frame.intrinsics[2] < 0 || frame.intrinsics[2] >= frame.width ||
      frame.intrinsics[3] < 0 || frame.intrinsics[3] >= frame.height) return false;
  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> r(frame.camera_from_lidar_rotation.data());
  const Eigen::Map<const Eigen::Vector3d> t(frame.camera_from_lidar_translation.data());
  if (!r.allFinite() || !t.allFinite() || t.norm() > 5 ||
      (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() > 1e-4 ||
      std::abs(r.determinant() - 1) > 1e-4) return false;
  return true;
}

std::vector<ProjectedCameraColor> project_image(std::span<const sensors::LidarPoint> points,
    const sensors::CameraRgbFrame* image, uint64_t image_time_ns, uint64_t scan_begin_ns,
    uint64_t maximum_distance_ns, size_t cell_size, double occlusion_tolerance_m) {
  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> r(image->camera_from_lidar_rotation.data());
  const Eigen::Map<const Eigen::Vector3d> t(image->camera_from_lidar_translation.data());
  struct Projection { size_t pixel, cell; double depth; };
  std::vector<Projection> projected(points.size(), {SIZE_MAX, 0, 0});
  const size_t columns = (image->width + cell_size - 1) / cell_size;
  std::vector<double> depth(columns * ((image->height + cell_size - 1) / cell_size),
                            std::numeric_limits<double>::infinity());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    if (scan_begin_ns) {
      if (scan_begin_ns > UINT64_MAX - p.offset_ns) continue;
      const auto acquired = scan_begin_ns + p.offset_ns;
      const auto distance = acquired > image_time_ns ? acquired - image_time_ns : image_time_ns - acquired;
      if (distance > maximum_distance_ns) continue;
    }
    const Eigen::Vector3d camera = r * Eigen::Vector3d(p.x_m, p.y_m, p.z_m) + t;
    const double z = -camera.z();
    if (!camera.allFinite() || z <= 0.05) continue;
    const double u = image->intrinsics[0] * camera.x() / z + image->intrinsics[2];
    const double v = image->intrinsics[3] - image->intrinsics[1] * camera.y() / z;
    if (!(u >= 0 && v >= 0 && u < image->width && v < image->height)) continue;
    const size_t x = static_cast<size_t>(u), y = static_cast<size_t>(v);
    const size_t cell = (y / cell_size) * columns + x / cell_size;
    projected[i] = {y * image->width + x, cell, z};
    depth[cell] = std::min(depth[cell], z);
  }
  std::vector<ProjectedCameraColor> result;
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& p = projected[i];
    if (p.pixel == SIZE_MAX || p.depth > depth[p.cell] + occlusion_tolerance_m) continue;
    ProjectedCameraColor color{.point_index = i};
    std::copy_n(image->rgb.data() + p.pixel * 3, 3, color.rgb.begin());
    color.pixel = static_cast<uint32_t>(p.pixel);
    color.depth_m = static_cast<float>(p.depth);
    color.camera_timestamp_ns = image->timestamp_ns;
    color.point_timestamp_ns = scan_begin_ns ? scan_begin_ns + points[i].offset_ns : image_time_ns;
    result.push_back(color);
  }
  return result;
}
}
CameraColorizer::CameraColorizer(CameraFusionConfig config) : config_(config) {
  if (!config.maximum_frames || !config.maximum_image_pixels || !config.depth_cell_pixels ||
      !config.maximum_time_error_ns || config.maximum_time_error_ns > 1'000'000'000 ||
      config.maximum_wait_ns > 1'000'000'000 || !std::isfinite(config.occlusion_tolerance_m) ||
      config.occlusion_tolerance_m < 0)
    throw std::invalid_argument("Invalid camera fusion configuration");
}
bool CameraColorizer::submit(sensors::CameraRgbFrame frame) {
  if (!valid_image(frame, config_.maximum_image_pixels)) return false;
  auto owned = std::make_shared<const sensors::CameraRgbFrame>(std::move(frame));
  std::lock_guard lock(mutex_);
  if (!frames_.empty() && owned->timestamp_ns <= frames_.back()->timestamp_ns) return false;
  frames_.push_back(std::move(owned));
  while (frames_.size() > config_.maximum_frames) frames_.pop_front();
  return true;
}

size_t CameraColorizer::colorize(std::span<sensors::LidarPoint> points, timesync::SensorTimestamp time, uint64_t scan_begin_ns) const {
  for (auto& point : points) { point.has_color = false; point.color_timestamp_ns = 0; }
  if (!config_.clock_alignment_verified || time.source != config_.lidar_clock ||
      time.source == timesync::ClockSource::Unknown ||
      config_.clock_uncertainty_ns > config_.maximum_time_error_ns) return 0;
  std::shared_ptr<const sensors::CameraRgbFrame> image;
  uint64_t image_time_ns = 0;
  uint64_t best = config_.maximum_time_error_ns - config_.clock_uncertainty_ns + 1;
  {
    std::lock_guard lock(mutex_);
    for (const auto& frame : frames_) {
      if (!frame->calibration_verified || !frame->tracking_normal) continue;
      // Offset arithmetic is checked without signed overflow, including INT64_MIN.
      const auto offset = config_.phone_to_lidar_offset_ns;
      uint64_t aligned = frame->timestamp_ns;
      if (offset >= 0) {
        if (aligned > UINT64_MAX - uint64_t(offset)) continue;
        aligned += uint64_t(offset);
      } else {
        const uint64_t magnitude = uint64_t(-(offset + 1)) + 1;
        if (aligned < magnitude) continue;
        aligned -= magnitude;
      }
      const uint64_t distance = aligned > time.nanoseconds ? aligned - time.nanoseconds : time.nanoseconds - aligned;
      if (distance < best) { best = distance; image = frame; image_time_ns = aligned; }
    }
  }
  if (!image) return 0;
  const auto colors = project_image(points, image.get(), image_time_ns, scan_begin_ns,
      config_.maximum_time_error_ns - config_.clock_uncertainty_ns,
      config_.depth_cell_pixels, config_.occlusion_tolerance_m);
  for (const auto& color : colors) {
    points[color.point_index].rgb = color.rgb;
    points[color.point_index].has_color = true;
    points[color.point_index].color_timestamp_ns = image->timestamp_ns;
  }
  return colors.size();
}

CameraPreviewColorizer::CameraPreviewColorizer(CameraPreviewConfig config, Now now,
    std::shared_ptr<ContinuousCameraSync> sync)
    : config_(config), now_(std::move(now)), sync_(std::move(sync)) {
  if (!now_) throw std::invalid_argument("Camera preview requires a steady clock");
  if (config_.persist_colors_for_export && !config_.enabled)
    throw std::invalid_argument("Persisting provisional colors requires camera preview enabled");
  if (!config_.enabled) return;
  if ((!config_.continuous_time_sync && (!config_.valid_for_ns || config_.valid_for_ns > 900'000'000'000ULL ||
        config_.clock_uncertainty_ns > config_.maximum_time_error_ns)) ||
      (config_.continuous_time_sync && !sync_) ||
      !config_.maximum_time_error_ns || config_.maximum_time_error_ns > 50'000'000 ||
      config_.lidar_clock == timesync::ClockSource::Unknown)
    throw std::invalid_argument("Invalid camera preview duration, clock or empirical time budget");
  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> r(config_.expected_rotation.data());
  const Eigen::Map<const Eigen::Vector3d> t(config_.expected_translation.data());
  if (!r.allFinite() || !t.allFinite() || t.norm() > 5 ||
      (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() > 1e-4 ||
      std::abs(r.determinant() - 1) > 1e-4)
    throw std::invalid_argument("Camera preview requires an explicit valid expected transform");
  if (!config_.continuous_time_sync) deadline_ = now_() + std::chrono::nanoseconds(config_.valid_for_ns);
}

bool CameraPreviewColorizer::active_locked() const {
  if (!config_.enabled || invalidated_) return false;
  if (!config_.continuous_time_sync && now_() >= deadline_) {
    invalidated_ = true; frames_.clear(); buffered_rgb_bytes_=0; return false;
  }
  return true;
}
bool CameraPreviewColorizer::active() const {
  std::lock_guard lock(mutex_);
  return active_locked();
}
void CameraPreviewColorizer::invalidate() {
  std::lock_guard lock(mutex_);
  invalidated_ = true; frames_.clear(); buffered_rgb_bytes_=0;
}
CameraSyncEstimate CameraPreviewColorizer::sync_estimate() const {
  if (!sync_) return {};
  auto result=sync_->estimate();
  std::lock_guard lock(mutex_);
  if (!profile_matches_) {result.ready=false;result.state="waiting_profile";result.reason="profile_or_lens_mismatch";}
  else if (!camera_tracking_normal_) {result.ready=false;result.state="waiting_motion";result.reason="camera_tracking_unavailable";}
  return result;
}
bool CameraPreviewColorizer::submit(sensors::CameraRgbFrame frame) {
  if (!valid_image(frame, 640 * 480)) return false;
  std::lock_guard lock(mutex_);
  if (!active_locked()) return false;
  if (sync_) {
    const auto epoch=sync_->estimate().epoch;
    if (epoch!=sync_epoch_) {
      frames_.clear(); buffered_rgb_bytes_=0;last_phone_timestamp_.reset();sync_epoch_=epoch;
    }
  }
  if (last_phone_timestamp_ && frame.timestamp_ns <= *last_phone_timestamp_) {
    if (frame.timestamp_ns < *last_phone_timestamp_) {
      if (!config_.continuous_time_sync) invalidated_ = true;
      frames_.clear();buffered_rgb_bytes_=0;
    }
    return false;
  }
  last_phone_timestamp_ = frame.timestamp_ns;
  // The supplied candidate is pinned independently of any certificate flag.
  // Tolerance accommodates the iOS Float encoding, not a different calibration.
  bool expected = frame.lens_matches_calibration;
  for (size_t i = 0; i < 9; ++i)
    expected &= std::abs(frame.camera_from_lidar_rotation[i] - config_.expected_rotation[i]) <= 1e-6;
  for (size_t i = 0; i < 3; ++i)
    expected &= std::abs(frame.camera_from_lidar_translation[i] - config_.expected_translation[i]) <= 1e-6;
  profile_matches_=expected;camera_tracking_normal_=frame.tracking_normal;
  if (!expected) {
    if (!config_.continuous_time_sync) invalidated_ = true;
    frames_.clear();buffered_rgb_bytes_=0;return false;
  }
  if (!frame.tracking_normal) {frames_.clear();buffered_rgb_bytes_=0;return false;}
  buffered_rgb_bytes_+=frame.rgb.size();
  frames_.push_back(std::make_shared<const sensors::CameraRgbFrame>(std::move(frame)));
  const size_t maximum_frames=config_.continuous_time_sync?225:6;
  while (frames_.size()>maximum_frames || buffered_rgb_bytes_>64*1024*1024) {
    buffered_rgb_bytes_-=frames_.front()->rgb.size();frames_.pop_front();
  }
  return true;
}

std::vector<ProjectedCameraColor> CameraPreviewColorizer::project(
    std::span<const sensors::LidarPoint> points, timesync::SensorTimestamp time,
    uint64_t scan_begin_ns, std::shared_ptr<const sensors::CameraRgbFrame>* matched_image) const {
  if (matched_image) matched_image->reset();
  std::shared_ptr<const sensors::CameraRgbFrame> image;
  uint64_t image_time_ns = 0;
  uint64_t tolerance = 0;
  uint64_t image_epoch = 0;
  {
    std::lock_guard lock(mutex_);
    if (!active_locked()) return {};
    if (!profile_matches_ || !camera_tracking_normal_) return {};
    if (sync_) {
      const auto alignment=sync_->estimate();
      if (alignment.epoch!=sync_epoch_) {
        frames_.clear();buffered_rgb_bytes_=0;sync_epoch_=alignment.epoch;return {};
      }
      if (!alignment.ready) return {};
      image_epoch=alignment.epoch;
    } else tolerance = config_.maximum_time_error_ns - config_.clock_uncertainty_ns;
    if (time.source != config_.lidar_clock) {
      if (!config_.continuous_time_sync) invalidated_ = true;
      frames_.clear();buffered_rgb_bytes_=0;return {};
    }
    // A continuous-sync image may coincide with returns near the start of a
    // scan, even when the scan end is more than the remaining budget away.
    // Keep one exposure/depth buffer per scan. Each return still has to meet
    // that exposure's own clock budget in project_image.
    const uint64_t begin = sync_ && scan_begin_ns ? scan_begin_ns : time.nanoseconds;
    if (begin > time.nanoseconds) return {};
    const uint64_t middle = std::midpoint(begin, time.nanoseconds);
    uint64_t best = UINT64_MAX;
    for (const auto& frame : frames_) {
      uint64_t aligned = frame->timestamp_ns;
      auto offset = config_.phone_to_lidar_offset_ns;
      uint64_t candidate_tolerance=tolerance;
      if (sync_) {
        const auto alignment=sync_->estimate(frame->timestamp_ns);
        if (!alignment.ready || alignment.uncertainty_ns>config_.maximum_time_error_ns) continue;
        offset=alignment.offset_ns;candidate_tolerance=config_.maximum_time_error_ns-alignment.uncertainty_ns;
      }
      if (offset >= 0) {
        if (aligned > UINT64_MAX - uint64_t(offset)) continue;
        aligned += uint64_t(offset);
      } else {
        const uint64_t magnitude = uint64_t(-(offset + 1)) + 1;
        if (aligned < magnitude) continue;
        aligned -= magnitude;
      }
      const uint64_t nearest = std::clamp(aligned, begin, time.nanoseconds);
      const uint64_t gap = aligned >= nearest ? aligned - nearest : nearest - aligned;
      if (gap > candidate_tolerance) continue;
      const uint64_t distance = aligned >= middle ? aligned - middle : middle - aligned;
      if (!image || distance < best) {
        best=distance;image=frame;image_time_ns=aligned;tolerance=candidate_tolerance;
      }
    }
  }
  if (!image) return {};
  auto result = project_image(points, image.get(), image_time_ns, scan_begin_ns,
                              tolerance, 4, 0.05);
  // A long projection cannot extend permission beyond its steady deadline.
  if (!active()) return {};
  if (sync_) {
    const auto alignment=sync_->estimate(image->timestamp_ns);
    if (!alignment.ready || alignment.epoch!=image_epoch) return {};
    std::lock_guard lock(mutex_);
    if (!profile_matches_ || !camera_tracking_normal_) return {};
  }
  if (matched_image && !result.empty()) *matched_image = image;
  return result;
}

}  // namespace atlas::slam
