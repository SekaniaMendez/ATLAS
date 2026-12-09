#pragma once

#include <atlas/slam/camera_preview_config.hpp>
#include "CameraRgbStorage.hpp"
#include "ContinuousCameraSync.hpp"
#include <atlas/slam/SparseVoxelMap.hpp>
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <atlas/sensors/LidarFrame.hpp>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>

namespace atlas::slam {
class CameraPreviewColorizer {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;
  using Now = std::function<TimePoint()>;
  explicit CameraPreviewColorizer(CameraPreviewConfig config,
      Now now = [] { return std::chrono::steady_clock::now(); },
      std::shared_ptr<ContinuousCameraSync> sync = {});
  bool submit(sensors::CameraRgbFrame frame);
  [[nodiscard]] bool active() const;
  void invalidate();
  [[nodiscard]] CameraSyncEstimate sync_estimate() const;
  [[nodiscard]] std::vector<ProjectedCameraColor> project(
      std::span<const sensors::LidarPoint> points, timesync::SensorTimestamp scan_end,
      uint64_t scan_begin_ns = 0,
      std::shared_ptr<const sensors::CameraRgbFrame>* matched_image = nullptr) const;
 private:
  bool active_locked() const;
  CameraPreviewConfig config_;
  Now now_;
  TimePoint deadline_;
  mutable std::mutex mutex_;
  mutable bool invalidated_ = false;
  mutable std::deque<std::shared_ptr<const sensors::CameraRgbFrame>> frames_;
  std::optional<uint64_t> last_phone_timestamp_;
  std::shared_ptr<ContinuousCameraSync> sync_;
  mutable uint64_t sync_epoch_ = 0;
  bool profile_matches_ = true, camera_tracking_normal_ = true;
  mutable size_t buffered_rgb_bytes_ = 0;
};

}  // namespace atlas::slam
