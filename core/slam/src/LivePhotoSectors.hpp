#pragma once
#include "CameraRgbStorage.hpp"
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <atlas/slam/ISlamEngine.hpp>
#include <filesystem>
#include <memory>

namespace atlas::slam {
/// Optional presentation export. One pending image at most; no disk I/O on the SLAM worker.
class LivePhotoSectors {
 public:
  enum class Mode { Live, Replay };
  explicit LivePhotoSectors(const std::filesystem::path& new_directory, Mode mode = Mode::Live, bool save_returns = false);
  ~LivePhotoSectors();
  void offer(const PoseEstimate& pose, std::shared_ptr<const sensors::CameraRgbFrame> image,
             std::span<const MapPoint> world, std::span<const ProjectedCameraColor> pixels);
  void finish();
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
