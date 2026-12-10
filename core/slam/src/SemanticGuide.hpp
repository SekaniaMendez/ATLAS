#pragma once
#include "CameraRgbStorage.hpp"
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <atlas/slam/ISlamEngine.hpp>
#include <filesystem>
#include <memory>

namespace atlas::slam {
/// Sends synchronized, visible observations to the local YOLO worker. The raw
/// recorder and registration never depend on a classifier decision.
class SemanticGuide {
 public:
  explicit SemanticGuide(std::filesystem::path directory);
  ~SemanticGuide();
  void offer(const PoseEstimate& pose, std::shared_ptr<const sensors::CameraRgbFrame> image,
             std::span<const MapPoint> world, std::span<const ProjectedCameraColor> pixels);
  void finish();
  bool excluded(const MapPoint& point) const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
