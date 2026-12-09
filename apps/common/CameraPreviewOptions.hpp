#pragma once

#include "CameraFusionOptions.hpp"
#include <atlas/slam/camera_preview_config.hpp>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace atlas::apps {
/// Explicit display permission, separate from the verified fusion options.
struct CameraPreviewOptions {
  bool continuous_time_sync = false;
  std::optional<size_t> display_voxels;
  std::optional<int64_t> offset;
  std::optional<uint64_t> uncertainty, valid_for_s;
  std::optional<timesync::ClockSource> clock;
  std::optional<std::array<double, 9>> rotation;
  std::optional<std::array<double, 3>> translation;

  [[nodiscard]] bool specified() const {
    return continuous_time_sync || display_voxels || offset || uncertainty || clock || valid_for_s || rotation || translation;
  }

  template<size_t N> static std::array<double, N> vector(const std::string& text) {
    std::array<double, N> values{};
    size_t start = 0;
    for (size_t i = 0; i < N; ++i) {
      const size_t end = text.find(',', start);
      if ((i + 1 < N) != (end != std::string::npos))
        throw std::runtime_error("RGB preview transform has the wrong number of comma-separated values");
      const std::string part = text.substr(start, end == std::string::npos ? end : end - start);
      size_t consumed = 0;
      const double value = std::stod(part, &consumed);
      if (consumed != part.size() || !std::isfinite(value))
        throw std::runtime_error("RGB preview transform must contain finite numbers");
      values[i] = value;
      start = end == std::string::npos ? text.size() : end + 1;
    }
    return values;
  }

  bool parse(const std::string& option, int& index, int argc, char** argv) {
    if (option == "--rgb-preview-continuous-sync") { continuous_time_sync = true; return true; }
    if (option != "--rgb-preview-display-voxels" && option != "--rgb-preview-offset-ns" && option != "--rgb-preview-uncertainty-ns" &&
        option != "--rgb-preview-lidar-clock" && option != "--rgb-preview-valid-for-s" &&
        option != "--rgb-preview-rotation" && option != "--rgb-preview-translation") return false;
    if (++index >= argc) throw std::runtime_error("Missing value for " + option);
    const std::string value = argv[index];
    if (option == "--rgb-preview-display-voxels") display_voxels = CameraFusionOptions::number<size_t>(value);
    else if (option == "--rgb-preview-offset-ns") offset = CameraFusionOptions::number<int64_t>(value);
    else if (option == "--rgb-preview-uncertainty-ns") uncertainty = CameraFusionOptions::number<uint64_t>(value);
    else if (option == "--rgb-preview-valid-for-s") valid_for_s = CameraFusionOptions::number<uint64_t>(value);
    else if (option == "--rgb-preview-rotation") rotation = vector<9>(value);
    else if (option == "--rgb-preview-translation") translation = vector<3>(value);
    else if (value == "unsynchronized") clock = timesync::ClockSource::Unsynchronized;
    else if (value == "ptp") clock = timesync::ClockSource::Ptp;
    else if (value == "gps") clock = timesync::ClockSource::Gps;
    else throw std::runtime_error("RGB preview LiDAR clock must be unsynchronized, ptp or gps");
    return true;
  }

  slam::CameraPreviewConfig config(bool slam_enabled, bool strict_camera_options = false) const {
    slam::CameraPreviewConfig result;
    if (!specified()) return result;
    if (strict_camera_options)
      throw std::runtime_error("--rgb-preview-* and --camera-* are mutually exclusive");
    if (!slam_enabled || !clock || !rotation || !translation ||
        (!continuous_time_sync && (!offset || !uncertainty || !valid_for_s)))
      throw std::runtime_error("RGB preview requires --slam, clock, rotation, translation and either continuous sync or all measured timing options");
#ifndef ATLAS_HAS_UI_STREAM
    throw std::runtime_error("RGB preview requires a build with ATLAS_ENABLE_UI_STREAM=ON");
#endif
    if (continuous_time_sync && (offset || uncertainty || valid_for_s))
      throw std::runtime_error("Continuous RGB sync must not reuse a fixed offset, uncertainty or validity");
    if (display_voxels && (*display_voxels < 1000 || *display_voxels > 5'000'000))
      throw std::runtime_error("RGB display voxel budget must be between 1000 and 5000000");
    if (!continuous_time_sync && *uncertainty > result.maximum_time_error_ns)
      throw std::runtime_error("RGB preview uncertainty exceeds the 50 ms display budget");
    if (!continuous_time_sync && (*valid_for_s == 0 || *valid_for_s > 900))
      throw std::runtime_error("RGB preview validity must be between 1 and 900 seconds");
    const auto& r = *rotation;
    for (size_t row = 0; row < 3; ++row) {
      for (size_t other = 0; other < 3; ++other) {
        double dot = 0;
        for (size_t col = 0; col < 3; ++col) dot += r[row * 3 + col] * r[other * 3 + col];
        if (!std::isfinite(dot) || std::abs(dot - (row == other ? 1.0 : 0.0)) > 1e-3)
          throw std::runtime_error("RGB preview rotation must be orthonormal");
      }
    }
    const double determinant = r[0] * (r[4] * r[8] - r[5] * r[7]) -
        r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
    if (!std::isfinite(determinant) || std::abs(determinant - 1.0) > 1e-3)
      throw std::runtime_error("RGB preview rotation must have determinant +1");
    for (const double value : *translation)
      if (!std::isfinite(value)) throw std::runtime_error("RGB preview translation must be finite");
    result.enabled = true;
    result.continuous_time_sync = continuous_time_sync;
    if (display_voxels) result.maximum_display_voxels = *display_voxels;
    result.phone_to_lidar_offset_ns = offset.value_or(0);
    result.clock_uncertainty_ns = uncertainty.value_or(UINT64_MAX);
    result.lidar_clock = *clock;
    result.valid_for_ns = valid_for_s.value_or(0) * 1'000'000'000ULL;
    result.expected_rotation = *rotation;
    result.expected_translation = *translation;
    return result;
  }
};
}  // namespace atlas::apps
