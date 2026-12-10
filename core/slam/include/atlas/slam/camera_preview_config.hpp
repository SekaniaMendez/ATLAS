#pragma once

#include <atlas/timesync/SensorTimestamp.hpp>
#include <array>
#include <cstdint>
#include <filesystem>
#include <cstddef>

namespace atlas::slam {
/// Explicit, short-lived permission to display experimental RGB. This is not
/// a calibration certificate and never enables color evidence in mapping.
struct CameraPreviewConfig {
  bool enabled = false;
  /// Preserve a separate, explicitly unverified RGB subset for later export.
  /// Requires enabled; never changes the ordinary map or its color evidence.
  bool persist_colors_for_export = false;
  /// Fresh rolling motion fits replace the fixed-file permission. No automatic
  /// calibration verification and no unlimited extrapolation of an old fit.
  bool continuous_time_sync = false;
  std::filesystem::path rgb_archive_path;
  std::filesystem::path semantic_directory;
  std::filesystem::path photo_sector_directory;
  bool save_photo_returns = false;
  size_t maximum_display_voxels = 2'000'000;
  int64_t phone_to_lidar_offset_ns = 0;
  uint64_t clock_uncertainty_ns = UINT64_MAX; // empirical estimate, not a bound
  timesync::ClockSource lidar_clock = timesync::ClockSource::Unknown;
  uint64_t maximum_time_error_ns = 50'000'000;
  uint64_t valid_for_ns = 0; // >0 and <=900 s, measured with a steady clock
  std::array<double, 9> expected_rotation{}; // camera <- LiDAR, row major
  std::array<double, 3> expected_translation{};
};
}  // namespace atlas::slam
