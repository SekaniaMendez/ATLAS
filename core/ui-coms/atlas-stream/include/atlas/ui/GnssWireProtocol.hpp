#pragma once
#include <atlas/ui/WireProtocol.hpp>
#include <array>

namespace atlas::ui::wire {
inline constexpr uint32_t kSensorStatusGnss = 3;
inline constexpr uint16_t kGnssVersion = 1;
inline constexpr size_t kGnssPrefixSize = 16;
inline constexpr size_t kGnssPointSize = 40;
inline constexpr size_t kGnssMaximumPoints = 10'000;
enum class ControlPointFrame : uint32_t { SlamLocal = 1, EnuLocal = 2 };
inline constexpr uint32_t kControlAccepted = 1, kControlValidation = 2,
                          kControlRejected = 4, kControlRtkFixed = 8;
struct ControlPoint {
  uint32_t id = 0, flags = kControlAccepted | kControlRtkFixed;
  uint64_t timestamp_ns = 0;
  std::array<float, 3> position_m{};
  float sigma_horizontal_m = 0, sigma_vertical_m = 0, residual_m = 0;
};
struct ControlPointSnapshot {
  ControlPointFrame coordinate_frame = ControlPointFrame::SlamLocal;
  uint64_t timestamp_ns = 0;
  std::vector<ControlPoint> points;
};
/// Full replacement in the same metric frame as the current world point cloud.
/// These are separate GNSS control observations, never surface measurements.
[[nodiscard]] std::vector<std::byte> encode_control_points(const ControlPointSnapshot&, uint32_t sequence);
} // namespace atlas::ui::wire
