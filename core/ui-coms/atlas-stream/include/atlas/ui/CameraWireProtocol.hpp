#pragma once
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace atlas::ui::camera_wire {
inline constexpr size_t header_size = 12, metadata_size = 148;
inline constexpr uint32_t maximum_pixels = 640 * 480;
inline constexpr size_t maximum_motion_samples = 64, motion_record_size = 44;
inline constexpr uint64_t maximum_motion_history_ns = 1'500'000'000;
inline constexpr size_t maximum_payload_v1 = metadata_size + maximum_pixels * 3;
inline constexpr size_t maximum_payload = maximum_payload_v1 + 4 + maximum_motion_samples * motion_record_size;
inline constexpr uint32_t kCalibrationVerified = 1U;
inline constexpr uint32_t kTrackingNormal = 2U;
inline constexpr uint32_t kLensMatchesCalibration = 4U;
// ATCR little endian. v1: metadata148 + RGB. v2: metadata148 + u32 count +
// count*(u64 timestamp, 4*f64 xyzw, u32 flags bit0 tracking) + RGB.
std::optional<uint32_t> payload_version(std::span<const std::byte> header);
std::optional<uint32_t> payload_size(std::span<const std::byte> header);
std::optional<sensors::CameraRgbFrame> decode(std::span<const std::byte> payload, uint32_t version = 1);
// The default preserves v1 when no telemetry exists; never silently drops poses.
std::vector<std::byte> encode(const sensors::CameraRgbFrame& frame);
std::vector<std::byte> encode(const sensors::CameraRgbFrame& frame, uint32_t version);
}
