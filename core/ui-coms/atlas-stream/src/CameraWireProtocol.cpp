#include <atlas/ui/CameraWireProtocol.hpp>
#include <bit>
#include <cmath>
#include <stdexcept>

namespace atlas::ui::camera_wire {
namespace {
template<class T> T read(std::span<const std::byte> bytes, size_t offset) {
  T result = 0;
  for (size_t i = 0; i < sizeof(T); ++i) result |= T(std::to_integer<uint8_t>(bytes[offset+i])) << (8*i);
  return result;
}
template<class T> void append(std::vector<std::byte>& out, T value) {
  for (size_t i = 0; i < sizeof(T); ++i) out.push_back(std::byte((value >> (8*i)) & 255));
}
constexpr uint32_t magic = 0x52435441;
bool valid_motion(std::span<const sensors::CameraMotionSample> samples, uint64_t image_timestamp) {
  if (samples.size() > maximum_motion_samples) return false;
  uint64_t previous = 0;
  for (const auto& sample : samples) {
    if (sample.timestamp_ns <= previous || sample.timestamp_ns > image_timestamp ||
        image_timestamp - sample.timestamp_ns > maximum_motion_history_ns) return false;
    double norm2 = 0;
    for (const double value : sample.rotation_xyzw) {
      if (!std::isfinite(value)) return false;
      norm2 += value * value;
    }
    if (!std::isfinite(norm2) || std::abs(norm2 - 1.0) > 1e-4) return false;
    previous = sample.timestamp_ns;
  }
  return true;
}
}
std::optional<uint32_t> payload_version(std::span<const std::byte> header) {
  if (header.size() != header_size || read<uint32_t>(header, 0) != magic) return {};
  const auto version = read<uint32_t>(header, 4);
  if (version != 1 && version != 2) return {};
  return version;
}
std::optional<uint32_t> payload_size(std::span<const std::byte> header) {
  const auto version = payload_version(header);
  if (!version) return {};
  const auto size = read<uint32_t>(header, 8);
  if (size < metadata_size + (*version == 2 ? 4 : 0) ||
      size > (*version == 2 ? maximum_payload : maximum_payload_v1)) return {};
  return size;
}
std::optional<sensors::CameraRgbFrame> decode(std::span<const std::byte> payload, uint32_t version) {
  if ((version != 1 && version != 2) || payload.size() < metadata_size + (version == 2 ? 4 : 0) ||
      payload.size() > (version == 2 ? maximum_payload : maximum_payload_v1)) return {};
  sensors::CameraRgbFrame frame;
  frame.width = read<uint32_t>(payload, 0); frame.height = read<uint32_t>(payload, 4);
  const uint64_t pixels = uint64_t(frame.width) * frame.height;
  const auto flags = read<uint32_t>(payload, 8);
  if (!pixels || pixels > maximum_pixels ||
      (flags & ~(kCalibrationVerified | kTrackingNormal | kLensMatchesCalibration))) return {};
  frame.calibration_verified = flags & kCalibrationVerified;
  frame.tracking_normal = flags & kTrackingNormal;
  frame.lens_matches_calibration = flags & kLensMatchesCalibration;
  frame.timestamp_ns = read<uint64_t>(payload, 12);
  size_t offset = 20;
  const auto values = [&](auto& array) {
    for (auto& v : array) { v = std::bit_cast<double>(read<uint64_t>(payload, offset)); offset += 8; }
  };
  values(frame.intrinsics); values(frame.camera_from_lidar_rotation); values(frame.camera_from_lidar_translation);
  if (version == 2) {
    const auto count = read<uint32_t>(payload, offset); offset += 4;
    if (count > maximum_motion_samples || payload.size() != offset + count * motion_record_size + pixels * 3)
      return {};
    frame.motion_samples.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
      sensors::CameraMotionSample sample;
      sample.timestamp_ns = read<uint64_t>(payload, offset); offset += 8;
      values(sample.rotation_xyzw);
      const auto motion_flags = read<uint32_t>(payload, offset); offset += 4;
      if (motion_flags & ~1U) return {};
      sample.tracking_normal = motion_flags & 1U;
      frame.motion_samples.push_back(sample);
    }
    if (!valid_motion(frame.motion_samples, frame.timestamp_ns)) return {};
  } else if (payload.size() != metadata_size + pixels * 3) return {};
  frame.rgb.resize(pixels * 3);
  for (size_t i = 0; i < frame.rgb.size(); ++i) frame.rgb[i] = std::to_integer<uint8_t>(payload[offset+i]);
  return frame;
}
std::vector<std::byte> encode(const sensors::CameraRgbFrame& frame) {
  return encode(frame, frame.motion_samples.empty() ? 1U : 2U);
}
std::vector<std::byte> encode(const sensors::CameraRgbFrame& frame, uint32_t version) {
  const uint64_t pixels = uint64_t(frame.width) * frame.height;
  if (!pixels || pixels > maximum_pixels || frame.rgb.size() != pixels * 3)
    throw std::invalid_argument("Invalid camera RGB dimensions");
  if ((version != 1 && version != 2) || (version == 1 && !frame.motion_samples.empty()) ||
      !valid_motion(frame.motion_samples, frame.timestamp_ns))
    throw std::invalid_argument("Invalid camera motion telemetry or ATCR version");
  const auto payload = metadata_size + frame.rgb.size() +
      (version == 2 ? 4 + frame.motion_samples.size() * motion_record_size : 0);
  std::vector<std::byte> out;
  out.reserve(header_size + payload);
  append(out, magic); append(out, version); append(out, uint32_t(payload));
  append(out, frame.width); append(out, frame.height);
  append(out, (frame.calibration_verified ? kCalibrationVerified : 0U) |
              (frame.tracking_normal ? kTrackingNormal : 0U) |
              (frame.lens_matches_calibration ? kLensMatchesCalibration : 0U));
  append(out, frame.timestamp_ns);
  for (double v : frame.intrinsics) append(out, std::bit_cast<uint64_t>(v));
  for (double v : frame.camera_from_lidar_rotation) append(out, std::bit_cast<uint64_t>(v));
  for (double v : frame.camera_from_lidar_translation) append(out, std::bit_cast<uint64_t>(v));
  if (version == 2) {
    append(out, uint32_t(frame.motion_samples.size()));
    for (const auto& sample : frame.motion_samples) {
      append(out, sample.timestamp_ns);
      for (double value : sample.rotation_xyzw) append(out, std::bit_cast<uint64_t>(value));
      append(out, sample.tracking_normal ? 1U : 0U);
    }
  }
  for (auto v : frame.rgb) out.push_back(std::byte(v));
  return out;
}
}
