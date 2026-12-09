#include <algorithm>
#include <atlas/ui/WireProtocol.hpp>
#include <bit>
#include <cmath>
#include <limits>
#include <type_traits>

namespace atlas::ui::wire {
namespace {

template <typename Integer>
void append_integer(std::vector<std::byte>& output, Integer value) {
  static_assert(std::is_integral_v<Integer>);
  using Unsigned = std::make_unsigned_t<Integer>;
  const auto unsigned_value = static_cast<Unsigned>(value);
  for (size_t index = 0; index < sizeof(Integer); ++index) {
    output.push_back(static_cast<std::byte>((unsigned_value >> (index * 8U)) & 0xFFU));
  }
}

void append_float(std::vector<std::byte>& output, const float value) {
  append_integer(output, std::bit_cast<uint32_t>(value));
}

void append_header(std::vector<std::byte>& output, const MessageHeader& header) {
  append_integer(output, kMagic);
  append_integer(output, header.version);
  append_integer(output, static_cast<uint16_t>(header.type));
  append_integer(output, header.payload_size);
  append_integer(output, header.sequence);
  append_integer(output, header.timestamp_ns);
  append_integer(output, header.element_count);
  append_integer(output, header.flags);
}

}  // namespace

std::vector<std::byte> encode_live_loop_status(const LiveLoopStatus& status, uint32_t sequence) {
  auto length = std::min<size_t>(status.message.size(), 512);
  while (length < status.message.size() && length &&
         (static_cast<unsigned char>(status.message[length]) & 0xC0U) == 0x80U) --length;
  std::vector<std::byte> output;
  append_header(output, {.type=MessageType::SensorStatus,
      .payload_size=static_cast<uint32_t>(kLiveLoopStatusFixedSize+length),
      .sequence=sequence,.timestamp_ns=status.timestamp_ns,.element_count=1,.flags=kSensorStatusLiveLoop});
  append_integer(output,uint16_t{1});
  append_integer(output,uint16_t(status.enabled ? 1 : 0));
  append_integer(output,status.revision);
  append_integer(output,status.loop_count);
  append_integer(output,status.keyframe_count);
  append_integer(output,static_cast<uint32_t>(length));
  for(size_t i=0;i<length;++i)output.push_back(static_cast<std::byte>(status.message[i]));
  return output;
}

std::vector<std::byte> encode_structural_reference(
    const slam::StructuralReferenceStatus& status, uint32_t sequence) {
  size_t length = std::min<size_t>(status.message.size(), 512);
  while (length < status.message.size() && length &&
         (static_cast<unsigned char>(status.message[length]) & 0xC0U) == 0x80U) --length;
  const bool finite = std::all_of(status.origin.begin(), status.origin.end(),
      [](double x) { return std::isfinite(x); }) &&
      std::all_of(status.axes.begin(), status.axes.end(), [](double x) { return std::isfinite(x); }) &&
      std::isfinite(status.held_seconds) && std::isfinite(status.required_seconds) &&
      std::isfinite(status.wall_probability);
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kStructuralReferenceFixedSize + length);
  append_header(output, {.type = MessageType::SensorStatus,
      .payload_size = static_cast<uint32_t>(kStructuralReferenceFixedSize + length),
      .sequence = sequence, .timestamp_ns = status.timestamp_ns, .element_count = 1,
      .flags = kSensorStatusStructuralReference});
  append_integer(output, uint16_t{1});
  append_integer(output, static_cast<uint16_t>(finite ? status.stage : slam::ReferenceStage::Suspended));
  append_integer(output, finite ? status.reference_id : uint32_t{0});
  append_integer(output, status.reference_count);
  append_integer(output, finite ? std::min(status.observability_rank, 3U) : uint32_t{0});
  append_float(output, finite ? std::max(status.held_seconds, 0.F) : 0.F);
  append_float(output, finite ? std::max(status.required_seconds, 0.F) : 8.F);
  append_float(output, finite ? std::clamp(status.wall_probability, 0.F, 1.F) : 0.F);
  append_integer(output, static_cast<uint32_t>(length));
  for (double v : status.origin) append_integer(output, std::bit_cast<uint64_t>(finite ? v : 0.));
  for (size_t i=0;i<status.axes.size();++i)
    append_integer(output, std::bit_cast<uint64_t>(finite ? status.axes[i] : (i%4==0 ? 1. : 0.)));
  for (size_t i = 0; i < length; ++i) output.push_back(static_cast<std::byte>(status.message[i]));
  return output;
}

std::vector<std::byte> encode_reference_guidance(
    const slam::StructuralReferenceStatus& status, uint32_t reference_sequence, uint32_t sequence) {
  if (status.guidance == slam::ReferenceGuidance::None || !status.reference_id || !status.timestamp_ns ||
      status.stage == slam::ReferenceStage::Searching || status.stage == slam::ReferenceStage::Suspended ||
      ((status.stage == slam::ReferenceStage::Confirmed || status.stage == slam::ReferenceStage::Revisit) &&
       status.observability_rank == 3))
    return {};
  const bool target = status.guidance_target && std::all_of(status.guidance_target->begin(),
      status.guidance_target->end(), [](double value) { return std::isfinite(value); });
  std::vector<std::byte> output;
  append_header(output, {.type = MessageType::SensorStatus,
      .payload_size = static_cast<uint32_t>(kReferenceGuidancePrefixSize + (target ? 24 : 0)),
      .sequence = sequence, .timestamp_ns = status.timestamp_ns, .element_count = 1,
      .flags = kSensorStatusReferenceGuidance});
  append_integer(output, uint16_t{1});
  append_integer(output, static_cast<uint8_t>(status.guidance));
  append_integer(output, static_cast<uint8_t>(target));
  append_integer(output, status.reference_id);
  append_integer(output, reference_sequence);
  append_integer(output, std::min(status.secondary_views, 3U));
  if (target)
    for (const double value : *status.guidance_target) append_integer(output, std::bit_cast<uint64_t>(value));
  return output;
}

std::vector<std::byte> encode_reference_wall_mask(const ReferenceWallSelection& selection,
    size_t point_count, uint32_t cloud_sequence, uint64_t cloud_timestamp_ns, uint32_t sequence) {
  if (!selection.reference_id || !selection.reference_timestamp_ns || !cloud_timestamp_ns ||
      selection.point_indices.empty() || point_count > kMaximumReferenceWallMaskPoints ||
      selection.point_indices.size() > point_count) return {};
  const size_t payload_size = kReferenceWallMaskPrefixSize + (point_count + 7) / 8;
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + payload_size);
  append_header(output, {.type = MessageType::SensorStatus,
      .payload_size = static_cast<uint32_t>(payload_size), .sequence = sequence,
      .timestamp_ns = cloud_timestamp_ns, .element_count = static_cast<uint32_t>(point_count),
      .flags = kSensorStatusReferenceWallMask});
  append_integer(output, uint16_t{1});
  append_integer(output, uint16_t{0});
  append_integer(output, cloud_sequence);
  append_integer(output, selection.reference_id);
  append_integer(output, uint32_t{0});
  append_integer(output, selection.reference_timestamp_ns);
  output.resize(kHeaderSize + payload_size);
  for (const auto index : selection.point_indices) {
    if (index >= point_count) return {};
    output[kHeaderSize + kReferenceWallMaskPrefixSize + index / 8] |= std::byte(1U << (index % 8));
  }
  return output;
}

std::vector<std::byte> encode_slam_pose(const SlamPoseStatus& pose, uint32_t sequence) {
  const bool valid = pose.valid_pose && std::isfinite(pose.x_m) &&
                     std::isfinite(pose.y_m) && std::isfinite(pose.z_m);
  const auto flags = static_cast<uint16_t>(valid ? (pose.tracking ? 3 : 1) : 0);
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kSlamPoseStatusSize);
  append_header(output, {.type = MessageType::SensorStatus,
                         .payload_size = static_cast<uint32_t>(kSlamPoseStatusSize),
                         .sequence = sequence,
                         .timestamp_ns = valid ? pose.timestamp_ns : 0,
                         .element_count = 1,
                         .flags = kSensorStatusSlamPose});
  append_integer(output, kSlamPoseStatusVersion);
  append_integer(output, flags);
  append_integer(output, uint32_t{0});
  append_integer(output, valid ? pose.segment_id : uint64_t{0});
  for (const double coordinate : {pose.x_m, pose.y_m, pose.z_m})
    append_integer(output, std::bit_cast<uint64_t>(valid ? coordinate : 0.0));
  return output;
}

std::vector<std::byte> encode_camera_sync_status(const CameraSyncStatus& status, uint32_t sequence) {
  auto length = std::min<size_t>(status.message.size(), 512);
  while (length < status.message.size() && length > 0 &&
         (static_cast<unsigned char>(status.message[length]) & 0xC0U) == 0x80U) --length;
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kCameraSyncStatusFixedSize + length);
  append_header(output, {.type = MessageType::SensorStatus,
    .payload_size = static_cast<uint32_t>(kCameraSyncStatusFixedSize + length),
    .sequence = sequence, .timestamp_ns = status.timestamp_ns, .element_count = 1,
    .flags = kSensorStatusCameraSync});
  append_integer(output, uint16_t{1});
  append_integer(output, status.state);
  append_integer(output, static_cast<uint8_t>((status.continuous ? 1 : 0) | (status.ready ? 2 : 0) |
      (status.provisional ? 4 : 0) | (status.archive_error ? 8 : 0)));
  append_integer(output, status.offset_ns);
  append_integer(output, status.uncertainty_ns);
  append_integer(output, status.age_ns);
  append_integer(output, std::bit_cast<uint64_t>(status.drift_ppm));
  append_integer(output, std::bit_cast<uint64_t>(status.validation_correlation));
  append_integer(output, status.display_colored);
  append_integer(output, status.map_voxels);
  append_integer(output, status.archive_colored);
  append_integer(output, status.display_drops);
  append_integer(output, static_cast<uint32_t>(length));
  for (size_t i = 0; i < length; ++i) output.push_back(static_cast<std::byte>(status.message[i]));
  return output;
}

std::vector<std::byte> encode_source_hello(StreamSourceKind source, const uint32_t sequence) {
  if (source != StreamSourceKind::LiveLidar && source != StreamSourceKind::Recorded)
    source = StreamSourceKind::Unknown;
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kSourceHelloSize);
  append_header(output, {.type = MessageType::Hello,
                         .payload_size = static_cast<uint32_t>(kSourceHelloSize),
                         .sequence = sequence, .element_count = 1});
  append_integer(output, kSourceHelloVersion);
  append_integer(output, static_cast<uint8_t>(source));
  append_integer(output, uint8_t{0});
  return output;
}

std::vector<std::byte> encode_point_cloud(const std::span<const atlas::sensors::LidarPoint> points,
                                          const uint32_t sequence, const uint64_t timestamp_ns,
                                          uint32_t flags) {
  const auto capped_count = std::min<size_t>(
      points.size(), std::numeric_limits<uint32_t>::max() / kPointSize);
  const auto payload_size = capped_count * kPointSize;
  // Never label a raw/sensor-frame or empty message as a colored world preview.
  const auto world_rgb = kPointCloudWorldFrame | kPointCloudRgb;
  if (capped_count == 0 || (flags & world_rgb) != world_rgb) flags &= ~kPointCloudRgbProvisional;

  std::vector<std::byte> output;
  output.reserve(kHeaderSize + payload_size);
  append_header(output, {
                            .type = MessageType::PointCloud,
                            .payload_size = static_cast<uint32_t>(payload_size),
                            .sequence = sequence,
                            .timestamp_ns = timestamp_ns,
                            .element_count = static_cast<uint32_t>(capped_count),
                            .flags = flags,
                        });

  for (const auto& point : points.first(capped_count)) {
    append_float(output, point.x_m);
    append_float(output, point.y_m);
    append_float(output, point.z_m);
    if ((flags & kPointCloudRgb) && point.has_color) {
      for (auto value : point.rgb) output.push_back(std::byte(value));
      output.push_back(std::byte{1});
    } else {
      output.push_back(static_cast<std::byte>(point.reflectivity));
      output.push_back((flags & kPointCloudRgb) ? std::byte{0} : std::byte(point.tag));
      append_integer<uint16_t>(output, 0);
    }
  }
  return output;
}

std::vector<std::byte> encode_sensor_warning(const atlas::sensors::SensorWarning& warning,
                                             const uint32_t sequence) {
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kSensorWarningSize);
  append_header(output, {
                            .type = MessageType::SensorWarning,
                            .payload_size = static_cast<uint32_t>(kSensorWarningSize),
                            .sequence = sequence,
                            .timestamp_ns = warning.timestamp.nanoseconds,
                            .element_count = 1,
                            .flags = warning.sensor_id,
                        });
  append_integer(output, static_cast<uint16_t>(warning.code));
  output.push_back(static_cast<std::byte>(static_cast<uint8_t>(warning.severity)));
  output.push_back(std::byte{0});
  append_float(output, warning.measured_value);
  append_float(output, warning.threshold);
  return output;
}

std::vector<std::byte> encode_slam_status(const SlamStatus& status, const uint32_t sequence) {
  size_t message_size = std::min(status.message.size(), kMaximumSlamStatusMessageBytes);
  // Do not cut a UTF-8 codepoint when limiting diagnostic text.
  while (message_size < status.message.size() && message_size != 0 &&
         (static_cast<unsigned char>(status.message[message_size]) & 0xC0U) == 0x80U)
    --message_size;
  std::vector<std::byte> output;
  output.reserve(kHeaderSize + kSlamStatusFixedSize + message_size);
  append_header(output, {.type = MessageType::SensorStatus,
                         .payload_size = static_cast<uint32_t>(kSlamStatusFixedSize + message_size),
                         .sequence = sequence,
                         .timestamp_ns = status.timestamp_ns,
                         .element_count = 1,
                         .flags = kSensorStatusSlam});
  append_integer(output, kSlamStatusVersion);
  append_integer(output, static_cast<uint8_t>(status.state));
  append_integer(output, static_cast<uint8_t>(status.fatal_error ? 1 : 0));
  append_integer(output, status.scans_accepted);
  append_integer(output, status.scans_rejected);
  append_integer(output, static_cast<uint32_t>(message_size));
  for (const unsigned char value : status.message.substr(0, message_size))
    output.push_back(static_cast<std::byte>(value));
  return output;
}

}  // namespace atlas::ui::wire
