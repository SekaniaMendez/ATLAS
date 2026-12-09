#pragma once

#include <atlas/sensors/LidarFrame.hpp>
#include <atlas/sensors/SensorWarning.hpp>
#include <atlas/slam/StructuralReference.hpp>
#include <atlas/ui/wire_protocol_config.hpp>
#include <atlas/ui/ui_stream_server_config.hpp>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace atlas::ui::wire {

inline constexpr uint32_t kMagic = 0x534C5441U;  // "ATLS" in little-endian bytes.
inline constexpr uint16_t kProtocolVersion = 1;
inline constexpr size_t kHeaderSize = 32;
inline constexpr size_t kPointSize = 16;
inline constexpr size_t kSensorWarningSize = 12;
inline constexpr uint16_t kSourceHelloVersion = 1;
inline constexpr size_t kSourceHelloSize = 4;
/// PointCloud flags only; other message types have their own flag semantics.
inline constexpr uint32_t kPointCloudRgb = 1U << 1U; // xyz + RGB + validity byte
inline constexpr uint32_t kPointCloudWorldFrame = 1U << 0U;
/// Presentation-only RGB; never calibration evidence or persisted map color.
/// Meaningful only for nonempty world-frame RGB snapshots.
inline constexpr uint32_t kPointCloudRgbProvisional = 1U << 2U;
/// SensorStatus is a reserved, ignored type in legacy viewers. A subtype keeps
/// SLAM telemetry compatible with those clients without using warning banners.
inline constexpr uint32_t kSensorStatusSlam = 1;
inline constexpr uint16_t kSlamStatusVersion = 1;
inline constexpr size_t kSlamStatusFixedSize = 24;

enum class SlamTrackingState : uint8_t { Uninitialized = 0, Initializing = 1, Tracking = 2, Lost = 3 };

struct SlamStatus {
  uint64_t timestamp_ns = 0;
  SlamTrackingState state = SlamTrackingState::Uninitialized;
  bool fatal_error = false;
  uint64_t scans_accepted = 0;
  uint64_t scans_rejected = 0;
  std::string message;
};

/// Accepted scanner position in the same world frame as the map. Lost tracking
/// keeps the last accepted pose and clears tracking; an absent pose is all zero.
/// Payload: u16 version, u16 flags(valid=1, tracking=2), u32 reserved,
/// u64 trajectory segment, f64 x/y/z. Old viewers ignore subtype 5.
inline constexpr uint32_t kSensorStatusSlamPose = 5;
inline constexpr uint16_t kSlamPoseStatusVersion = 1;
inline constexpr size_t kSlamPoseStatusSize = 40;
/// Fresh-scan structural reference guide. Old clients ignore subtype 6.
inline constexpr uint32_t kSensorStatusStructuralReference = 6;
inline constexpr size_t kStructuralReferenceFixedSize = 128;
/// Global-map revision barrier. Must precede coordinates in a corrected map.
inline constexpr uint32_t kSensorStatusLiveLoop = 7;
inline constexpr size_t kLiveLoopStatusFixedSize = 28;
/// Optional measured aim target for the immediately preceding reference status.
/// Clients that only understand subtype 6 still receive the pointing instruction in its message.
inline constexpr uint32_t kSensorStatusReferenceGuidance = 8;
inline constexpr size_t kReferenceGuidancePrefixSize = 16;
/// Display-only subset in the immediately following world RGB cloud. Legacy clients ignore
/// this status and continue reading the original 16-byte RGB point records.
inline constexpr uint32_t kSensorStatusReferenceWallMask = 9;
inline constexpr size_t kReferenceWallMaskPrefixSize = 24;
inline constexpr size_t kMaximumReferenceWallMaskPoints = (16 * 1024 * 1024) / kPointSize;
struct ReferenceWallSelection {
  uint32_t reference_id = 0;
  uint64_t reference_timestamp_ns = 0;
  std::vector<uint32_t> point_indices; // Ascending indices in this exact cloud.
};
struct LiveLoopStatus {
  uint64_t timestamp_ns = 0, revision = 0, loop_count = 0;
  uint32_t keyframe_count = 0;
  bool enabled = false;
  std::string message;
};
struct SlamPoseStatus {
  uint64_t timestamp_ns = 0;
  bool valid_pose = false;
  bool tracking = false;
  uint64_t segment_id = 0;
  double x_m = 0, y_m = 0, z_m = 0;
};

/// Distinct from geometry(2) and GNSS(3); legacy viewers ignore this subtype.
inline constexpr uint32_t kSensorStatusCameraSync = 4;
inline constexpr size_t kCameraSyncStatusFixedSize = 80;
struct CameraSyncStatus {
  uint64_t timestamp_ns = 0;
  uint8_t state = 0; // disabled, waiting_motion, synchronized, stale, reacquiring, error
  bool continuous = false, ready = false, provisional = false, archive_error = false;
  int64_t offset_ns = 0;
  uint64_t uncertainty_ns = UINT64_MAX, age_ns = UINT64_MAX;
  double drift_ppm = 0, validation_correlation = 0;
  uint64_t display_colored = 0, map_voxels = 0, archive_colored = 0, display_drops = 0;
  std::string message;
};

enum class MessageType : uint16_t {
  Hello = 1,
  SensorStatus = 2,
  SensorWarning = 3,
  PointCloud = 10,
  SlamPose = 11,
  Control = 20,
  ArkitPose = 30,
};

struct MessageHeader {
  uint16_t version = kProtocolVersion;
  MessageType type = MessageType::Hello;
  uint32_t payload_size = 0;
  uint32_t sequence = 0;
  uint64_t timestamp_ns = 0;
  uint32_t element_count = 0;
  uint32_t flags = 0;
};

[[nodiscard]] std::vector<std::byte> encode_point_cloud(
    std::span<const atlas::sensors::LidarPoint> points, uint32_t sequence, uint64_t timestamp_ns,
    uint32_t flags = 0);

[[nodiscard]] std::vector<std::byte> encode_sensor_warning(
    const atlas::sensors::SensorWarning& warning, uint32_t sequence);

[[nodiscard]] std::vector<std::byte> encode_slam_status(const SlamStatus& status, uint32_t sequence);

[[nodiscard]] std::vector<std::byte> encode_slam_pose(const SlamPoseStatus& pose, uint32_t sequence);
[[nodiscard]] std::vector<std::byte> encode_structural_reference(
    const slam::StructuralReferenceStatus& status, uint32_t sequence);
[[nodiscard]] std::vector<std::byte> encode_reference_guidance(
    const slam::StructuralReferenceStatus& status, uint32_t reference_sequence, uint32_t sequence);
[[nodiscard]] std::vector<std::byte> encode_reference_wall_mask(
    const ReferenceWallSelection& selection, size_t point_count, uint32_t cloud_sequence,
    uint64_t cloud_timestamp_ns, uint32_t sequence);

[[nodiscard]] std::vector<std::byte> encode_camera_sync_status(const CameraSyncStatus& status, uint32_t sequence);
[[nodiscard]] std::vector<std::byte> encode_live_loop_status(const LiveLoopStatus& status, uint32_t sequence);

/// Versioned Hello: u16 version, u8 source kind, u8 reserved (zero).
[[nodiscard]] std::vector<std::byte> encode_source_hello(StreamSourceKind source, uint32_t sequence);

}  // namespace atlas::ui::wire
