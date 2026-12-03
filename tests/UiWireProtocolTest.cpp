#include <atlas/sensors/LidarFrame.hpp>
#include <atlas/ui/WireProtocol.hpp>
#include <algorithm>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <fstream>
#include <span>
#include <string>
#include <vector>

namespace {

template <typename Integer>
Integer read_little_endian(const std::vector<std::byte>& bytes, const size_t offset) {
  Integer value = 0;
  for (size_t index = 0; index < sizeof(Integer); ++index) {
    value |= static_cast<Integer>(std::to_integer<uint8_t>(bytes[offset + index]))
             << static_cast<Integer>(index * 8U);
  }
  return value;
}

void check_slam_pose_status() {
  using namespace atlas::ui::wire;
  SlamPoseStatus pose{.timestamp_ns = 1234567890123ULL, .valid_pose = true,
                     .tracking = true, .segment_id = 0xfedcba9876543210ULL,
                     .x_m = 1.25, .y_m = -2.5, .z_m = 123456.125};
  const auto encoded = encode_slam_pose(pose, 81);
  assert(encoded.size() == kHeaderSize + 40);
  assert(read_little_endian<uint32_t>(encoded, 0) == kMagic);
  assert(read_little_endian<uint16_t>(encoded, 4) == kProtocolVersion);
  assert(read_little_endian<uint16_t>(encoded, 6) == static_cast<uint16_t>(MessageType::SensorStatus));
  assert(read_little_endian<uint32_t>(encoded, 8) == 40);
  assert(read_little_endian<uint32_t>(encoded, 12) == 81);
  assert(read_little_endian<uint64_t>(encoded, 16) == pose.timestamp_ns);
  assert(read_little_endian<uint32_t>(encoded, 24) == 1);
  assert(read_little_endian<uint32_t>(encoded, 28) == 5);
  assert(read_little_endian<uint16_t>(encoded, 32) == 1);
  assert(read_little_endian<uint16_t>(encoded, 34) == 3);
  assert(read_little_endian<uint32_t>(encoded, 36) == 0);
  assert(read_little_endian<uint64_t>(encoded, 40) == pose.segment_id);
  assert(read_little_endian<uint64_t>(encoded, 48) == std::bit_cast<uint64_t>(pose.x_m));
  assert(read_little_endian<uint64_t>(encoded, 56) == std::bit_cast<uint64_t>(pose.y_m));
  assert(read_little_endian<uint64_t>(encoded, 64) == std::bit_cast<uint64_t>(pose.z_m));

  // Losing tracking freezes the last accepted position; it does not invalidate
  // or advance that pose, and the segment is preserved for the trail gap.
  pose.tracking = false;
  const auto lost = encode_slam_pose(pose, 82);
  assert(read_little_endian<uint16_t>(lost, 34) == 1);
  assert(read_little_endian<uint64_t>(lost, 16) == pose.timestamp_ns);
  assert(std::equal(encoded.begin() + 40, encoded.end(), lost.begin() + 40));

  const auto invalid = [&](const SlamPoseStatus& value) {
    const auto bytes = encode_slam_pose(value, 83);
    assert(bytes.size() == kHeaderSize + kSlamPoseStatusSize);
    assert(read_little_endian<uint32_t>(bytes, 28) == kSensorStatusSlamPose);
    assert(read_little_endian<uint64_t>(bytes, 16) == 0);
    assert(read_little_endian<uint16_t>(bytes, 32) == kSlamPoseStatusVersion);
    for (size_t offset = 34; offset < bytes.size(); ++offset)
      assert(bytes[offset] == std::byte{0});
  };
  invalid({});
  auto absent = pose;
  absent.valid_pose = false; absent.tracking = true;
  invalid(absent);
  for (const double nonfinite : {std::numeric_limits<double>::quiet_NaN(),
                                std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity()}) {
    for (unsigned axis = 0; axis < 3; ++axis) {
      auto bad = pose;
      bad.tracking = true;
      if (axis == 0) bad.x_m = nonfinite;
      if (axis == 1) bad.y_m = nonfinite;
      if (axis == 2) bad.z_m = nonfinite;
      invalid(bad);
    }
  }
}

}  // namespace

int main(int argc,char** argv) {
  check_slam_pose_status();
  {
    using namespace atlas::ui::wire;
    const ReferenceWallSelection wall{.reference_id = 4,
        .reference_timestamp_ns = 0x123456789ULL, .point_indices = {0,7,8}};
    const auto mask = encode_reference_wall_mask(wall, 9, 0, 0x223456789ULL, UINT32_MAX);
    assert(mask.size() == kHeaderSize + kReferenceWallMaskPrefixSize + 2);
    assert(read_little_endian<uint32_t>(mask, 28) == kSensorStatusReferenceWallMask);
    assert(read_little_endian<uint64_t>(mask, 16) == 0x223456789ULL);
    assert(read_little_endian<uint32_t>(mask, 36) == 0); // Point sequence wraps normally.
    assert(read_little_endian<uint64_t>(mask, 48) == wall.reference_timestamp_ns);
    assert(mask[56] == std::byte{0x81} && mask[57] == std::byte{1});
    assert(encode_reference_wall_mask(wall, 8, 0, 1, 1).empty());
    assert(encode_reference_wall_mask(wall, kMaximumReferenceWallMaskPoints + 1, 0, 1, 1).empty());
    assert(encode_reference_wall_mask({}, 9, 0, 1, 1).empty());
  }
  {
    atlas::slam::StructuralReferenceStatus reference;
    reference.timestamp_ns=9876543210ULL;reference.stage=atlas::slam::ReferenceStage::Holding;
    reference.reference_count=2;reference.observability_rank=3;reference.held_seconds=4.5F;
    reference.wall_probability=.75F;reference.origin={-2,1,3};reference.message="Pared: mantén quieto";
    const auto bytes=atlas::ui::wire::encode_structural_reference(reference,7);
    assert(bytes.size()==32+128+reference.message.size());
    assert(read_little_endian<uint32_t>(bytes,28)==6);
    assert(read_little_endian<uint16_t>(bytes,34)==2);
    assert(read_little_endian<uint32_t>(bytes,44)==3);
    assert(std::bit_cast<float>(read_little_endian<uint32_t>(bytes,48))==4.5F);
    assert(read_little_endian<uint32_t>(bytes,60)==reference.message.size());
    assert(std::bit_cast<double>(read_little_endian<uint64_t>(bytes,64))==-2.);
    assert(std::bit_cast<double>(read_little_endian<uint64_t>(bytes,88))==1.);
    assert(std::bit_cast<double>(read_little_endian<uint64_t>(bytes,152))==1.);
    reference.reference_id=3;
    reference.guidance=atlas::slam::ReferenceGuidance::SecondWall;
    reference.secondary_views=2;
    reference.guidance_target=std::array<double,3>{1.25,-2.5,.75};
    const auto guide=atlas::ui::wire::encode_reference_guidance(reference,7,8);
    assert(guide.size()==32+40 && read_little_endian<uint32_t>(guide,28)==8);
    assert(read_little_endian<uint16_t>(guide,32)==1 && guide[34]==std::byte{1} && guide[35]==std::byte{1});
    assert(read_little_endian<uint32_t>(guide,36)==3 && read_little_endian<uint32_t>(guide,40)==7);
    assert(read_little_endian<uint32_t>(guide,44)==2 && std::bit_cast<double>(read_little_endian<uint64_t>(guide,56))==-2.5);
    reference.guidance_target.reset();
    assert(atlas::ui::wire::encode_reference_guidance(reference,7,8).size()==32+16);
    reference.guidance=atlas::slam::ReferenceGuidance::None;
    assert(atlas::ui::wire::encode_reference_guidance(reference,7,8).empty());
    reference.message=std::string(511,'a')+"é";
    const auto bounded=atlas::ui::wire::encode_structural_reference(reference,8);
    assert(bounded.size()==32+128+511);
    reference.origin[0]=std::numeric_limits<double>::quiet_NaN();
    const auto invalid=atlas::ui::wire::encode_structural_reference(reference,9);
    assert(read_little_endian<uint16_t>(invalid,34)==5);
    assert(read_little_endian<uint64_t>(invalid,64)==0);
    assert(std::bit_cast<double>(read_little_endian<uint64_t>(invalid,88))==1.);
    if(argc==2) {
      reference.origin={-2,1,3};reference.stage=atlas::slam::ReferenceStage::Confirmed;
      reference.reference_id=2;reference.reference_count=3;reference.held_seconds=8;
      reference.message="Referencia guardada";
      const auto fixture=atlas::ui::wire::encode_structural_reference(reference,7);
      std::ofstream output(argv[1],std::ios::binary);
      output.write(reinterpret_cast<const char*>(fixture.data()),static_cast<std::streamsize>(fixture.size()));
      assert(output.good());
    }
  }
  const std::vector<atlas::sensors::LidarPoint> points{
      {.x_m = 1.25F, .y_m = -2.5F, .z_m = 3.75F, .reflectivity = 42, .tag = 8},
      {.x_m = 4.0F, .y_m = 5.0F, .z_m = 6.0F, .reflectivity = 255, .tag = 0},
  };
  const auto message = atlas::ui::wire::encode_point_cloud(points, 7, 123456789ULL);

  assert(message.size() ==
         atlas::ui::wire::kHeaderSize + points.size() * atlas::ui::wire::kPointSize);
  assert(read_little_endian<uint32_t>(message, 0) == atlas::ui::wire::kMagic);
  assert(read_little_endian<uint16_t>(message, 4) == atlas::ui::wire::kProtocolVersion);
  assert(read_little_endian<uint16_t>(message, 6) ==
         static_cast<uint16_t>(atlas::ui::wire::MessageType::PointCloud));
  assert(read_little_endian<uint32_t>(message, 8) == points.size() * atlas::ui::wire::kPointSize);
  assert(read_little_endian<uint32_t>(message, 12) == 7);
  assert(read_little_endian<uint64_t>(message, 16) == 123456789ULL);
  assert(read_little_endian<uint32_t>(message, 24) == points.size());
  assert(read_little_endian<uint32_t>(message, 28) == 0);
  assert(read_little_endian<uint32_t>(message, 32) == std::bit_cast<uint32_t>(1.25F));
  assert(std::to_integer<uint8_t>(message[44]) == 42);
  assert(std::to_integer<uint8_t>(message[45]) == 8);

  const auto map_message = atlas::ui::wire::encode_point_cloud(
      points, 8, 123456789ULL, atlas::ui::wire::kPointCloudWorldFrame);
  assert(read_little_endian<uint32_t>(map_message, 28) == atlas::ui::wire::kPointCloudWorldFrame);
  assert(map_message.size() == message.size());
  const auto empty_map = atlas::ui::wire::encode_point_cloud(
      {}, 9, 0, atlas::ui::wire::kPointCloudWorldFrame);
  assert(empty_map.size() == atlas::ui::wire::kHeaderSize);
  assert(read_little_endian<uint32_t>(empty_map, 24) == 0);
  assert(read_little_endian<uint32_t>(empty_map, 28) == atlas::ui::wire::kPointCloudWorldFrame);
  const uint32_t preview_flags = atlas::ui::wire::kPointCloudWorldFrame |
      atlas::ui::wire::kPointCloudRgb | atlas::ui::wire::kPointCloudRgbProvisional;
  const auto preview_map = atlas::ui::wire::encode_point_cloud(points, 10, 123456789ULL, preview_flags);
  assert(read_little_endian<uint32_t>(preview_map, 28) == preview_flags);
  const auto ordinary_map = atlas::ui::wire::encode_point_cloud(
      points, 11, 123456789ULL, preview_flags & ~atlas::ui::wire::kPointCloudRgbProvisional);
  assert(read_little_endian<uint32_t>(ordinary_map, 28) == 3);
  const auto empty_preview = atlas::ui::wire::encode_point_cloud({}, 12, 0, preview_flags);
  assert(read_little_endian<uint32_t>(empty_preview, 28) == 3);
  for (uint32_t invalid_flags : {4U, 5U, 6U}) {
    const auto invalid_preview = atlas::ui::wire::encode_point_cloud(points, 13, 0, invalid_flags);
    assert((read_little_endian<uint32_t>(invalid_preview, 28) & atlas::ui::wire::kPointCloudRgbProvisional) == 0);
  }

  const atlas::sensors::SensorWarning warning{
      .sensor_id = 23,
      .timestamp = {.nanoseconds = 987654321ULL},
      .code = atlas::sensors::SensorWarningCode::ExcessiveSpeed,
      .severity = atlas::sensors::SensorWarningSeverity::Caution,
      .measured_value = 2.75F,
      .threshold = 2.5F,
  };
  const auto warning_message = atlas::ui::wire::encode_sensor_warning(warning, 8);
  assert(warning_message.size() ==
         atlas::ui::wire::kHeaderSize + atlas::ui::wire::kSensorWarningSize);
  assert(read_little_endian<uint16_t>(warning_message, 6) ==
         static_cast<uint16_t>(atlas::ui::wire::MessageType::SensorWarning));
  assert(read_little_endian<uint32_t>(warning_message, 8) == atlas::ui::wire::kSensorWarningSize);
  assert(read_little_endian<uint32_t>(warning_message, 28) == 23);
  assert(read_little_endian<uint16_t>(warning_message, 32) ==
         static_cast<uint16_t>(atlas::sensors::SensorWarningCode::ExcessiveSpeed));
  assert(read_little_endian<uint32_t>(warning_message, 36) == std::bit_cast<uint32_t>(2.75F));
  assert(read_little_endian<uint32_t>(warning_message, 40) == std::bit_cast<uint32_t>(2.5F));

  const atlas::ui::wire::SlamStatus lost_status{
      .timestamp_ns = 321987654ULL,
      .state = atlas::ui::wire::SlamTrackingState::Lost,
      .fatal_error = false,
      .scans_accepted = 42,
      .scans_rejected = 3,
      .message = "Tracking gap too large; reset SLAM",
  };
  const auto status_message = atlas::ui::wire::encode_slam_status(lost_status, 10);
  assert(read_little_endian<uint16_t>(status_message, 6) ==
         static_cast<uint16_t>(atlas::ui::wire::MessageType::SensorStatus));
  assert(read_little_endian<uint32_t>(status_message, 28) == atlas::ui::wire::kSensorStatusSlam);
  assert(read_little_endian<uint64_t>(status_message, 16) == lost_status.timestamp_ns);
  assert(read_little_endian<uint16_t>(status_message, 32) == atlas::ui::wire::kSlamStatusVersion);
  assert(std::to_integer<uint8_t>(status_message[34]) == 3);
  assert(std::to_integer<uint8_t>(status_message[35]) == 0);
  assert(read_little_endian<uint64_t>(status_message, 36) == 42);
  assert(read_little_endian<uint64_t>(status_message, 44) == 3);
  assert(read_little_endian<uint32_t>(status_message, 52) == lost_status.message.size());
  assert(status_message.size() == 56 + lost_status.message.size());
  for (size_t i = 0; i < lost_status.message.size(); ++i)
    assert(std::to_integer<uint8_t>(status_message[56 + i]) == static_cast<uint8_t>(lost_status.message[i]));
  for (uint8_t state = 0; state <= 3; ++state) {
    auto status = lost_status;
    status.state = static_cast<atlas::ui::wire::SlamTrackingState>(state);
    status.fatal_error = true;
    status.message.clear();
    const auto encoded = atlas::ui::wire::encode_slam_status(status, 11);
    assert(encoded.size() == 56);
    assert(std::to_integer<uint8_t>(encoded[34]) == state);
    assert(std::to_integer<uint8_t>(encoded[35]) == 1);
  }
  auto long_status = lost_status;
  long_status.message = std::string(atlas::ui::wire::kMaximumSlamStatusMessageBytes - 1, 'x') + "á";
  const auto bounded_status = atlas::ui::wire::encode_slam_status(long_status, 12);
  assert(read_little_endian<uint32_t>(bounded_status, 52) == atlas::ui::wire::kMaximumSlamStatusMessageBytes - 1);
  atlas::ui::wire::CameraSyncStatus sync;
  sync.state = 2; sync.continuous = sync.ready = sync.provisional = true;
  sync.offset_ns = -136071101179498LL; sync.uncertainty_ns = 16667708;
  sync.age_ns = 2'000'000'000ULL; sync.drift_ppm = 12.5; sync.validation_correlation = .99;
  sync.display_colored = 300001; sync.map_voxels = 500001; sync.archive_colored = 400001;
  sync.display_drops = 17; sync.message = "motion_fit_accepted";
  const auto camera = atlas::ui::wire::encode_camera_sync_status(sync, 99);
  assert(read_little_endian<uint32_t>(camera, 28) == 4);
  assert(read_little_endian<uint32_t>(camera, 8) == 80 + sync.message.size());
  assert(read_little_endian<uint16_t>(camera, 32) == 1);
  assert(std::to_integer<uint8_t>(camera[34]) == 2);
  assert(std::to_integer<uint8_t>(camera[35]) == 7);
  assert(read_little_endian<uint64_t>(camera, 36) == static_cast<uint64_t>(sync.offset_ns));
  assert(read_little_endian<uint64_t>(camera, 60) == std::bit_cast<uint64_t>(sync.drift_ppm));
  assert(read_little_endian<uint64_t>(camera, 76) == sync.display_colored);
  assert(read_little_endian<uint64_t>(camera, 84) == sync.map_voxels);
  assert(read_little_endian<uint64_t>(camera, 92) == sync.archive_colored);
  assert(read_little_endian<uint64_t>(camera, 100) == sync.display_drops);
  sync.message = std::string(511, 'x') + "á";
  const auto truncated = atlas::ui::wire::encode_camera_sync_status(sync, 100);
  assert(read_little_endian<uint32_t>(truncated, 108) == 511);
  assert(truncated.size() == 32 + 80 + 511);
  return 0;
}
