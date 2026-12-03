#include "StorageTestSupport.hpp"
#include "CameraReceiver.hpp"
#include <atlas/ui/CameraWireProtocol.hpp>
#include <atlas/ui/WireProtocol.hpp>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>
#include <thread>
#include <bit>
#include <limits>
using namespace atlas;
namespace {
void wait_for(auto predicate) {
  for (unsigned i=0;i<2000;++i) { if (predicate()) return; std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
  REQUIRE(predicate());
}
template<class T> void put(std::vector<std::byte>& bytes, size_t offset, T value) {
  for (size_t i=0;i<sizeof(T);++i) bytes.at(offset+i)=std::byte((value>>(i*8))&255);
}
void motion_protocol() {
  sensors::CameraRgbFrame frame;
  frame.width=2; frame.height=1; frame.timestamp_ns=2'000'000'000;
  frame.rgb={0,0,0,200,40,20}; frame.lens_matches_calibration=true;
  frame.motion_samples={{1'000'000'000,{0,0,0,1},false},
                        {1'500'000'000,{0,0,1,0},true}};
  const auto bytes=ui::camera_wire::encode(frame);
  REQUIRE(ui::camera_wire::payload_version(std::span(bytes).first(12))==2);
  REQUIRE(bytes.size()==12+148+4+2*44+6);
  const auto decoded=ui::camera_wire::decode(std::span(bytes).subspan(12),2);
  REQUIRE(decoded && decoded->rgb==frame.rgb && decoded->motion_samples.size()==2);
  REQUIRE(decoded->motion_samples[0].timestamp_ns==frame.motion_samples[0].timestamp_ns);
  REQUIRE(decoded->motion_samples[1].rotation_xyzw==frame.motion_samples[1].rotation_xyzw);
  REQUIRE(!decoded->motion_samples[0].tracking_normal && decoded->motion_samples[1].tracking_normal);
  REQUIRE(decoded->lens_matches_calibration && !decoded->calibration_verified && !decoded->tracking_normal);
  REQUIRE(!ui::camera_wire::decode(std::span(bytes).subspan(12),1));
  REQUIRE(!ui::camera_wire::decode(std::span(bytes).subspan(12),3));
  REQUIRE(!ui::camera_wire::decode(std::span(bytes).subspan(12,bytes.size()-13),2));
  auto bad=bytes; put(bad,4,uint32_t(3));
  REQUIRE(!ui::camera_wire::payload_size(std::span(bad).first(12)));
  bad=bytes; put(bad,12+148,uint32_t(65));
  REQUIRE(!ui::camera_wire::decode(std::span(bad).subspan(12),2));
  bad=bytes; put(bad,12+152+40,uint32_t(2));
  REQUIRE(!ui::camera_wire::decode(std::span(bad).subspan(12),2));
  for (const auto stamp : {uint64_t(0),uint64_t(400'000'000),uint64_t(1'500'000'000),uint64_t(2'000'000'001)}) {
    bad=bytes; put(bad,12+152,stamp);
    REQUIRE(!ui::camera_wire::decode(std::span(bad).subspan(12),2));
  }
  for (const auto value : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),0.,2.}) {
    bad=bytes; put(bad,12+152+8+24,std::bit_cast<uint64_t>(value));
    REQUIRE(!ui::camera_wire::decode(std::span(bad).subspan(12),2));
  }
  auto backwards=frame; backwards.motion_samples[1].timestamp_ns=999'999'999;
  bool rejected=false;
  try { (void)ui::camera_wire::encode(backwards); }
  catch (const std::invalid_argument&) { rejected=true; }
  REQUIRE(rejected);
  rejected=false;
  try { (void)ui::camera_wire::encode(frame,1); }
  catch (const std::invalid_argument&) { rejected=true; }
  REQUIRE(rejected); // v1 never silently discards telemetry
  frame.motion_samples.clear();
  const auto empty=ui::camera_wire::encode(frame,2);
  const auto empty_decoded=ui::camera_wire::decode(std::span(empty).subspan(12),2);
  REQUIRE(empty_decoded && empty_decoded->motion_samples.empty() && empty_decoded->rgb==frame.rgb);
  frame.width=640; frame.height=480; frame.rgb.resize(640*480*3);
  for(size_t i=0;i<64;++i) frame.motion_samples.push_back({1'370'000'000+i*10'000'000,{0,0,0,1},true});
  const auto maximum=ui::camera_wire::encode(frame);
  REQUIRE(ui::camera_wire::payload_size(std::span(maximum).first(12))==ui::camera_wire::maximum_payload);
  const auto max_decoded=ui::camera_wire::decode(std::span(maximum).subspan(12),2);
  REQUIRE(max_decoded && max_decoded->motion_samples.size()==64 && max_decoded->rgb.size()==640*480*3);
  bad=maximum; put(bad,4,uint32_t(1));
  REQUIRE(!ui::camera_wire::payload_size(std::span(bad).first(12)));
  bad=maximum; put(bad,8,uint32_t(ui::camera_wire::maximum_payload+1));
  REQUIRE(!ui::camera_wire::payload_size(std::span(bad).first(12)));
}
void protocol_and_transport() {
  sensors::CameraRgbFrame frame;
  frame.width=2; frame.height=1; frame.timestamp_ns=123456789;
  frame.intrinsics={2,3,1,.5}; frame.camera_from_lidar_rotation={1,0,0,0,1,0,0,0,1};
  frame.rgb={20,40,200,200,40,20}; frame.calibration_verified=true; frame.tracking_normal=true;
  const auto bytes=ui::camera_wire::encode(frame);
  REQUIRE(bytes.size()==166 && bytes[0]==std::byte{'A'} && bytes[3]==std::byte{'R'});
  REQUIRE(ui::camera_wire::payload_size(std::span(bytes).first(12))==154);
  auto decoded=ui::camera_wire::decode(std::span(bytes).subspan(12));
  REQUIRE(decoded && decoded->rgb==frame.rgb && decoded->timestamp_ns==frame.timestamp_ns);
  REQUIRE(decoded->intrinsics==frame.intrinsics && decoded->camera_from_lidar_rotation==frame.camera_from_lidar_rotation);
  REQUIRE(decoded->calibration_verified && decoded->tracking_normal && !decoded->lens_matches_calibration);
  // Lens agreement permits a provisional display; it must not promote either
  // the verified calibration bit or tracking state, including legacy frames.
  auto preview_frame=frame;
  preview_frame.calibration_verified=false;
  preview_frame.lens_matches_calibration=true;
  const auto preview_bytes=ui::camera_wire::encode(preview_frame);
  const auto preview=ui::camera_wire::decode(std::span(preview_bytes).subspan(12));
  REQUIRE(preview && preview->lens_matches_calibration && !preview->calibration_verified && preview->tracking_normal);
  preview_frame.tracking_normal=false;
  const auto lens_bytes=ui::camera_wire::encode(preview_frame);
  const auto lens=ui::camera_wire::decode(std::span(lens_bytes).subspan(12));
  REQUIRE(lens && lens->lens_matches_calibration && !lens->calibration_verified && !lens->tracking_normal);
  auto bad=bytes; bad[8]=bad[9]=bad[10]=bad[11]=std::byte{255};
  REQUIRE(!ui::camera_wire::payload_size(std::span(bad).first(12)));
  REQUIRE(!ui::camera_wire::decode(std::span(bytes).subspan(12,153)));
  bad=bytes; bad[20]=std::byte{8}; REQUIRE(!ui::camera_wire::decode(std::span(bad).subspan(12)));
  ui::CameraReceiver receiver([&](sensors::CameraRgbFrame got) {
    return got.rgb==frame.rgb && got.timestamp_ns==frame.timestamp_ns &&
        (got.motion_samples.empty() || (got.motion_samples.size()==1 &&
          got.motion_samples[0].rotation_xyzw==std::array<double,4>{0,0,0,1}));
  });
  int pair[2]; REQUIRE(::socketpair(AF_UNIX,SOCK_STREAM,0,pair)==0);
  receiver.replace(pair[0]);
  // Arbitrary TCP fragmentation, followed by a second full message.
  for (auto b:bytes) REQUIRE(::send(pair[1],&b,1,0)==1);
  REQUIRE(::send(pair[1],bytes.data(),bytes.size(),0)==static_cast<ssize_t>(bytes.size()));
  wait_for([&]{ return receiver.received()==2; });
  auto motion=frame; motion.motion_samples={{frame.timestamp_ns,{0,0,0,1},true}};
  const auto motion_bytes=ui::camera_wire::encode(motion);
  for (auto b:motion_bytes) REQUIRE(::send(pair[1],&b,1,0)==1);
  wait_for([&]{ return receiver.received()==3; }); // v1 and v2 share the same socket
  REQUIRE(::send(pair[1],bad.data(),bad.size(),0)==static_cast<ssize_t>(bad.size()));
  wait_for([&]{ return receiver.rejected()==1; });
  ::close(pair[1]);
  REQUIRE(::socketpair(AF_UNIX,SOCK_STREAM,0,pair)==0);
  receiver.replace(pair[0]);
  REQUIRE(::send(pair[1],bytes.data(),bytes.size(),0)==static_cast<ssize_t>(bytes.size()));
  wait_for([&]{ return receiver.received()==4; });
  receiver.stop(); ::close(pair[1]); // stopping an idle receiver must unblock recv
  std::vector<sensors::LidarPoint> points{{.reflectivity=90,.rgb={20,40,200},.has_color=true},{.reflectivity=50}};
  const auto cloud=ui::wire::encode_point_cloud(points,1,1,ui::wire::kPointCloudWorldFrame|ui::wire::kPointCloudRgb);
  REQUIRE(cloud[44]==std::byte{20} && cloud[45]==std::byte{40} && cloud[46]==std::byte{200} && cloud[47]==std::byte{1});
  REQUIRE(cloud[60]==std::byte{50} && cloud[63]==std::byte{0});
}
}
int main() {
  try { motion_protocol(); protocol_and_transport(); }
  catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
  std::cout<<"Camera wire v1/v2, bounded motion telemetry, fragmented transport, reconnect and RGB passed\n";
}
