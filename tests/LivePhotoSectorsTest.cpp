#include "StorageTestSupport.hpp"
#include "LivePhotoSectors.hpp"
#include "CameraPreview.hpp"
#include <thread>
#include <iterator>

using namespace atlas;
namespace fs = std::filesystem;
static std::string read(const fs::path& path) {
  std::ifstream file(path); return {std::istreambuf_iterator<char>(file),{}};
}
int main() {
  TempDirectory temp;
  auto root=temp.path/"photos";
  slam::LivePhotoSectors writer(root, slam::LivePhotoSectors::Mode::Live, true);
  rejects([&]{slam::LivePhotoSectors duplicate(root);});
  slam::CameraPreviewConfig config;
  config.lidar_clock=timesync::ClockSource::Unsynchronized;
  config.enabled=true;config.expected_rotation={1,0,0,0,1,0,0,0,1};
  config.valid_for_ns=100'000'000'000;config.clock_uncertainty_ns=0;
  slam::CameraPreviewColorizer projector(config,[]{return std::chrono::steady_clock::now();});
  auto send=[&](uint64_t stamp,double dx,uint64_t segment,bool tracking) {
    sensors::CameraRgbFrame image;
    image.width=96;image.height=72;image.rgb.resize(96*72*3,120);
    image.intrinsics={60,60,48,36};image.tracking_normal=tracking;
    image.lens_matches_calibration=true;image.camera_from_lidar_rotation=config.expected_rotation;
    image.timestamp_ns=stamp;
    REQUIRE(projector.submit(image)==tracking);
    slam::PoseEstimate pose;
    pose.timestamp={stamp,config.lidar_clock};pose.segment_id=segment;pose.qw=1;
    pose.x_m=dx;pose.state=slam::TrackingState::Tracking;
    std::vector<sensors::LidarPoint> points;
    std::vector<slam::MapPoint> world;
    for(int y=4;y<68;y+=3) for(int x=4;x<92;x+=3) {
      float px=(x-48)/30.f,py=(36-y)/30.f;
      points.push_back({.x_m=px,.y_m=py,.z_m=-2});
      world.push_back({.x_m=px+dx,.y_m=py,.z_m=-2});
    }
    std::shared_ptr<const sensors::CameraRgbFrame> matched;
    auto colors=projector.project(points,pose.timestamp,stamp,&matched);
    REQUIRE(bool(matched)==tracking);
    writer.offer(pose,matched,world,colors);
  };
  auto wait_for=[&](const std::string& status) {
    for(int i=0;i<200 && read(root/"status.json")!=status;++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    REQUIRE(read(root/"status.json")==status);
  };
  send(1'000'000'000,0,0,false);
  REQUIRE(!fs::exists(root/"status.json"));
  send(2'000'000'000,0,0,true);
  wait_for("{\"sector\":1,\"views\":1}\n");
  send(3'000'000'000,.45,0,true);
  wait_for("{\"sector\":1,\"views\":2}\n");
  send(4'000'000'000,.45,1,true);
  writer.finish();wait_for("{\"sector\":2,\"views\":1}\n");
  const auto first=root/"sector-1";
  REQUIRE(read(first/"sector.obj").find("usemtl foto3000000000")!=std::string::npos);
  REQUIRE(read(first/"sector.obj").find("# atlas_view 3000000000 0 0.45 0 0")!=std::string::npos);
  REQUIRE(read(first/"sector.mtl").find("map_Kd 2000000000.tga")!=std::string::npos);
  REQUIRE(fs::file_size(first/"2000000000.tga")==18+96*72*3);
  const auto returns=first/"2000000000.pts";
  const auto bytes=fs::file_size(returns);
  REQUIRE(bytes>=20 && bytes%20==0);
  std::array<float,5> hit{};
  std::ifstream in(returns,std::ios::binary);
  in.read(reinterpret_cast<char*>(hit.data()),sizeof(hit));
  REQUIRE(in.good());
  REQUIRE(hit[0]>=0 && hit[0]<96 && hit[1]>=0 && hit[1]<72);
  REQUIRE(std::abs(hit[2]-(hit[0]-48)/30.f)<.05f);
  REQUIRE(std::abs(hit[3]-(36-hit[1])/30.f)<.05f && hit[4]==-2);
}
