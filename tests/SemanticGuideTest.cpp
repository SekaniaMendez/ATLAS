#include "SemanticGuide.hpp"
#include "StorageTestSupport.hpp"
#include <chrono>
#include <fstream>
#include <thread>

using namespace atlas;
namespace fs = std::filesystem;
int main() {
  TempDirectory dir;
  slam::SemanticGuide guide(dir.path);
  auto image = std::make_shared<sensors::CameraRgbFrame>();
  image->timestamp_ns = 505;
  image->width = image->height = 2;
  image->rgb.resize(12);
  slam::PoseEstimate pose;
  pose.timestamp.nanoseconds = 99;
  std::array<slam::MapPoint, 2> world{{
      {.x_m=1, .y_m=2, .z_m=3, .observation_timestamp_ns=99},
      {.x_m=4, .y_m=5, .z_m=6, .observation_timestamp_ns=99}}};
  std::array<slam::ProjectedCameraColor, 3> samples{{
      {.point_index=0, .camera_timestamp_ns=505, .pixel=0, .depth_m=2},
      {.point_index=1, .camera_timestamp_ns=505, .pixel=2, .depth_m=4},
      {.point_index=1, .camera_timestamp_ns=500, .pixel=1, .depth_m=1}}};
  guide.offer(pose, image, world, samples);
  const auto request = dir.path / "request.bin";
  for (int i=0; i<200 && !fs::exists(request); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  REQUIRE(fs::file_size(request) == 64 + 12 + 2*20);
  std::ifstream data(request, std::ios::binary);
  std::array<char,4> magic{};
  uint64_t ticket = 0;
  data.read(magic.data(),magic.size());
  data.read(reinterpret_cast<char*>(&ticket),sizeof(ticket));
  REQUIRE(std::string(magic.data(), magic.size()) == "ASG1" && ticket == 1);
  std::ofstream reply(dir.path/"response.tmp", std::ios::binary);
  reply.write(reinterpret_cast<const char*>(&ticket),sizeof(ticket));
  reply.put(1); reply.put(0);
  reply.close();
  fs::rename(dir.path/"response.tmp",dir.path/"response.bin");
  guide.finish();
  REQUIRE(guide.excluded(world[0]));
  REQUIRE(!guide.excluded(world[1]));
  auto later = world[0];
  later.observation_timestamp_ns++;
  REQUIRE(!guide.excluded(later));
}
