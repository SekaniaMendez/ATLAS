// Local pipe protocol for tools/fusion/replay_photo_sectors.py. Fields are little endian.
#include "LivePhotoSectors.hpp"
#include <bit>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
template<class T> T read_value() {
  static_assert(std::endian::native==std::endian::little);
  T v{};
  if (!std::cin.read(reinterpret_cast<char*>(&v),sizeof v)) throw std::runtime_error("Truncated replay stream");
  return v;
}
void run(const char* directory, std::string_view benchmark, bool save_returns) {
  using namespace atlas;
  if (!benchmark.empty() && benchmark != "synchronous" && benchmark != "live-queue")
    throw std::runtime_error("Unknown benchmark mode");
  const auto mode = benchmark == "live-queue" ? slam::LivePhotoSectors::Mode::Live
                                              : slam::LivePhotoSectors::Mode::Replay;
  slam::LivePhotoSectors writer(directory, mode, save_returns);
  std::ofstream timings;
  if (!benchmark.empty()) {
    timings.exceptions(std::ios::failbit | std::ios::badbit);
    timings.open(std::filesystem::path(directory) / "replay-offers.csv");
    timings << "photo_timestamp_ns,offer_ns\n";
  }
  while (true) {
    auto frame=std::make_shared<sensors::CameraRgbFrame>();
    frame->timestamp_ns=read_value<uint64_t>();
    if (!frame->timestamp_ns) break; // Required end marker after validated RAW footer.
    slam::PoseEstimate pose;
    pose.timestamp.nanoseconds=read_value<uint64_t>();pose.segment_id=read_value<uint64_t>();
    pose.x_m=read_value<double>();pose.y_m=read_value<double>();pose.z_m=read_value<double>();
    pose.qx=read_value<double>();pose.qy=read_value<double>();pose.qz=read_value<double>();pose.qw=read_value<double>();
    pose.state=slam::TrackingState::Tracking;
    frame->width=read_value<uint32_t>();frame->height=read_value<uint32_t>();
    const size_t pixels=uint64_t(frame->width)*frame->height;
    const auto count=read_value<uint32_t>();
    if (!pixels || frame->width>640 || frame->height>480 || count>1000000)
      throw std::runtime_error("Invalid replay dimensions");
    frame->rgb.resize(pixels*3);
    if (!std::cin.read(reinterpret_cast<char*>(frame->rgb.data()),frame->rgb.size()))
      throw std::runtime_error("Missing replay image");
    std::vector<slam::MapPoint> world(count);
    std::vector<slam::ProjectedCameraColor> projected(count);
    for (uint32_t i=0;i<count;++i) {
      auto& point=world[i];auto& hit=projected[i];
      point.x_m=read_value<float>();point.y_m=read_value<float>();point.z_m=read_value<float>();
      hit.point_index=i;hit.depth_m=read_value<float>();hit.pixel=read_value<uint32_t>();
      if (!std::isfinite(point.x_m)||!std::isfinite(point.y_m)||!std::isfinite(point.z_m)||
          !std::isfinite(hit.depth_m)||hit.pixel>=pixels) throw std::runtime_error("Invalid projected sample");
    }
    if (benchmark.empty()) {
      writer.offer(pose,frame,world,projected);
    } else {
      const auto start = std::chrono::steady_clock::now();
      writer.offer(pose,frame,world,projected);
      const auto duration = std::chrono::steady_clock::now() - start;
      timings << frame->timestamp_ns << ','
              << std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count() << '\n';
    }
  }
}
}
int main(int argc,char** argv) {
  std::ios::sync_with_stdio(false);
  try {
    if(argc<2 || argc>4) throw std::runtime_error("Use tools/fusion/replay_photo_sectors.py SESSION NEW_OUTPUT");
    std::string_view benchmark;
    bool save_returns=false;
    for(int i=2;i<argc;++i) {
      std::string_view option=argv[i];
      if(option=="--photo-returns") save_returns=true;
      else if(benchmark.empty()) benchmark=option;
      else throw std::runtime_error("Unexpected replay argument");
    }
    run(argv[1], benchmark, save_returns); return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
