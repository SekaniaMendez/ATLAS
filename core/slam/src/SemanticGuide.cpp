#include "SemanticGuide.hpp"
#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iostream>
#include <mutex>
#include <set>
#include <thread>
#include <tuple>

namespace atlas::slam {
namespace fs = std::filesystem;
namespace {
using SampleKey = std::tuple<uint64_t, double, double, double>;
SampleKey key(const MapPoint& p) { return {p.observation_timestamp_ns, p.x_m, p.y_m, p.z_m}; }
struct Sample {
  uint32_t pixel;
  float depth;
  MapPoint point;
};
struct Batch {
  PoseEstimate pose;
  std::shared_ptr<const sensors::CameraRgbFrame> photo;
  std::vector<Sample> samples;
};
template<typename T>
void write_value(std::ostream& stream, const T& value) {
  static_assert(std::endian::native == std::endian::little);
  stream.write(reinterpret_cast<const char*>(&value), sizeof(value));
}
void publish(const fs::path& folder, uint64_t id, const Batch& batch) {
  const auto& image = *batch.photo;
  const auto temp = folder / "request.tmp";
  std::ofstream stream(temp, std::ios::binary);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.write("ASG1", 4);
  write_value(stream, id);
  write_value(stream, image.timestamp_ns);
  write_value(stream, batch.pose.segment_id);
  write_value(stream, image.width);
  write_value(stream, image.height);
  write_value(stream, static_cast<uint32_t>(batch.samples.size()));
  // The LiDAR origin is used for viewpoint diversity in local SLAM coordinates.
  for (double pos : {batch.pose.x_m, batch.pose.y_m, batch.pose.z_m}) write_value(stream, pos);
  stream.write(reinterpret_cast<const char*>(image.rgb.data()), image.rgb.size());
  for (const auto& sample : batch.samples) {
    write_value(stream, sample.pixel);
    write_value(stream, sample.depth);
    for (double coord : {sample.point.x_m, sample.point.y_m, sample.point.z_m})
      write_value(stream, static_cast<float>(coord));
  }
  stream.close();
  fs::rename(temp, folder / "request.bin");
}
}

struct SemanticGuide::Impl {
  explicit Impl(fs::path path) : folder(std::move(path)), worker([this]{ run(); }) {}
  fs::path folder;
  std::mutex mutex;
  std::condition_variable changed;
  bool stopping = false, failed = false;
  // Collect later scans of the same exposure into a single inference request.
  std::deque<Batch> pending;
  uint64_t processed_batches = 0, inspected_points = 0, refused_offers = 0;
  std::atomic<bool> has_exclusions{false};
  std::deque<std::pair<uint64_t, uint64_t>> recent;
  mutable std::mutex exclusion_mutex;
  std::set<SampleKey> excluded;
  std::thread worker;

  void run() {
    using namespace std::chrono_literals;
    try {
      for (uint64_t id = 1; ; ++id) {
        std::unique_lock lock(mutex);
        changed.wait(lock, [&]{ return stopping || !pending.empty(); });
        if (pending.empty()) return;
        auto batch = std::move(pending.front());
        pending.pop_front();
        lock.unlock();
        publish(folder, id, batch);
        const auto response = folder / "response.bin";
        const auto deadline = std::chrono::steady_clock::now() + 20s;
        while (!fs::exists(response)) {
          if (fs::exists(folder / "error.txt") || std::chrono::steady_clock::now() >= deadline)
            throw std::runtime_error("El clasificador no respondió a tiempo.");
          std::this_thread::sleep_for(20ms);
        }
        std::ifstream result(response, std::ios::binary);
        uint64_t ticket = 0;
        std::vector<unsigned char> flags(batch.samples.size());
        result.read(reinterpret_cast<char*>(&ticket), sizeof(ticket));
        result.read(reinterpret_cast<char*>(flags.data()), flags.size());
        if (!result || ticket != id || result.peek() != std::char_traits<char>::eof())
          throw std::runtime_error("Respuesta de clasificación incompatible.");
        fs::remove(response);
        ++processed_batches;
        inspected_points += flags.size();
        std::lock_guard guard(exclusion_mutex);
        for (size_t i = 0; i < flags.size(); ++i) {
          if (flags[i] != 1) continue;
          if (excluded.size() >= 2'000'000)
            throw std::runtime_error("Límite de muestras de personas alcanzado.");
          excluded.insert(key(batch.samples[i].point));
          has_exclusions.store(true, std::memory_order_relaxed);
        }
      }
    } catch (const std::exception& e) {
      std::lock_guard lock(mutex);
      failed = true;
      std::cerr << "[ATLAS YOLO] Filtro parcial: " << e.what() << std::endl;
      std::ofstream(folder / "filter-error.txt") << e.what();
    }
  }
};
SemanticGuide::SemanticGuide(fs::path directory) : impl_(std::make_unique<Impl>(std::move(directory))) {}
SemanticGuide::~SemanticGuide() { finish(); }
void SemanticGuide::finish() {
  { std::lock_guard lock(impl_->mutex); impl_->stopping = true; }
  impl_->changed.notify_one();
  if (!impl_->worker.joinable()) return;
  impl_->worker.join();
  std::ofstream(impl_->folder / "filter-summary.json")
      << "{\"processed_batches\":" << impl_->processed_batches
      << ",\"inspected_points\":" << impl_->inspected_points
      << ",\"excluded_observations\":" << impl_->excluded.size()
      << ",\"queue_full_offers\":" << impl_->refused_offers << "}\n";
}
bool SemanticGuide::excluded(const MapPoint& point) const {
  if (!impl_->has_exclusions.load(std::memory_order_relaxed)) return false;
  std::lock_guard lock(impl_->exclusion_mutex);
  return impl_->excluded.contains(key(point));
}
void SemanticGuide::offer(const PoseEstimate& pose, std::shared_ptr<const sensors::CameraRgbFrame> image,
                          std::span<const MapPoint> world, std::span<const ProjectedCameraColor> pixels) {
  if (!image || pixels.empty()) return;
  std::unique_lock lock(impl_->mutex, std::try_to_lock);
  if (!lock || impl_->failed || impl_->stopping) return;
  const auto id = std::make_pair(pose.timestamp.nanoseconds, image->timestamp_ns);
  if (std::find(impl_->recent.begin(), impl_->recent.end(), id) != impl_->recent.end()) return;
  auto next = std::find_if(impl_->pending.begin(), impl_->pending.end(), [&](const Batch& b) {
    return b.pose.segment_id == pose.segment_id && b.photo->timestamp_ns == image->timestamp_ns;
  });
  if (pixels.size() > 65536 || (next == impl_->pending.end() && impl_->pending.size() >= 8) ||
      (next != impl_->pending.end() && pixels.size() + next->samples.size() > 65536)) {
    ++impl_->refused_offers;
    return;
  }
  if (next == impl_->pending.end()) {
    impl_->pending.push_back({pose, std::move(image), {}});
    next = std::prev(impl_->pending.end());
  }
  next->samples.reserve(next->samples.size() + pixels.size());
  for (const auto& obs : pixels) {
    if (obs.point_index < world.size() && obs.camera_timestamp_ns == next->photo->timestamp_ns)
      next->samples.push_back({obs.pixel, obs.depth_m, world[obs.point_index]});
  }
  if (next->samples.empty()) {
    impl_->pending.erase(next);
    return;
  }
  impl_->recent.push_back(id);
  if (impl_->recent.size() > 512) impl_->recent.pop_front();
  lock.unlock();
  impl_->changed.notify_one();
}
}
