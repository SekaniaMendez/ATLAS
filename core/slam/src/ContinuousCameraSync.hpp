#pragma once

#include <atlas/imu/ImuSample.hpp>
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace atlas::slam {
struct CameraSyncEstimate {
  bool ready = false;
  std::string state = "waiting_motion";
  std::string reason = "insufficient_samples";
  int64_t offset_ns = 0; // LiDAR = phone + offset evaluated at requested phone time
  uint64_t uncertainty_ns = UINT64_MAX; // empirical, never a certified bound
  uint64_t age_ns = UINT64_MAX;
  uint64_t epoch = 0;
  double training_correlation = 0;
  double validation_correlation = 0;
  double peak_margin = 0;
  double drift_ppm = 0;
};

/// The correlation worker never runs on the SLAM worker. Arrival determines
/// only a broad search center; only timestamped motion can accept an alignment.
class ContinuousCameraSync {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;
  using Now = std::function<TimePoint()>;
  explicit ContinuousCameraSync(timesync::ClockSource clock,
      Now now = [] { return std::chrono::steady_clock::now(); });
  ~ContinuousCameraSync();
  void camera(uint64_t image_timestamp_ns, std::span<const sensors::CameraMotionSample> samples);
  void gyro(const imu::ImuSample& sample);
  [[nodiscard]] CameraSyncEstimate estimate(uint64_t phone_timestamp_ns = 0) const;
  /// For deterministic offline tests/replay only; never called by live SLAM.
  void wait_until_idle();
 private:
  struct Gyro { uint64_t timestamp_ns; double speed; };
  struct Fit {
    bool accepted = false;
    std::string reason = "insufficient_samples";
    uint64_t reference_phone_ns = 0, last_phone_ns = 0, uncertainty_ns = UINT64_MAX;
    int64_t offset_ns = 0;
    double train = 0, validation = 0, margin = 0;
  };
  struct Model {
    Fit fit;
    double drift_ppm = 0, drift_uncertainty_ppm = 500;
    TimePoint updated{};
  };
  void reset_locked(const std::string& reason);
  void request_locked();
  void run();
  static Fit fit(const std::vector<sensors::CameraMotionSample>& phone,
      const std::vector<Gyro>& gyro, uint64_t phone_anchor, uint64_t lidar_anchor,
      const std::optional<Model>& previous, bool wide_search);
  timesync::ClockSource clock_;
  Now now_;
  mutable std::mutex mutex_;
  std::condition_variable wake_, idle_;
  bool stopping_ = false, pending_ = false, busy_ = false;
  std::thread worker_;
  std::deque<sensors::CameraMotionSample> phone_;
  std::deque<Gyro> gyro_;
  std::deque<Fit> drift_history_;
  std::optional<Model> model_;
  std::optional<uint64_t> last_image_, previous_camera_gyro_;
  uint64_t phone_anchor_ = 0, lidar_anchor_ = 0, last_request_phone_ = 0;
  uint64_t epoch_ = 0;
  unsigned failed_fits_ = 0;
  TimePoint camera_received_{}, gyro_received_{};
  std::string state_ = "waiting_motion", reason_ = "insufficient_samples";
};
}  // namespace atlas::slam
