#pragma once

#include <atlas/imu/ImuSample.hpp>
#include <atlas/slam/voxel_slam_config.hpp>
#include "ReferenceCaptureMotion.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <deque>
#include <optional>
#include <vector>

namespace atlas::slam {

inline Eigen::Quaterniond rotation_increment(const Eigen::Vector3d& angle) {
  const double norm = angle.norm();
  return norm > 1e-12 ? Eigen::Quaterniond(Eigen::AngleAxisd(norm, angle / norm))
                      : Eigen::Quaterniond::Identity();
}

/// Gyro-only relative attitude. Accelerometer is used exclusively for stationary
/// gravity initialization, never double-integrated into an unbounded position.
class ImuTracker {
 public:
  struct Knot {
    uint64_t time_ns;
    Eigen::Quaterniond rotation;
  };
  explicit ImuTracker(const VoxelSlamConfig& config)
      : config_(config),
        imu_to_lidar_(config.imu_to_lidar_rotation_xyzw[3],
                      config.imu_to_lidar_rotation_xyzw[0],
                      config.imu_to_lidar_rotation_xyzw[1],
                      config.imu_to_lidar_rotation_xyzw[2]) {
    imu_to_lidar_.normalize();
  }
  bool add(const imu::ImuSample& sample) {
    const Eigen::Vector3d gyro = imu_to_lidar_ *
        Eigen::Vector3d(sample.gyro_x_rad_s, sample.gyro_y_rad_s, sample.gyro_z_rad_s);
    const Eigen::Vector3d accel = imu_to_lidar_ *
        Eigen::Vector3d(sample.accel_x_m_s2, sample.accel_y_m_s2, sample.accel_z_m_s2);
    if (!gyro.allFinite() || !accel.allFinite() ||
        (last_accepted_timestamp_ns_ && sample.timestamp.nanoseconds <= *last_accepted_timestamp_ns_))
      return false;
    samples_.push_back({sample.timestamp.nanoseconds, gyro, accel});
    last_accepted_timestamp_ns_ = sample.timestamp.nanoseconds;
    if (!ready_) initialize();
    while (samples_.size() > config_.maximum_imu_samples ||
           (samples_.size() > 2 && samples_.back().time_ns - samples_[1].time_ns >
                                       config_.imu_history_ns)) samples_.pop_front();
    return true;
  }
  /// A transport interruption invalidates integration history, not a previously
  /// measured stationary calibration. Only use for the SAME sensor/clock epoch;
  /// construct a fresh tracker after a sensor change or timestamp reset.
  /// No attitude is extrapolated through the missing interval. path() needs
  /// entirely fresh coverage; geometric relocalization must recover gap motion.
  /// Clearing an uninitialized tracker cannot manufacture a calibration.
  void discard_history_preserving_calibration() {
    samples_.clear();
    // Keep the monotonic watermark even while latest_time() reports no history.
    // Replayed or older packets must not repopulate a discarded interval.
  }
  bool ready() const { return ready_; }
  uint64_t initialized_at() const { return initialized_at_; }
  uint64_t latest_time() const { return samples_.empty() ? 0 : samples_.back().time_ns; }
  const Eigen::Quaterniond& initial_rotation() const { return initial_rotation_; }
  /// Estimated from the accepted stationary window; not an extrinsic calibration.
  const Eigen::Vector3d& gyro_bias_rad_s() const { return bias_; }
  /// Conservative recent stillness evidence for a geometric anchor. This is
  /// not proof of zero translation (constant-speed motion is unobservable to
  /// IMU); the caller must also require stable measured poses and surfaces.
  bool stationary_now(uint64_t end_ns) const {
    return recent_motion(end_ns, config_.stationary_gyro_limit_rad_s, config_.stationary_accel_tolerance_m_s2,
                         config_.stationary_gyro_stddev_rad_s, config_.stationary_accel_stddev_m_s2)
           == ReferenceMotionIssue::None;
  }
  ReferenceMotionIssue reference_motion(uint64_t end_ns) const {
    return recent_motion(end_ns, reference_peak_gyro_rad_s, reference_peak_accel_m_s2,
                         reference_rms_gyro_rad_s, reference_rms_accel_m_s2);
  }

 private:
  ReferenceMotionIssue recent_motion(uint64_t end_ns, double peak_gyro, double peak_accel,
                                     double rms_gyro, double rms_accel) const {
    constexpr uint64_t window_ns = 500'000'000;
    if (!ready_ || end_ns < window_ns || end_ns < initialized_at_ ||
        !path(end_ns - window_ns, end_ns)) return ReferenceMotionIssue::ImuCoverage;
    const uint64_t begin_ns = end_ns - window_ns;
    Eigen::Vector3d mean_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
    size_t count = 0;
    for (const auto& sample : samples_) {
      if (sample.time_ns < begin_ns || sample.time_ns > end_ns) continue;
      const Eigen::Vector3d corrected = sample.gyro - bias_;
      if (corrected.norm() > peak_gyro) return ReferenceMotionIssue::AngularSpeed;
      if (std::abs(sample.accel.norm() - config_.gravity_m_s2) > peak_accel)
        return ReferenceMotionIssue::Acceleration;
      mean_accel += sample.accel; mean_gyro += corrected; ++count;
    }
    if (count < config_.minimum_initialization_imu_samples) return ReferenceMotionIssue::ImuCoverage;
    mean_accel /= double(count); mean_gyro /= double(count);
    double accel_variance = 0, gyro_variance = 0;
    for (const auto& sample : samples_) {
      if (sample.time_ns < begin_ns || sample.time_ns > end_ns) continue;
      accel_variance += (sample.accel - mean_accel).squaredNorm();
      gyro_variance += (sample.gyro - bias_ - mean_gyro).squaredNorm();
    }
    if (std::sqrt(accel_variance/double(count)) > rms_accel) return ReferenceMotionIssue::AccelerationVibration;
    if (std::sqrt(gyro_variance/double(count)) > rms_gyro) return ReferenceMotionIssue::AngularVibration;
    return ReferenceMotionIssue::None;
  }

 public:
  std::optional<std::vector<Knot>> path(uint64_t start, uint64_t end) const {
    if (!ready_ || end < start || samples_.empty() || samples_.front().time_ns > start ||
        samples_.back().time_ns < end) return std::nullopt;
    auto first = std::upper_bound(samples_.begin(), samples_.end(), start,
        [](uint64_t t, const Sample& s) { return t < s.time_ns; });
    if (first == samples_.begin()) return std::nullopt;
    --first;
    std::vector<Knot> result{{start, Eigen::Quaterniond::Identity()}};
    uint64_t time = start;
    auto current = first;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    while (time < end) {
      const auto next = std::next(current);
      if (next == samples_.end()) return std::nullopt;
      const uint64_t gap = next->time_ns - current->time_ns;
      if (gap > config_.maximum_imu_gap_ns) return std::nullopt;
      const uint64_t stop = std::min(end, next->time_ns);
      const double a = static_cast<double>(time - current->time_ns) / static_cast<double>(gap);
      const double b = static_cast<double>(stop - current->time_ns) / static_cast<double>(gap);
      const Eigen::Vector3d rate = current->gyro +
          ((a + b) * 0.5) * (next->gyro - current->gyro) - bias_;
      q = (q * rotation_increment(rate * (static_cast<double>(stop - time) * 1e-9))).normalized();
      result.push_back({stop, q});
      time = stop;
      current = next;
    }
    return result;
  }
  static Eigen::Quaterniond at(const std::vector<Knot>& path, uint64_t time) {
    const auto upper = std::lower_bound(path.begin(), path.end(), time,
        [](const Knot& k, uint64_t t) { return k.time_ns < t; });
    if (upper == path.begin()) return upper->rotation;
    if (upper == path.end()) return path.back().rotation;
    const auto& lower = *std::prev(upper);
    const double alpha = static_cast<double>(time - lower.time_ns) /
                         static_cast<double>(upper->time_ns - lower.time_ns);
    return lower.rotation.slerp(alpha, upper->rotation);
  }

 private:
  struct Sample {
    uint64_t time_ns;
    Eigen::Vector3d gyro, accel;
  };
  struct StationaryWindow {
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero(), accel = Eigen::Vector3d::Zero();
    double gyro_rms = 0, accel_rms = 0;
  };
  using SampleIterator = std::deque<Sample>::const_iterator;

  std::optional<StationaryWindow> stationary_window(SampleIterator begin) const {
    StationaryWindow result;
    for (auto it = begin; it != samples_.end(); ++it) {
      if (std::abs(it->accel.norm() - config_.gravity_m_s2) >
              config_.stationary_accel_tolerance_m_s2 ||
          (it != begin && it->time_ns - std::prev(it)->time_ns > config_.maximum_imu_gap_ns))
        return std::nullopt;
      result.gyro += it->gyro; result.accel += it->accel;
    }
    const double count = static_cast<double>(samples_.end() - begin);
    result.gyro /= count; result.accel /= count;
    // Constant rotation cannot be inferred from dispersion alone.
    if (result.gyro.norm() > config_.maximum_initialization_gyro_bias_rad_s ||
        result.accel.norm() < config_.gravity_m_s2 * 0.5) return std::nullopt;
    for (auto it = begin; it != samples_.end(); ++it) {
      const Eigen::Vector3d residual = it->gyro - result.gyro;
      if (residual.norm() > config_.stationary_gyro_limit_rad_s) return std::nullopt;
      result.gyro_rms += residual.squaredNorm();
      result.accel_rms += (it->accel - result.accel).squaredNorm();
    }
    result.gyro_rms = std::sqrt(result.gyro_rms / count);
    result.accel_rms = std::sqrt(result.accel_rms / count);
    return result;
  }

  std::optional<StationaryWindow> stationary_vibration_window() const {
    // A resting MID-360 can have bounded high-frequency vibration above the
    // short-window RMS limit. Require a longer, stable mean instead of globally
    // loosening motion thresholds. Raw gravity, gyro peak/bias and gap gates
    // still apply, and neither path() nor the stored IMU samples are filtered.
    constexpr uint64_t kConfirmationNs = 2'000'000'000;
    constexpr uint64_t kBlockNs = 100'000'000;
    const uint64_t duration = std::max(kConfirmationNs, config_.imu_initialization_ns);
    const uint64_t end = samples_.back().time_ns;
    auto begin = samples_.end() - 1;
    while (begin != samples_.begin() && end - begin->time_ns < duration) --begin;
    if (end - begin->time_ns < duration) return std::nullopt;
    auto window = stationary_window(begin);
    if (!window || window->gyro_rms > 1.5 * config_.stationary_gyro_stddev_rad_s ||
        window->accel_rms > 2.0 * config_.stationary_accel_stddev_m_s2) return std::nullopt;

    const uint64_t blocks = duration / kBlockNs;
    auto it = begin;
    double gyro_variance = 0, accel_variance = 0;
    Eigen::Vector3d first_gyro = Eigen::Vector3d::Zero(), first_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_gyro = Eigen::Vector3d::Zero(), last_accel = Eigen::Vector3d::Zero();
    for (uint64_t block = 0; block < blocks; ++block) {
      const uint64_t block_start = begin->time_ns + block * kBlockNs;
      const auto block_begin = it;
      Eigen::Vector3d gyro = Eigen::Vector3d::Zero(), accel = Eigen::Vector3d::Zero();
      size_t count = 0;
      // Include the final samples (also for non-multiple custom durations),
      // so a new movement at the end cannot bypass the block stability gates.
      while (it != samples_.end() &&
             (block + 1 == blocks || it->time_ns - block_start < kBlockNs)) {
        gyro += it->gyro; accel += it->accel; ++count; ++it;
      }
      if (count < 3 || std::prev(it)->time_ns - block_begin->time_ns < kBlockNs / 2)
        return std::nullopt;
      gyro /= static_cast<double>(count); accel /= static_cast<double>(count);
      const double gyro_delta = (gyro - window->gyro).norm();
      const double accel_delta = (accel - window->accel).norm();
      if (gyro_delta > config_.stationary_gyro_stddev_rad_s ||
          accel_delta > 0.5 * config_.stationary_accel_stddev_m_s2) return std::nullopt;
      gyro_variance += gyro_delta * gyro_delta;
      accel_variance += accel_delta * accel_delta;
      if (block == 0) { first_gyro = gyro; first_accel = accel; }
      last_gyro = gyro; last_accel = accel;
    }
    if (std::sqrt(gyro_variance / static_cast<double>(blocks)) >
            0.5 * config_.stationary_gyro_stddev_rad_s ||
        std::sqrt(accel_variance / static_cast<double>(blocks)) >
            0.25 * config_.stationary_accel_stddev_m_s2 ||
        (last_gyro - first_gyro).norm() > 0.5 * config_.stationary_gyro_stddev_rad_s ||
        (last_accel - first_accel).norm() > 0.5 * config_.stationary_accel_stddev_m_s2)
      return std::nullopt;
    return window;
  }

  void initialize() {
    if (samples_.size() < config_.minimum_initialization_imu_samples) return;
    const uint64_t end = samples_.back().time_ns;
    auto begin = samples_.end() - 1;
    while (begin != samples_.begin() && end - begin->time_ns < config_.imu_initialization_ns) --begin;
    if (end - begin->time_ns < config_.imu_initialization_ns ||
        static_cast<size_t>(samples_.end() - begin) < config_.minimum_initialization_imu_samples) return;
    auto window = stationary_window(begin);
    if (!window) return;
    if (window->gyro_rms > config_.stationary_gyro_stddev_rad_s ||
        window->accel_rms > config_.stationary_accel_stddev_m_s2) {
      window = stationary_vibration_window();
      if (!window) return;
    }
    bias_ = window->gyro;
    initial_rotation_ = Eigen::Quaterniond::FromTwoVectors(window->accel, Eigen::Vector3d::UnitZ()).normalized();
    initialized_at_ = end;
    ready_ = true;
  }
  VoxelSlamConfig config_;
  Eigen::Quaterniond imu_to_lidar_;
  std::deque<Sample> samples_;
  std::optional<uint64_t> last_accepted_timestamp_ns_;
  Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond initial_rotation_ = Eigen::Quaterniond::Identity();
  uint64_t initialized_at_ = 0;
  bool ready_ = false;
};

}  // namespace atlas::slam
