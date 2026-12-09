#include "ImuTracker.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using atlas::slam::ImuTracker;
using atlas::slam::VoxelSlamConfig;
constexpr uint64_t start_ns = 1'000'000'000;
constexpr uint64_t period_ns = 5'000'000;
constexpr double pi = 3.14159265358979323846;
const Eigen::Vector3d measured_bias(0.0296, -0.0117, 0.0168);

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

atlas::imu::ImuSample sample(uint64_t timestamp_ns, const Eigen::Vector3d& gyro,
                            const Eigen::Vector3d& accel = {0, 0, 9.80665}) {
  atlas::imu::ImuSample result;
  result.timestamp = {timestamp_ns, atlas::timesync::ClockSource::Unsynchronized};
  result.gyro_x_rad_s = static_cast<float>(gyro.x());
  result.gyro_y_rad_s = static_cast<float>(gyro.y());
  result.gyro_z_rad_s = static_cast<float>(gyro.z());
  result.accel_x_m_s2 = static_cast<float>(accel.x());
  result.accel_y_m_s2 = static_cast<float>(accel.y());
  result.accel_z_m_s2 = static_cast<float>(accel.z());
  return result;
}

void stable_bias_is_estimated_and_removed() {
  const VoxelSlamConfig config;
  check(measured_bias.norm() > config.stationary_gyro_limit_rad_s,
        "regression must exercise bias above the old raw-gyro gate");
  ImuTracker tracker(config);
  const double roll = 0.2;
  const Eigen::Vector3d gravity(0, std::sin(roll) * config.gravity_m_s2,
                                std::cos(roll) * config.gravity_m_s2);
  // Deterministic noise comparable to the captured stationary sensor. Test
  // both the statistical acceptance and bias removal in later gyro integration.
  for (size_t i = 0; i <= 100; ++i) {
    const double sign = i % 2 == 0 ? 1 : -1;
    tracker.add(sample(start_ns + i * period_ns,
        measured_bias + sign * Eigen::Vector3d(0.0025, -0.0038, 0.0018),
        gravity + Eigen::Vector3d(sign * 0.13, 0, 0)));
    if (i < 100) check(!tracker.ready(), "accepted an incomplete initialization window");
  }
  check(tracker.ready(), "stable measured bias prevented initialization");
  check(tracker.initialized_at() == start_ns + 100 * period_ns,
        "stationary initialization timestamp is incorrect");
  const Eigen::Quaterniond expected(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
  check(tracker.initial_rotation().angularDistance(expected) < 0.001,
        "stationary accelerometer did not recover gravity alignment");
  for (size_t i = 101; i <= 300; ++i)
    tracker.add(sample(start_ns + i * period_ns, measured_bias, gravity));
  const auto path = tracker.path(start_ns + 101 * period_ns, start_ns + 300 * period_ns);
  check(path.has_value(), "initialized IMU did not cover the subsequent stationary interval");
  check(path->back().rotation.angularDistance(Eigen::Quaterniond::Identity()) < 0.001,
        "estimated constant bias caused spurious rotation");
}

void stationary_vibration_uses_a_longer_window_without_changing_gyro_integration() {
  const VoxelSlamConfig config;
  ImuTracker tracker(config);
  constexpr double roll = 0.35;
  const Eigen::Vector3d gravity(0, std::sin(roll) * config.gravity_m_s2,
                                std::cos(roll) * config.gravity_m_s2);
  // 30 Hz vibration: vector RMS ~0.0105 rad/s and ~0.29 m/s². This exceeds
  // the original short-window dispersion gates but has a stable long-term mean.
  for (size_t i = 0; i <= 400; ++i) {
    const double phase = 2 * pi * 30 * static_cast<double>(i) * 0.005;
    const double wave = std::sin(phase);
    tracker.add(sample(start_ns + i * period_ns,
        measured_bias + wave * Eigen::Vector3d(0.0105, -0.0105, 0),
        gravity + Eigen::Vector3d(0.41 * wave, 0, 0)));
    if (i < 400)
      check(!tracker.ready(), "stationary vibration bypassed the complete two-second window");
  }
  check(tracker.ready(), "stationary vibration prevented longer-window initialization");
  check(tracker.initialized_at() == start_ns + 400 * period_ns,
        "longer-window initialization timestamp is incorrect");
  const Eigen::Quaterniond expected(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
  check(tracker.initial_rotation().angularDistance(expected) < 0.001,
        "stationary vibration biased the gravity alignment");
  for (size_t i = 401; i <= 600; ++i)
    tracker.add(sample(start_ns + i * period_ns, measured_bias, gravity));
  auto path = tracker.path(start_ns + 401 * period_ns, start_ns + 600 * period_ns);
  check(path.has_value(), "longer-window initialization lost subsequent IMU coverage");
  check(path->back().rotation.angularDistance(Eigen::Quaterniond::Identity()) < 0.001,
        "vibration was absorbed into a biased stationary attitude path");

  // The robust initialization must not smooth away genuine later rotation.
  for (size_t i = 601; i <= 700; ++i)
    tracker.add(sample(start_ns + i * period_ns,
                       measured_bias + Eigen::Vector3d(0, 0, 0.2), gravity));
  path = tracker.path(start_ns + 601 * period_ns, start_ns + 700 * period_ns);
  check(path.has_value(), "later rotating IMU interval lost coverage");
  const Eigen::Quaterniond expected_yaw(Eigen::AngleAxisd(0.2 * 99 * 0.005,
                                                        Eigen::Vector3d::UnitZ()));
  check(path->back().rotation.angularDistance(expected_yaw) < 0.001,
        "longer initialization altered subsequent real gyro integration");
}

void longer_window_includes_the_final_sample_in_motion_checks() {
  ImuTracker tracker(VoxelSlamConfig{});
  // Exactly 401 samples cover two seconds at 200 Hz. The final sample lies
  // on a 100 ms block boundary and must not be discarded as a partial tail.
  for (size_t i = 0; i <= 400; ++i) {
    const double t = static_cast<double>(i) * 0.005;
    const Eigen::Vector3d acceleration(i == 400 ? 3.0 : 0.0, 0,
        9.80665 + 0.4 * std::sin(2 * pi * 30 * t));
    tracker.add(sample(start_ns + i * period_ns, Eigen::Vector3d::Zero(), acceleration));
    check(!tracker.ready(), "longer initialization discarded a moving final sample");
  }
}

void longer_window_rejects_excessive_vibration_sway_and_rotation() {
  ImuTracker gyro_vibration(VoxelSlamConfig{}), accel_vibration(VoxelSlamConfig{}),
      linear_sway(VoxelSlamConfig{}), angular_sway(VoxelSlamConfig{}), rotating(VoxelSlamConfig{}),
      linear_drift(VoxelSlamConfig{}), angular_drift(VoxelSlamConfig{});
  for (size_t i = 0; i <= 800; ++i) {
    const auto timestamp = start_ns + i * period_ns;
    const double t = static_cast<double>(i) * 0.005;
    const double high = std::sin(2 * pi * 30 * t);
    const double low = std::sin(2 * pi * 2 * t);
    const Eigen::Vector3d noise_gyro = high * Eigen::Vector3d(0.0105, -0.0105, 0);
    const Eigen::Vector3d noise_accel(0.41 * high, 0, 9.80665);
    // Excessive raw RMS, despite a near-zero mean within each 100 ms block.
    gyro_vibration.add(sample(timestamp, measured_bias + Eigen::Vector3d(0.025 * high, 0, 0),
                              noise_accel));
    accel_vibration.add(sample(timestamp, measured_bias + noise_gyro,
                               {0.65 * high, 0, 9.80665}));
    // RMS remains below the relaxed raw limits, but the low-frequency means
    // reveal actual sway instead of stationary high-frequency sensor noise.
    linear_sway.add(sample(timestamp, measured_bias + noise_gyro,
                           noise_accel + Eigen::Vector3d(0, 0.35 * low, 0)));
    angular_sway.add(sample(timestamp, measured_bias + noise_gyro + Eigen::Vector3d(0, 0, 0.009 * low),
                            noise_accel));
    rotating.add(sample(timestamp, Eigen::Vector3d(0, 0, 0.055) + noise_gyro, noise_accel));
    // These gradual changes remain inside block RMS/peak limits but exceed
    // the first-to-last block delta across the complete two-second window.
    linear_drift.add(sample(timestamp, measured_bias + noise_gyro,
                            noise_accel + Eigen::Vector3d(0, 0.06 * t, 0)));
    angular_drift.add(sample(timestamp, measured_bias + noise_gyro + Eigen::Vector3d(0, 0, 0.004 * t),
                             noise_accel));
    check(!gyro_vibration.ready(), "excessive gyro vibration passed the longer raw-noise limit");
    check(!accel_vibration.ready(), "excessive acceleration vibration passed the longer raw-noise limit");
    check(!linear_sway.ready(), "low-frequency acceleration sway was calibrated as stationary");
    check(!angular_sway.ready(), "low-frequency rotation sway was calibrated as stationary");
    check(!rotating.ready(), "longer-window fallback absorbed constant rotation into gyro bias");
    check(!linear_drift.ready(), "gradual acceleration drift passed the endpoint stability guard");
    check(!angular_drift.ready(), "gradual rotation drift passed the endpoint stability guard");
  }
}

void variable_motion_and_outliers_are_not_bias() {
  ImuTracker varying(VoxelSlamConfig{}), outliers(VoxelSlamConfig{});
  for (size_t i = 0; i <= 800; ++i) {
    // Every sample is below 0.03 rad/s; the independent dispersion gate must
    // nevertheless reject this varying rotation.
    varying.add(sample(start_ns + i * period_ns, {i % 2 == 0 ? 0.02 : -0.02, 0, 0}));
    // Sparse peaks have RMS below 0.01 but exceed the individual residual gate.
    outliers.add(sample(start_ns + i * period_ns, {i % 20 == 0 ? 0.04 : 0, 0, 0}));
    check(!varying.ready(), "varying motion was calibrated as gyro bias");
    check(!outliers.ready(), "sparse rotation peaks were calibrated as gyro bias");
  }
}

void sustained_rotation_is_rejected_then_a_stationary_window_recovers() {
  ImuTracker tracker(VoxelSlamConfig{});
  for (size_t i = 0; i < 200; ++i) {
    tracker.add(sample(start_ns + i * period_ns, {0, 0, 0.2}));
    check(!tracker.ready(), "strong constant yaw was absorbed into gyro bias");
  }
  for (size_t i = 200; i <= 300; ++i) {
    tracker.add(sample(start_ns + i * period_ns, measured_bias));
    if (i < 300) check(!tracker.ready(), "accepted a window still containing strong rotation");
  }
  check(tracker.ready(), "initialization did not recover once the sensor stopped");
  check(tracker.initialized_at() == start_ns + 300 * period_ns,
        "initialization retained samples from the moving interval");
}

void acceleration_and_timestamp_guards_remain_active() {
  ImuTracker accelerating(VoxelSlamConfig{}), wrong_gravity(VoxelSlamConfig{}), gaps(VoxelSlamConfig{});
  uint64_t gap_time = start_ns;
  for (size_t i = 0; i <= 800; ++i) {
    const double sway = 0.4 * std::sin(2 * pi * 2 * static_cast<double>(i) * 0.005);
    accelerating.add(sample(start_ns + i * period_ns, measured_bias,
                           {sway, 0, 9.80665}));
    wrong_gravity.add(sample(start_ns + i * period_ns, measured_bias, {0, 0, 8.5}));
    gap_time += i % 20 == 0 ? 40'000'000 : period_ns;
    gaps.add(sample(gap_time, measured_bias));
    check(!accelerating.ready(), "varying acceleration was accepted as stationary gravity");
    check(!wrong_gravity.ready(), "non-gravitational acceleration initialized attitude");
    check(!gaps.ready(), "IMU gaps were accepted during stationary initialization");
  }
}

void interrupted_stream_preserves_calibration_without_bridging_history() {
  const VoxelSlamConfig config;
  ImuTracker tracker(config);
  constexpr double roll = .3;
  const Eigen::Vector3d gravity(0, std::sin(roll)*config.gravity_m_s2,
                                std::cos(roll)*config.gravity_m_s2);
  for (size_t i=0;i<=100;++i)
    check(tracker.add(sample(start_ns+i*period_ns,measured_bias,gravity)),
          "stationary initialization sample rejected");
  check(tracker.ready(), "fixture did not initialize");
  const auto bias=tracker.gyro_bias_rad_s().eval();
  const auto initial_rotation=tracker.initial_rotation();
  const auto initialized_at=tracker.initialized_at();
  const auto old_end=tracker.latest_time();
  check(tracker.path(old_end-2*period_ns,old_end).has_value(),
        "fixture did not have pre-interruption coverage");
  tracker.discard_history_preserving_calibration();
  tracker.discard_history_preserving_calibration(); // idempotent, no calibration reset
  check(tracker.ready() && tracker.initialized_at()==initialized_at,
        "transport interruption erased the stationary calibration");
  check(tracker.latest_time()==0 && !tracker.path(old_end-period_ns,old_end),
        "discarded IMU history remains available");
  check(!tracker.stationary_now(old_end), "discarded stationary samples still authorize stillness");
  check(!tracker.add(sample(old_end,measured_bias,gravity)) &&
        !tracker.add(sample(old_end-period_ns,measured_bias,gravity)),
        "history clearing reset the monotonic timestamp watermark");

  // Even a gap below maximum_imu_gap_ns must not be interpolated after an
  // explicit discard. The fresh sensor is rotating and accelerating; it cannot
  // pass the stationary initialization gate and must use the retained bias.
  const uint64_t fresh_begin=old_end+2*period_ns;
  const Eigen::Vector3d omega(.10,-.20,.35);
  const Eigen::Vector3d moving_accel(3,2,7);
  check(tracker.add(sample(fresh_begin,measured_bias+omega,moving_accel)),
        "first fresh moving sample rejected");
  check(!tracker.path(fresh_begin,fresh_begin+period_ns),
        "fresh integration extrapolated past its only sample");
  for (size_t i=1;i<=12;++i)
    check(tracker.add(sample(fresh_begin+i*period_ns,measured_bias+omega,moving_accel)),
          "fresh moving sample rejected");
  const auto fresh_end=fresh_begin+12*period_ns;
  const auto path=tracker.path(fresh_begin,fresh_end);
  check(path.has_value(), "moving stream required another stationary initialization window");
  const auto expected=atlas::slam::rotation_increment(omega*(12*.005));
  check(path->back().rotation.angularDistance(expected)<1e-7,
        "fresh gyro path did not remove the preserved measured bias");
  check(!tracker.path(old_end,fresh_end) && !tracker.path(fresh_begin-1,fresh_end),
        "relative rotation crossed the discarded interval");
  check(tracker.gyro_bias_rad_s()==bias &&
        tracker.initial_rotation().coeffs()==initial_rotation.coeffs() &&
        tracker.initialized_at()==initialized_at,
        "fresh movement changed retained stationary calibration");
  check(!tracker.stationary_now(fresh_end), "new movement was reported as stationary");

  // Nonfinite samples cannot advance the watermark and lock out valid packets.
  const auto future=fresh_end+period_ns;
  check(!tracker.add(sample(future,{std::numeric_limits<double>::quiet_NaN(),0,0})),
        "nonfinite gyro accepted");
  check(tracker.add(sample(future,measured_bias+omega,moving_accel)),
        "rejected nonfinite sample advanced the watermark");
  tracker.discard_history_preserving_calibration();
  check(!tracker.add(sample(fresh_end,measured_bias)),
        "second discard forgot the most recent timestamp watermark");
  const auto restart=future+2'000'000'000ULL;
  for(size_t i=0;i<=4;++i)check(tracker.add(sample(restart+i*period_ns,measured_bias+omega,moving_accel)),
                              "long interrupted moving stream was rejected");
  check(tracker.path(restart,restart+4*period_ns).has_value() &&
        !tracker.path(future,restart+4*period_ns),
        "long interruption was bridged or fresh local gyro coverage unavailable");
}

void clearing_uninitialized_history_keeps_initialization_guards() {
  ImuTracker tracker(VoxelSlamConfig{});
  // Timestamp zero is a real watermark too, not an uninitialized sentinel.
  check(tracker.add(sample(0,measured_bias)), "initial timestamp zero rejected");
  tracker.discard_history_preserving_calibration();
  check(!tracker.add(sample(0,measured_bias)), "zero timestamp watermark was discarded");
  for(size_t i=1;i<=60;++i)check(tracker.add(sample(i*period_ns,measured_bias)),
                               "partial initialization sample rejected");
  check(!tracker.ready(), "partial initialization unexpectedly succeeded");
  const auto old_end=tracker.latest_time();
  tracker.discard_history_preserving_calibration();
  check(!tracker.ready() && tracker.initialized_at()==0 && tracker.latest_time()==0,
        "history discard fabricated a stationary calibration");
  check(!tracker.add(sample(old_end-period_ns,measured_bias)),
        "uninitialized clear admitted stale history");
  for(size_t i=1;i<=60;++i)check(tracker.add(sample(old_end+i*period_ns,measured_bias)),
                               "fresh incomplete stationary sample rejected");
  check(!tracker.ready() && !tracker.path(old_end+period_ns,old_end+60*period_ns),
        "initialization combined old and fresh half-windows across discard");
  for(size_t i=61;i<=101;++i)check(tracker.add(sample(old_end+i*period_ns,measured_bias)),
                                "fresh stationary initialization sample rejected");
  check(tracker.ready() && tracker.initialized_at()==old_end+101*period_ns,
        "a complete fresh stationary window failed to initialize after discard");
}
}  // namespace

int main() {
  try {
    stable_bias_is_estimated_and_removed();
    stationary_vibration_uses_a_longer_window_without_changing_gyro_integration();
    longer_window_includes_the_final_sample_in_motion_checks();
    longer_window_rejects_excessive_vibration_sway_and_rotation();
    variable_motion_and_outliers_are_not_bias();
    sustained_rotation_is_rejected_then_a_stationary_window_recovers();
    acceleration_and_timestamp_guards_remain_active();
    interrupted_stream_preserves_calibration_without_bridging_history();
    clearing_uninitialized_history_keeps_initialization_guards();
    std::cout << "IMU bias, motion rejection and initialization guard tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
