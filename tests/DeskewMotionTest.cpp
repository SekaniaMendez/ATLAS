#include "MotionTrajectory.hpp"
#include "ImuTracker.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using atlas::slam::MotionTrajectory;
using atlas::slam::MotionCompensationConfig;
using atlas::slam::PoseEstimate;
using atlas::slam::TrackingState;
using atlas::timesync::ClockSource;
using Eigen::Vector3d;
constexpr uint64_t epoch = 1'800'000'000'000'000'000ULL;
constexpr double intervals[] = {0., .07, .16, .25, .36, .48, .59};
uint64_t timestamp(double seconds) { return epoch + uint64_t(std::llround(seconds * 1e9)); }
void check(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
PoseEstimate pose(double seconds, const Vector3d& position, uint64_t segment = 0) {
  PoseEstimate p;
  p.timestamp = {timestamp(seconds), ClockSource::Unsynchronized};
  p.x_m = position.x(); p.y_m = position.y(); p.z_m = position.z();
  p.state = TrackingState::Tracking; p.segment_id = segment;
  return p;
}
void feed(MotionTrajectory& motion, double speed, double acceleration) {
  for (double t : intervals)
    motion.observe(pose(t, {speed*t + .5*acceleration*t*t, 0, 0}), true);
}

void accelerated_and_braking_scans_align_fixed_walls() {
  for (double acceleration : {1.2, -1.2}) {
    const double speed = acceleration > 0 ? .2 : 1.5;
    MotionTrajectory motion;
    feed(motion, speed, acceleration);
    const Vector3d fallback(speed + acceleration*(.59-.10), 0, 0);
    const auto model = motion.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Unsynchronized}, fallback, true);
    check(model.curved(), "valid accelerated trajectory rejected");
    check((model.acceleration - Vector3d(acceleration,0,0)).norm() < 1e-9,
          "nonuniform timestamps biased acceleration estimate");
    const auto truth_position = [&](double t) { return Vector3d(speed*t + .5*acceleration*t*t, 0, 0); };
    const Eigen::Quaterniond end_rotation(Eigen::AngleAxisd(.7*.69, Vector3d::UnitZ()));
    const auto local = model.in_frame(end_rotation.conjugate());
    double squared_curved = 0, squared_linear = 0;
    for (size_t i = 0; i <= 100; ++i) {
      const double t = .59 + double(i)*.001;
      const Eigen::Quaterniond rotation(Eigen::AngleAxisd(.7*t, Vector3d::UnitZ()));
      const Vector3d wall(5., 1.+double(i)*.01, 2.);
      const Vector3d raw = rotation.conjugate() * (wall-truth_position(t));
      const Vector3d rotated = end_rotation.conjugate()*rotation*raw;
      const Vector3d expected = end_rotation.conjugate()*(wall-truth_position(.69));
      const Vector3d corrected = rotated + local.translation_offset(timestamp(t));
      const Vector3d baseline = rotated + (end_rotation.conjugate()*fallback)*(t-.69);
      squared_curved += (corrected-expected).squaredNorm();
      squared_linear += (baseline-expected).squaredNorm();
    }
    const double rms = std::sqrt(squared_curved/101), baseline_rms = std::sqrt(squared_linear/101);
    std::cout << "acceleration=" << acceleration << " corrected_rmse_m=" << rms
              << " constant_velocity_rmse_m=" << baseline_rms << '\n';
    check(rms < 1e-9 && baseline_rms > .005, "curved deskew failed independent fixed-wall truth");
    check(model.translation_offset(timestamp(.69)).norm() == 0, "deskew moved the scan endpoint");
    motion.accepted(model);
    check(motion.stats().accepted_curved_scans == 1, "accepted diagnostic missing");
  }
}

void constant_motion_and_guarded_fallbacks() {
  MotionTrajectory constant;
  feed(constant, .7, 0);
  const Vector3d fallback(.7,0,0);
  auto model = constant.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Unsynchronized}, fallback, true);
  check(!model.curved(), "invented acceleration on constant-speed trajectory");
  check((model.translation_offset(timestamp(.59)) - Vector3d(-.07,0,0)).norm() < 1e-12,
        "constant-velocity fallback changed");
  MotionTrajectory accelerated;
  feed(accelerated, .2, 1.2);
  model = accelerated.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Unsynchronized}, Vector3d::Zero(), true);
  check(model.decision == MotionTrajectory::Decision::Correction, "large unsupported deskew correction accepted");
  model = accelerated.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Unsynchronized}, fallback, false);
  check(model.decision == MotionTrajectory::Decision::Ineligible, "uncertain pose allowed acceleration");
  model = accelerated.for_scan(timestamp(.59), {timestamp(.80), ClockSource::Unsynchronized}, fallback, true);
  check(model.decision == MotionTrajectory::Decision::Timing, "long extrapolation accepted");
  model = accelerated.for_scan(timestamp(.58), {timestamp(.69), ClockSource::Unsynchronized}, fallback, true);
  check(model.decision == MotionTrajectory::Decision::Timing, "scan preceding latest pose accepted");
  model = accelerated.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Gps}, fallback, true);
  check(model.decision == MotionTrajectory::Decision::Timing, "different clock accepted");
  bool threw = false;
  try { (void)model.translation_offset(timestamp(.70)); } catch (const std::invalid_argument&) { threw = true; }
  check(threw, "out-of-scan point silently extrapolated");
  MotionCompensationConfig disabled; disabled.enabled=false;
  MotionTrajectory off(disabled); feed(off,.2,1.2);
  check(off.for_scan(timestamp(.59), {timestamp(.69), ClockSource::Unsynchronized}, fallback, true).decision ==
        MotionTrajectory::Decision::Disabled, "disabled compensation activated");
}

void bad_history_and_tracking_segments_are_not_interpolated() {
  MotionTrajectory motion; feed(motion,.2,1.2);
  motion.observe(pose(.69, {.42,0,0}, 1), true);
  check(motion.history_size() == 1, "tracking segment jump reused previous history");
  motion.observe(pose(.79, {.45,0,0}, 1), false);
  check(motion.history_size() == 0, "unreliable observation retained acceleration evidence");
  feed(motion,.2,1.2);
  motion.observe(pose(.4, {.2,0,0}), true);
  check(motion.history_size() == 1, "non-increasing timestamp joined history");
  motion.reset(); feed(motion,.2,1.2);
  motion.observe(pose(.95, {.4,0,0}), true);
  check(motion.history_size() == 1, "long gap joined history");
  motion.reset();
  for (size_t i=0;i<7;++i) {
    const double t=double(i)*.1;
    motion.observe(pose(t,{.3*t + (i%2 ? .02 : -.02),0,0}),true);
  }
  const auto jitter = motion.for_scan(timestamp(.6), {timestamp(.7),ClockSource::Unsynchronized}, {.3,0,0}, true);
  check(!jitter.curved(), "position jitter promoted into acceleration");
  auto invalid=pose(.8,{std::numeric_limits<double>::quiet_NaN(),0,0});
  check(!motion.observe(invalid,true) && motion.history_size()==0, "nonfinite pose accepted");
}

atlas::imu::ImuSample imu_sample(uint64_t time, const Vector3d& gyro, const Vector3d& accel={0,0,9.80665}) {
  atlas::imu::ImuSample s; s.timestamp={time,ClockSource::Unsynchronized};
  s.gyro_x_rad_s=float(gyro.x()); s.gyro_y_rad_s=float(gyro.y()); s.gyro_z_rad_s=float(gyro.z());
  s.accel_x_m_s2=float(accel.x()); s.accel_y_m_s2=float(accel.y()); s.accel_z_m_s2=float(accel.z());
  return s;
}
void recent_stationarity_requires_bias_corrected_covered_data() {
  atlas::slam::VoxelSlamConfig config;
  atlas::slam::ImuTracker tracker(config);
  const Vector3d bias(.0296,-.0117,.0168);
  check(!tracker.stationary_now(timestamp(0)), "uninitialized IMU called stationary");
  for (size_t i=0;i<=200;++i) tracker.add(imu_sample(timestamp(double(i)*.005),bias));
  check(tracker.ready() && tracker.stationary_now(timestamp(1.0)), "biased stationary IMU rejected");
  check((tracker.gyro_bias_rad_s()-bias).norm()<1e-7, "gyro bias diagnostic incorrect");
  for (size_t i=201;i<=300;++i)
    tracker.add(imu_sample(timestamp(double(i)*.005),bias+Vector3d(0,0,.08)));
  check(!tracker.stationary_now(timestamp(1.5)), "real rotation called stationary");
  for (size_t i=301;i<=410;++i) tracker.add(imu_sample(timestamp(double(i)*.005),bias));
  check(tracker.stationary_now(timestamp(2.05)), "stable covered window did not recover");
  tracker.add(imu_sample(timestamp(2.2),bias));
  check(!tracker.stationary_now(timestamp(2.2)), "missing IMU interval called stationary");
  check(!tracker.stationary_now(timestamp(2.3)), "future uncovered interval called stationary");
  for (size_t i=441;i<=550;++i)
    tracker.add(imu_sample(timestamp(double(i)*.005),bias,{0,(i%2 ? .5 : -.5),9.80665}));
  check(!tracker.stationary_now(timestamp(2.75)), "acceleration vibration called stationary");
}
}

int main() {
  try {
    accelerated_and_braking_scans_align_fixed_walls();
    constant_motion_and_guarded_fallbacks();
    bad_history_and_tracking_segments_are_not_interpolated();
    recent_stationarity_requires_bias_corrected_covered_data();
    std::cout << "Deskew motion tests passed\n";
    return 0;
  } catch(const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
