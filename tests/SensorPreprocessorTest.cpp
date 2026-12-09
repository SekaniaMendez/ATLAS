#include <atlas/preprocessing/SensorPreprocessor.hpp>
#include <atlas/sensors/ISensorDataSink.hpp>
#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace {

class CapturingSink final : public atlas::sensors::ISensorDataSink {
 public:
  void on_lidar_frame(const atlas::sensors::LidarFrame& frame) override { last_frame = frame; }
  void on_imu_sample(const atlas::imu::ImuSample& sample) override {
    last_imu = sample;
    ++imu_samples;
  }
  void on_sensor_warning(const atlas::sensors::SensorWarning& warning) override {
    warnings.push_back(warning);
  }

  atlas::sensors::LidarFrame last_frame;
  atlas::imu::ImuSample last_imu;
  size_t imu_samples = 0;
  std::vector<atlas::sensors::SensorWarning> warnings;
};

void assert_imu_unchanged(const atlas::imu::ImuSample& actual,
                          const atlas::imu::ImuSample& expected) {
  assert(actual.sensor_id == expected.sensor_id);
  assert(actual.timestamp.nanoseconds == expected.timestamp.nanoseconds);
  assert(actual.timestamp.source == expected.timestamp.source);
  assert(actual.gyro_x_rad_s == expected.gyro_x_rad_s);
  assert(actual.gyro_y_rad_s == expected.gyro_y_rad_s);
  assert(actual.gyro_z_rad_s == expected.gyro_z_rad_s);
  assert(actual.accel_x_m_s2 == expected.accel_x_m_s2);
  assert(actual.accel_y_m_s2 == expected.accel_y_m_s2);
  assert(actual.accel_z_m_s2 == expected.accel_z_m_s2);
}

void check_resting_noise_and_gentle_motion() {
  atlas::sensors::SensorDataBus output;
  auto sink = std::make_shared<CapturingSink>();
  const auto subscription = output.subscribe(sink);
  atlas::preprocessing::SensorPreprocessor preprocessor(
      output, {.warning_cooldown = std::chrono::milliseconds{0}});
  atlas::imu::ImuSample sample;
  sample.sensor_id = 42;
  sample.timestamp = {1'000'000'000ULL, atlas::timesync::ClockSource::Unsynchronized};
  // At 200 Hz this ~0.29 m/s² vector noise produces raw jerk over 100 m/s³.
  // It must not be presented as repeated abrupt motion while at rest.
  for (int i = 0; i < 2000; ++i) {
    const float sign = i % 2 == 0 ? 1.0F : -1.0F;
    sample.accel_x_m_s2 = sign * 0.17F;
    sample.accel_y_m_s2 = sign * 0.16F;
    sample.accel_z_m_s2 = 9.81F + sign * 0.17F;
    sample.gyro_x_rad_s = 0.02F + sign * 0.003F;
    sample.gyro_y_rad_s = -0.01F + sign * 0.003F;
    sample.gyro_z_rad_s = 0.005F + sign * 0.003F;
    preprocessor.on_imu_sample(sample);
    assert_imu_unchanged(sink->last_imu, sample);
    sample.timestamp.nanoseconds += 5'000'000;
  }
  assert(sink->warnings.empty());
  // A smooth acceleration change remains below the advisory jerk threshold.
  for (int i = 0; i < 400; ++i) {
    sample.accel_x_m_s2 = static_cast<float>(i) * 0.01F;
    preprocessor.on_imu_sample(sample);
    sample.timestamp.nanoseconds += 5'000'000;
  }
  assert(sink->warnings.empty());
  assert(sink->imu_samples == 2400);
  output.unsubscribe(subscription);
}

void check_brief_spike_and_sensor_isolation() {
  atlas::sensors::SensorDataBus output;
  auto sink = std::make_shared<CapturingSink>();
  const auto subscription = output.subscribe(sink);
  atlas::preprocessing::SensorPreprocessor preprocessor(
      output, {.warning_cooldown = std::chrono::milliseconds{0}});
  atlas::imu::ImuSample first, second;
  first.sensor_id = 1;
  second.sensor_id = 2;
  first.accel_z_m_s2 = 9.81F;
  second.accel_x_m_s2 = 9.81F;
  for (int i = 0; i < 100; ++i) {
    first.timestamp.nanoseconds = second.timestamp.nanoseconds =
        1'000'000'000ULL + static_cast<uint64_t>(i) * 5'000'000;
    // One sample can exceed the smoothed threshold, but it is not sustained.
    first.accel_x_m_s2 = i == 50 ? 1.8F : 0.0F;
    preprocessor.on_imu_sample(first);
    preprocessor.on_imu_sample(second);
  }
  assert(sink->warnings.empty());
  for (int i = 1; i <= 20; ++i) {
    first.timestamp.nanoseconds += 5'000'000;
    second.timestamp.nanoseconds = first.timestamp.nanoseconds;
    first.accel_x_m_s2 = static_cast<float>(i);
    preprocessor.on_imu_sample(first);
    preprocessor.on_imu_sample(second);
  }
  assert(!sink->warnings.empty());
  for (const auto& warning : sink->warnings) {
    assert(warning.sensor_id == first.sensor_id);
    assert(warning.code == atlas::sensors::SensorWarningCode::AbruptAcceleration);
    assert(warning.measured_value > warning.threshold);
  }
  output.unsubscribe(subscription);
}

void check_acceleration_history_resets() {
  for (int discontinuity = 0; discontinuity < 5; ++discontinuity) {
    atlas::sensors::SensorDataBus output;
    auto sink = std::make_shared<CapturingSink>();
    const auto subscription = output.subscribe(sink);
    atlas::preprocessing::SensorPreprocessor preprocessor(
        output, {.warning_cooldown = std::chrono::milliseconds{0}});
    atlas::imu::ImuSample sample;
    sample.sensor_id = 7;
    sample.timestamp = {1'000'000'000ULL, atlas::timesync::ClockSource::Unsynchronized};
    sample.accel_z_m_s2 = 9.81F;
    for (int i = 0; i < 50; ++i) {
      preprocessor.on_imu_sample(sample);
      sample.timestamp.nanoseconds += 5'000'000;
    }
    switch (discontinuity) {
      case 0: sample.timestamp.nanoseconds += 200'000'000; break;  // gap
      case 1: sample.timestamp.nanoseconds -= 5'000'000; break;    // duplicate
      case 2: sample.timestamp.nanoseconds -= 50'000'000; break;   // rollback
      case 3: sample.timestamp.source = atlas::timesync::ClockSource::Ptp; break;
      case 4:
        sample.accel_x_m_s2 = std::numeric_limits<float>::quiet_NaN();
        preprocessor.on_imu_sample(sample);
        assert(std::isnan(sink->last_imu.accel_x_m_s2));
        sample.timestamp.nanoseconds += 5'000'000;
        break;
    }
    // A changed reading after a discontinuity must seed a fresh history.
    sample.accel_x_m_s2 = 10.0F;
    for (int i = 0; i < 100; ++i) {
      preprocessor.on_imu_sample(sample);
      assert_imu_unchanged(sink->last_imu, sample);
      sample.timestamp.nanoseconds += 5'000'000;
    }
    assert(sink->warnings.empty());
    // Resetting history must not permanently disable subsequent detection.
    for (int i = 1; i <= 20; ++i) {
      sample.accel_x_m_s2 = 10.0F + static_cast<float>(i);
      preprocessor.on_imu_sample(sample);
      sample.timestamp.nanoseconds += 5'000'000;
    }
    assert(!sink->warnings.empty());
    output.unsubscribe(subscription);
  }
}

void check_mid360_tag_filter() {
  using atlas::sensors::LidarFrame;
  atlas::sensors::SensorDataBus output;
  auto sink = std::make_shared<CapturingSink>();
  const auto subscription = output.subscribe(sink);
  atlas::preprocessing::SensorPreprocessor filtered(
      output, {.filter_mid360_low_confidence_tags = true});

  LidarFrame frame;
  frame.sensor_id = 42;
  frame.packet_sequence = 123;
  frame.frame_index = 7;
  frame.timestamp = {123456789, atlas::timesync::ClockSource::Unsynchronized};
  frame.duration_ns = 1000;
  // Normal, medium confidence (each field and combined), reserved field values,
  // and reserved high bits must survive. Do not use `tag == 0` as the filter.
  const std::vector<uint8_t> retained{0x00, 0x01, 0x04, 0x10, 0x15,
                                      0x03, 0x0c, 0x30, 0x3f, 0x40, 0x80, 0xc0};
  // Low confidence in each field, mixed with medium/reserved fields and high bits.
  const std::vector<uint8_t> rejected{0x02, 0x08, 0x20, 0x16, 0x19,
                                      0x25, 0x2a, 0xc2, 0xc8, 0xe0, 0x3e};
  for (auto tag : retained)
    frame.points.push_back({.x_m = 1.0F, .offset_ns = 900, .reflectivity = 81, .tag = tag});
  for (auto tag : rejected)
    frame.points.push_back({.x_m = 1.0F, .tag = tag});
  // Range/invalid-coordinate rejection takes precedence; no double counting.
  frame.points.push_back({.x_m = 0.849F, .tag = 0x02});
  frame.points.push_back({.x_m = std::numeric_limits<float>::quiet_NaN(), .tag = 0x08});
  filtered.on_lidar_frame(frame);
  const auto& result = sink->last_frame;
  assert(result.points.size() == retained.size());
  assert(result.sensor_id == frame.sensor_id && result.packet_sequence == frame.packet_sequence);
  assert(result.frame_index == frame.frame_index && result.duration_ns == frame.duration_ns);
  assert(result.timestamp.nanoseconds == frame.timestamp.nanoseconds &&
         result.timestamp.source == frame.timestamp.source);
  for (size_t i = 0; i < retained.size(); ++i) {
    assert(result.points[i].tag == retained[i]);
    assert(result.points[i].x_m == 1.0F && result.points[i].offset_ns == 900);
    assert(result.points[i].reflectivity == 81);
  }
  const auto stats = filtered.stats();
  assert(stats.lidar_points_received == frame.points.size());
  assert(stats.lidar_points_rejected == rejected.size() + 2);
  assert(stats.lidar_points_rejected_by_tag == rejected.size());
  assert(frame.points.size() == retained.size() + rejected.size() + 2);

  // Generic sources, including non-Livox tags, preserve the previous behavior.
  atlas::preprocessing::SensorPreprocessor unfiltered(output);
  unfiltered.on_lidar_frame(frame);
  assert(sink->last_frame.points.size() == retained.size() + rejected.size());
  assert(unfiltered.stats().lidar_points_rejected_by_tag == 0);
  assert(unfiltered.stats().lidar_points_rejected == 2);

  frame.points = {{.x_m = 2.0F, .tag = 0x02}};
  filtered.on_lidar_frame(frame);
  assert(sink->last_frame.points.empty());
  assert(sink->last_frame.duration_ns == frame.duration_ns);
  assert(filtered.stats().lidar_points_rejected_by_tag == rejected.size() + 1);
  frame.points.clear();
  filtered.on_lidar_frame(frame);
  assert(sink->last_frame.points.empty());
  assert(filtered.stats().lidar_points_rejected_by_tag == rejected.size() + 1);
  output.unsubscribe(subscription);
}

}  // namespace

int main() {
  check_mid360_tag_filter();
  check_resting_noise_and_gentle_motion();
  check_brief_spike_and_sensor_isolation();
  check_acceleration_history_resets();
  atlas::sensors::SensorDataBus output;
  auto sink = std::make_shared<CapturingSink>();
  const auto subscription = output.subscribe(sink);

  atlas::preprocessing::SensorPreprocessor preprocessor(
      output, {
                  .abrupt_jerk_threshold_m_s3 = 50.0F,
                  .abrupt_angular_speed_threshold_rad_s = 1.0F,
                  .excessive_speed_threshold_m_s = 2.5F,
                  .warning_cooldown = std::chrono::milliseconds{0},
              });

  atlas::sensors::LidarFrame frame;
  frame.points = {
      {.x_m = 0.849F},
      {.x_m = 0.850F},
      {.x_m = 0.851F},
  };
  preprocessor.on_lidar_frame(frame);
  assert(sink->last_frame.points.size() == 2);
  assert(sink->last_frame.points[0].x_m == 0.850F);
  assert(sink->last_frame.points[1].x_m == 0.851F);
  assert(frame.points.size() == 3 && frame.points[0].x_m == 0.849F);

  atlas::imu::ImuSample first;
  first.sensor_id = 7;
  first.timestamp.nanoseconds = 1'000'000'000ULL;
  first.accel_z_m_s2 = 9.81F;
  for (int i = 0; i <= 40; ++i) {
    preprocessor.on_imu_sample(first);
    first.timestamp.nanoseconds += 5'000'000;
  }
  assert(sink->warnings.empty());

  auto abrupt_acceleration = first;
  const auto ramp_start_ns = abrupt_acceleration.timestamp.nanoseconds;
  size_t ramp_samples = 0;
  for (int i = 1; i <= 20 && sink->warnings.empty(); ++i) {
    abrupt_acceleration.accel_x_m_s2 = static_cast<float>(i);
    preprocessor.on_imu_sample(abrupt_acceleration);
    ++ramp_samples;
    if (i <= 3) assert(sink->warnings.empty());  // not a single-sample trigger
    abrupt_acceleration.timestamp.nanoseconds += 5'000'000;
  }
  assert(sink->warnings.size() == 1);
  assert(sink->warnings.back().code == atlas::sensors::SensorWarningCode::AbruptAcceleration);
  assert(sink->warnings.back().measured_value > 50.0F);
  assert(sink->warnings.back().timestamp.nanoseconds - ramp_start_ns < 100'000'000);

  auto abrupt_rotation = abrupt_acceleration;
  abrupt_rotation.sensor_id = 8;  // independent sensor, without the ongoing linear ramp
  abrupt_rotation.timestamp.nanoseconds += 10'000'000ULL;
  abrupt_rotation.gyro_z_rad_s = 1.5F;
  preprocessor.on_imu_sample(abrupt_rotation);
  assert(sink->warnings.size() == 2);
  assert(sink->warnings.back().code == atlas::sensors::SensorWarningCode::AbruptRotation);
  const size_t expected_imu_samples = 41 + ramp_samples + 1;
  assert(sink->imu_samples == expected_imu_samples);

  preprocessor.observe_estimated_speed(7, abrupt_rotation.timestamp, 2.5F);
  assert(sink->warnings.size() == 2);
  preprocessor.observe_estimated_speed(7, abrupt_rotation.timestamp, 2.6F);
  assert(sink->warnings.size() == 3);
  assert(sink->warnings.back().code == atlas::sensors::SensorWarningCode::ExcessiveSpeed);

  const auto stats = preprocessor.stats();
  assert(stats.lidar_points_received == 3);
  assert(stats.lidar_points_rejected == 1);
  assert(stats.imu_samples_received == expected_imu_samples);
  assert(stats.warnings_published == 3);

  output.unsubscribe(subscription);
  return 0;
}
