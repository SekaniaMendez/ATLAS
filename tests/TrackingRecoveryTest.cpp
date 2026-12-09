#include "StorageTestSupport.hpp"
#include "../apps/slam_demo/SyntheticRoom.hpp"
#include "VoxelRegistration.hpp"
#include "RecoveryMatcher.hpp"
#include "RecoveryReferenceHistory.hpp"
#include <atlas/sensors/SensorDataBus.hpp>
#include <atlas/storage/Capture.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <thread>
#include <tuple>

using namespace atlas;
namespace {
demo::SlamDemoConfig scene() {
  demo::SlamDemoConfig config;
  config.points_per_scan = 3500;
  config.stationary_duration_ns = 100'000'000'000;
  config.velocity_m_s = {0, 0, 0}; config.yaw_rate_rad_s = 0;
  config.motion_during_scan = false;
  return config;
}
slam::VoxelSlamConfig recovery_config(bool imu = false, bool rgb = true) {
  slam::VoxelSlamConfig config;
  config.automatic_recovery_enabled = true;
  config.use_imu = imu;
  config.temporal_canvas.enabled = false;
  if (rgb) {
    auto& preview = config.camera_preview;
    preview.enabled = true; preview.persist_colors_for_export = true;
    preview.clock_uncertainty_ns = 1'000'000;
    preview.lidar_clock = timesync::ClockSource::Unsynchronized;
    preview.valid_for_ns = 900'000'000'000;
    preview.expected_rotation = {1,0,0,0,1,0,0,0,1};
  }
  return config;
}
sensors::CameraRgbFrame image(const sensors::LidarFrame& scan) {
  sensors::CameraRgbFrame result;
  result.timestamp_ns = scan.timestamp.nanoseconds + scan.duration_ns;
  result.width = result.height = 8; result.intrinsics = {4,4,4,4};
  result.camera_from_lidar_rotation = {1,0,0,0,1,0,0,0,1};
  result.lens_matches_calibration = result.tracking_normal = true;
  result.rgb.resize(8 * 8 * 3);
  for (size_t i = 0; i < result.rgb.size(); i += 3) {
    result.rgb[i] = 180; result.rgb[i + 1] = 40; result.rgb[i + 2] = 90;
  }
  return result;
}
void feed(slam::VoxelSlamEngine& engine, sensors::LidarFrame frame, bool rgb = true) {
  if (rgb) REQUIRE(engine.submit_camera_image(image(frame)));
  engine.on_lidar_frame(frame); engine.wait_until_idle();
}
sensors::LidarFrame shifted(const demo::SyntheticRoom& room, size_t index, double x) {
  auto result = room.frame(index);
  // An independently specified sensor translation, not an estimator-derived pose.
  for (auto& point : result.points) point.x_m -= static_cast<float>(x);
  return result;
}
sensors::LidarFrame yawed(const demo::SyntheticRoom& room, size_t index, double yaw) {
  auto result = room.frame(index);
  // Rotate independently generated world surfaces into the sensor frame.
  // The fixture is stationary throughout each scan after turning in the gap.
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (auto& point : result.points) {
    const double x = point.x_m, y = point.y_m;
    point.x_m = static_cast<float>(c * x + s * y);
    point.y_m = static_cast<float>(-s * x + c * y);
  }
  return result;
}
using PointValue = std::tuple<double,double,double,uint8_t,bool,std::array<uint8_t,3>>;
std::vector<PointValue> canonical(std::vector<slam::MapPoint> points) {
  std::vector<PointValue> values;
  for (const auto& p : points) values.emplace_back(p.x_m,p.y_m,p.z_m,p.reflectivity,p.has_color,p.rgb);
  std::sort(values.begin(), values.end()); return values;
}
struct Frozen {
  std::vector<PointValue> geometry, rgb;
  size_t trajectory_count;
  uint64_t accepted, archive_count, timestamp;
};
Frozen freeze(const slam::VoxelSlamEngine& engine) {
  const auto stats = engine.stats();
  return {canonical(engine.map_points(1'000'000)), canonical(engine.preview_map_points(1'000'000)),
          engine.trajectory().size(), stats.scans_accepted, stats.preview_export_colored_voxels,
          engine.latest_pose()->timestamp.nanoseconds};
}
void unchanged(const slam::VoxelSlamEngine& engine, const Frozen& before, bool compare_display = true) {
  REQUIRE(canonical(engine.map_points(1'000'000)) == before.geometry);
  if (compare_display) REQUIRE(canonical(engine.preview_map_points(1'000'000)) == before.rgb);
  REQUIRE(engine.trajectory().size() == before.trajectory_count);
  REQUIRE(engine.stats().scans_accepted == before.accepted);
  REQUIRE(engine.stats().preview_export_colored_voxels == before.archive_count);
  REQUIRE(engine.latest_pose()->timestamp.nanoseconds == before.timestamp);
}
void seed(slam::VoxelSlamEngine& engine, const demo::SyntheticRoom& room, bool rgb = true, size_t count = 8) {
  for (size_t i = 0; i < count; ++i) feed(engine, room.frame(i), rgb);
  REQUIRE(!engine.stats().fatal_error && engine.stats().scans_accepted >= 6);
  REQUIRE(engine.stats().map_voxels > 1000);
  if (rgb) REQUIRE(engine.stats().preview_export_colored_voxels > 0);
}
sensors::LidarFrame wall(const demo::SyntheticRoom& room, size_t index) {
  auto frame = room.frame(index); frame.points.clear();
  for (int y = -35; y <= 35; ++y) for (int z = -20; z <= 20; ++z)
    frame.points.push_back({.x_m = 6, .y_m = float(y) * .05F, .z_m = float(z) * .05F,
                            .offset_ns = static_cast<uint32_t>(frame.points.size() * 30'000), .reflectivity = 100});
  return frame;
}
void iteration_retry_keeps_observable_motion_tracking() {
  auto simulation = scene();
  simulation.range_noise_stddev_m = 0;
  demo::SyntheticRoom room(simulation);
  auto observation = [&](size_t index, float displacement) {
    auto frame = room.frame(index);
    frame.points.clear();
    // Three separated, independently specified perpendicular faces. Avoid
    // mixed neighborhoods at room/box edges so the stationary seed is exact.
    for (int y = -15; y <= 15; ++y) for (int z = -10; z <= 10; ++z)
      frame.points.push_back({.x_m = 6.0F - displacement, .y_m = y * .1F, .z_m = z * .1F});
    for (int x = -20; x <= 20; ++x) for (int z = -10; z <= 10; ++z)
      frame.points.push_back({.x_m = x * .1F - displacement, .y_m = 4, .z_m = z * .1F});
    for (int x = -20; x <= 20; ++x) for (int y = -15; y <= 15; ++y)
      frame.points.push_back({.x_m = x * .1F - displacement, .y_m = y * .1F, .z_m = 2.2F});
    for (size_t i = 0; i < frame.points.size(); ++i)
      frame.points[i].offset_ns = static_cast<uint32_t>(i * uint64_t(frame.duration_ns - 1) /
                                                       (frame.points.size() - 1));
    return frame;
  };
  for (bool retry_enabled : {false, true}) {
    auto config = recovery_config(false, false);
    config.automatic_recovery_enabled = retry_enabled;
    config.registration.max_iterations = 1;
    slam::VoxelSlamEngine engine(config);
    feed(engine, observation(0, 0), false);
    if (engine.stats().scans_accepted != 1)
      std::cerr << "Retry seed diagnostic: " << engine.stats().message << '\n';
    REQUIRE(engine.stats().scans_accepted == 1 && engine.stats().state == slam::TrackingState::Tracking);
    const auto before = freeze(engine);
    // A valid 12 cm translation at 1.2 m/s needs an update followed by a
    // convergence check. One iteration alone cannot complete that solve.
    feed(engine, observation(1, .12F), false);
    REQUIRE(!engine.stats().fatal_error);
    if (!retry_enabled) {
      REQUIRE(engine.stats().state == slam::TrackingState::Lost);
      REQUIRE(engine.stats().message.find("did not converge") != std::string::npos);
      unchanged(engine, before);
      // Once the next timestamp is outside the prediction horizon and recovery
      // is disabled, a live session cannot repair this gap by waiting longer.
      feed(engine, observation(60, .12F), false);
      REQUIRE(engine.stats().fatal_error);
      REQUIRE(engine.stats().message.find("Tracking gap too large") != std::string::npos);
      REQUIRE(engine.stats().message.find("did not converge") != std::string::npos);
      unchanged(engine, before);
    } else {
      REQUIRE(engine.stats().state == slam::TrackingState::Tracking);
      REQUIRE(engine.stats().scans_accepted == before.accepted + 1);
      REQUIRE(!engine.stats().recovery_active && engine.stats().recovery_attempts == 0);
      REQUIRE(engine.stats().recovery_successes == 0 && engine.tracking_gaps().empty());
      const auto pose = engine.latest_pose();
      REQUIRE(pose && pose->segment_id == 0 && std::abs(pose->x_m - .12) < .02);
      REQUIRE(std::abs(pose->y_m) < .02 && std::abs(pose->z_m) < .02);
      const auto after_motion = freeze(engine);
      feed(engine, wall(room, 2), false);
      REQUIRE(engine.stats().state == slam::TrackingState::Lost);
      REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
      REQUIRE(engine.stats().recovery_successes == 0);
      unchanged(engine, after_motion);
    }
    engine.finish();
  }
  std::cout << "PASS extra solve iterations preserve tracking for observable motion without accepting a degenerate wall\n";
}
void recovery_residual_limit_keeps_the_stricter_user_setting() {
  auto surfaces = [](float residual) {
    std::vector<sensors::LidarPoint> points;
    // Balanced normal-direction perturbations on three separated planes
    // retain six-axis observability but cannot be removed by one rigid pose.
    for (int y = -15; y <= 15; ++y) for (int z = -10; z <= 10; ++z) {
      const float sign = (y + z) % 2 == 0 ? 1.0F : -1.0F;
      points.push_back({.x_m = 6.0F + sign * residual, .y_m = y * .1F, .z_m = z * .1F});
    }
    for (int x = -20; x <= 20; ++x) for (int z = -10; z <= 10; ++z) {
      const float sign = (x + z) % 2 == 0 ? 1.0F : -1.0F;
      points.push_back({.x_m = x * .1F, .y_m = 4.0F + sign * residual, .z_m = z * .1F});
    }
    for (int x = -20; x <= 20; ++x) for (int y = -15; y <= 15; ++y) {
      const float sign = (x + y) % 2 == 0 ? 1.0F : -1.0F;
      points.push_back({.x_m = x * .1F, .y_m = y * .1F, .z_m = 2.2F + sign * residual});
    }
    return points;
  };
  auto config = recovery_config(false, false);
  slam::SparseVoxelMap reference(config.matching_map);
  for (const auto& point : surfaces(0))
    reference.insert({.x_m = point.x_m, .y_m = point.y_m, .z_m = point.z_m});
  slam::PoseEstimate anchor;
  anchor.timestamp = {1'000'000'000, timesync::ClockSource::Unsynchronized};
  const timesync::SensorTimestamp query_time{2'000'000'000, timesync::ClockSource::Unsynchronized};
  const auto within_limit = surfaces(.03F), outside_limit = surfaces(.06F);
  // Establish that the high-residual view passes the normal registration
  // policy: recovery must reject it specifically at its tighter residual gate.
  slam::VoxelRegistration normal(config.registration);
  const auto ordinary = normal.align(outside_limit, anchor, reference);
  REQUIRE(ordinary.accepted && ordinary.rmse_m > .05 && ordinary.rmse_m < .07);
  REQUIRE(ordinary.correspondences >= .5 * double(ordinary.query_count));
  slam::RecoveryMatcher recovery(reference, anchor, config);
  REQUIRE(recovery.ready());
  const auto accepted = recovery.match(within_limit, query_time);
  REQUIRE(accepted.accepted && accepted.registration.rmse_m > .025 && accepted.registration.rmse_m < .04);
  const auto rejected = recovery.match(outside_limit, query_time);
  REQUIRE(!rejected.accepted && rejected.reason.find("gate=rmse") != std::string::npos);
  config.registration.max_rmse_m = .02;
  slam::RecoveryMatcher stricter(reference, anchor, config);
  REQUIRE(stricter.ready());
  REQUIRE(!stricter.match(within_limit, query_time).accepted);
  std::cout << "PASS recovery accepts 3 cm residual, rejects 6 cm, and preserves a stricter user residual limit\n";
}
void coarse_sampling_must_not_veto_strict_full_refinement() {
  auto config=recovery_config(false,false);
  std::vector<sensors::LidarPoint> world;
  for(int y=-15;y<=15;++y)for(int z=-10;z<=10;++z)
    world.push_back({.x_m=6,.y_m=y*.1F,.z_m=z*.1F});
  const size_t first_face_end=world.size();
  for(int x=-20;x<=20;++x)for(int z=-10;z<=10;++z)
    world.push_back({.x_m=x*.1F,.y_m=4,.z_m=z*.1F});
  const size_t second_face_end=world.size();
  for(int x=-20;x<=20;++x)for(int y=-15;y<=15;++y)
    world.push_back({.x_m=x*.1F,.y_m=y*.1F,.z_m=2.2F});
  slam::SparseVoxelMap stable(config.canvas), reference(config.matching_map);
  for(const auto& p:world)stable.insert({.x_m=p.x_m,.y_m=p.y_m,.z_m=p.z_m});
  // Match the frozen recovery reference's measured representatives and order.
  for(const auto& [key,block]:stable.blocks())for(const auto& cell:block.voxels)
    if(!cell.samples.empty())reference.insert(cell.samples.back());
  auto query=world;
  const auto perturb=[&](size_t index,float delta) {
    if(index<first_face_end)query[index].x_m+=delta;
    else if(index<second_face_end)query[index].y_m+=delta;
    else query[index].z_m+=delta;
  };
  // The 1200-query subsample happens to contain every noisy return. The full
  // 2500-query view includes the intervening clean returns as fresh evidence.
  for(size_t i=0;i<1200;++i) {
    const size_t index=static_cast<size_t>((static_cast<long double>(i)*query.size())/1200);
    perturb(index,i%2?.055F:-.055F);
  }
  slam::PoseEstimate anchor;
  anchor.timestamp={1'000'000'000,timesync::ClockSource::Unsynchronized};
  auto coarse_config=config.registration;coarse_config.max_query_points=1200;
  const auto coarse=slam::VoxelRegistration(coarse_config).align(query,anchor,reference);
  REQUIRE(coarse.accepted && coarse.query_count==1200);
  REQUIRE(coarse.rmse_m>.04 && coarse.rmse_m<.06);
  const auto full=slam::VoxelRegistration(config.registration).align(query,coarse.pose,reference);
  REQUIRE(full.accepted && full.query_count==2500 && full.rmse_m<.04);
  slam::RecoveryMatcher recovery(stable,anchor,config);
  const auto revision=stable.revision();
  const timesync::SensorTimestamp time{2'000'000'000,timesync::ClockSource::Unsynchronized};
  const auto result=recovery.match(query,time);
  REQUIRE(result.accepted && !result.ambiguous);
  REQUIRE(result.registration.query_count==2500 && result.registration.rmse_m<.04);
  REQUIRE(result.registration.correspondences>=.5*double(result.registration.query_count));
  REQUIRE(result.registration.condition_number<=10'000);
  REQUIRE(std::hypot(result.registration.pose.x_m,result.registration.pose.y_m)<.04);
  REQUIRE(std::abs(result.registration.pose.z_m)<.01);
  // A proposal inside the 6 cm coarse limit still cannot authorize 5.5 cm
  // residual on the complete view. The final 4 cm acceptance limit is intact.
  query=world;
  for(size_t i=0;i<query.size();++i)perturb(i,i%2?.055F:-.055F);
  const auto rejected=recovery.match(query,time);
  REQUIRE(!rejected.accepted && rejected.reason.find("gate=rmse")!=std::string::npos);
  REQUIRE(stable.revision()==revision);
  std::cout<<"PASS coarse sampling proposes a full-resolution check; only the strict complete view may authorize recovery\n";
}
void partly_visible_map_requires_independent_spatial_support() {
  const auto config=recovery_config(false,false);
  slam::SparseVoxelMap reference(config.matching_map);
  std::vector<sensors::LidarPoint> returns;
  for(int i=-16;i<=16;++i)for(int j=-16;j<=16;++j) {
    const float u=i*.12F,v=j*.12F;
    for(auto p:std::array<sensors::LidarPoint,3>{{{.x_m=4,.y_m=u,.z_m=v},
        {.x_m=u,.y_m=5,.z_m=v},{.x_m=u,.y_m=v,.z_m=-2}}}) {
      reference.insert({.x_m=p.x_m,.y_m=p.y_m,.z_m=p.z_m});
      p.x_m-=.08F;
      returns.push_back(p);
    }
  }
  slam::PoseEstimate anchor;
  anchor.timestamp={1'000'000'000,timesync::ClockSource::Unsynchronized};
  const timesync::SensorTimestamp time{2'000'000'000,timesync::ClockSource::Unsynchronized};
  slam::RecoveryMatcher matcher(reference,anchor,config);
  const auto make_view=[&](bool both_sets) {
    std::vector<sensors::LidarPoint> points;
    uint32_t rng=1234;
    const auto far_point=[&] {
      rng=rng*1664525U+1013904223U;
      const auto axis=[&](unsigned shift){return 10.F+float((rng>>shift)&255U)*.025F;};
      return sensors::LidarPoint{.x_m=axis(0),.y_m=axis(8),.z_m=axis(16)};
    };
    for(size_t i=0;i<returns.size();++i) {
      const auto& p=returns[i];
      const slam::VoxelKey cell{int32_t(std::floor(p.x_m/.25F)),int32_t(std::floor(p.y_m/.25F)),
                                int32_t(std::floor(p.z_m/.25F))};
      if(both_sets) {
        points.push_back(p);
        points.push_back(far_point());
        if(i%5==0)points.push_back(far_point());
      } else {
        if(slam::VoxelKeyHash{}(cell)%2==0)points.push_back(p);
        else points.push_back(far_point());
        if(i%5==0)points.push_back(far_point());
      }
    }
    return points;
  };
  const auto measured=matcher.match(make_view(true),time);
  REQUIRE(measured.accepted && !measured.ambiguous);
  REQUIRE(measured.reason=="unique_local_alignment_validated_on_independent_patches");
  REQUIRE(std::abs(measured.registration.pose.x_m-.08)<.01);
  const auto rejected=matcher.match(make_view(false),time);
  REQUIRE(!rejected.accepted && rejected.reason.find("partial_view_gate=")!=std::string::npos);
}
void retained_recovery_hypothesis_requires_fresh_geometry() {
  auto config=recovery_config(false,false);
  std::vector<sensors::LidarPoint> world;
  // Three independently specified faces constrain all six pose axes. A
  // diagonal translation leaves each old axis-only seed short of one face;
  // a previous validated local pose supplies a useful basin, not new data.
  for(int y=-15;y<=15;++y)for(int z=-10;z<=10;++z)
    world.push_back({.x_m=6,.y_m=y*.1F,.z_m=z*.1F});
  for(int x=-20;x<=20;++x)for(int z=-10;z<=10;++z)
    world.push_back({.x_m=x*.1F,.y_m=4,.z_m=z*.1F});
  for(int x=-20;x<=20;++x)for(int y=-15;y<=15;++y)
    world.push_back({.x_m=x*.1F,.y_m=y*.1F,.z_m=2.2F});
  slam::SparseVoxelMap reference(config.matching_map);
  for(const auto& p:world)reference.insert({.x_m=p.x_m,.y_m=p.y_m,.z_m=p.z_m});
  const auto revision=reference.revision();
  slam::PoseEstimate anchor;
  anchor.timestamp={1'000'000'000,timesync::ClockSource::Unsynchronized};
  anchor.segment_id=7;
  slam::RecoveryMatcher recovery(reference,anchor,config);
  REQUIRE(recovery.ready());
  auto query=world;
  for(auto& p:query){p.x_m-=.55F;p.y_m-=.55F;}
  const timesync::SensorTimestamp time{3'000'000'000,timesync::ClockSource::Unsynchronized};
  const auto unseeded=recovery.match(query,time);
  REQUIRE(!unseeded.accepted);
  auto retained=anchor;
  retained.x_m=retained.y_m=.50;
  retained.timestamp.nanoseconds=2'000'000'000;
  const auto matched=recovery.match(query,time,std::nullopt,retained);
  if(!matched.accepted)std::cerr<<"Retained hypothesis: "<<matched.reason<<'\n';
  REQUIRE(matched.accepted && !matched.ambiguous);
  REQUIRE(std::abs(matched.registration.pose.x_m-.55)<.01);
  REQUIRE(std::abs(matched.registration.pose.y_m-.55)<.01);
  REQUIRE(std::abs(matched.registration.pose.z_m)<.01);
  REQUIRE(matched.registration.correspondences>=.5*double(matched.registration.query_count));
  REQUIRE(matched.registration.rmse_m<.01);
  REQUIRE(matched.registration.pose.timestamp.nanoseconds==time.nanoseconds);
  for(int invalid=0;invalid<7;++invalid) {
    auto bad=retained;
    auto query_time=time;
    if(invalid==0)query_time.nanoseconds=5'000'000'001; // stale (>2.5 s)
    if(invalid==1)bad.timestamp.source=timesync::ClockSource::Gps;
    if(invalid==2)bad.timestamp=time; // current/future is not a previous match
    if(invalid==3)bad.timestamp=anchor.timestamp;
    if(invalid==4)++bad.segment_id;
    if(invalid==5)bad.x_m=std::numeric_limits<double>::quiet_NaN();
    if(invalid==6)bad.x_m=2; // cannot move the 1 m anchor bound
    const auto rejected=recovery.match(query,query_time,std::nullopt,bad);
    REQUIRE(!rejected.accepted);
    REQUIRE(rejected.registration.correspondences==unseeded.registration.correspondences);
  }
  // A cached good location cannot turn an unobservable new wall into a match.
  query.resize(31*21);
  const auto wall_only=recovery.match(query,time,std::nullopt,retained);
  REQUIRE(!wall_only.accepted);
  REQUIRE(reference.revision()==revision);
  std::cout<<"PASS fresh retained pose seeds measured recovery; stale/wrong-clock/segment/invalid hints and a lone wall cannot authorize it\n";
}
void historical_references_are_bounded_frozen_and_local() {
  auto config=recovery_config(false,false);
  slam::SparseVoxelMap stable(config.matching_map);
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y)
    stable.insert({.x_m=x*.2+.03,.y_m=y*.2+.03,.z_m=.03,
                   .rgb={20,30,40},.has_color=true,.color_timestamp_ns=1});
  stable.insert({.x_m=30,.y_m=30,.z_m=0});
  slam::PoseEstimate pose;
  pose.state=slam::TrackingState::Tracking;
  pose.timestamp={1'000'000'000,timesync::ClockSource::Unsynchronized};
  slam::RecoveryReferenceHistory history;
  const auto revision=stable.revision();
  REQUIRE(history.record(stable,pose,config));
  REQUIRE(stable.revision()==revision && history.size()==1);
  const auto first=canonical(history.snapshots().front().points);
  REQUIRE(first.size()>=config.minimum_scan_points);
  for(const auto& p:history.snapshots().front().points) {
    REQUIRE(std::hypot(p.x_m,p.y_m)<=slam::RecoveryReferenceHistory::kRadiusM);
    REQUIRE(!p.has_color && p.color_timestamp_ns==0);
  }
  pose.timestamp.nanoseconds=3'000'000'000;pose.x_m=2;
  REQUIRE(!history.record(stable,pose,config)); // interval too short
  pose.timestamp.nanoseconds=6'000'000'000;pose.x_m=.5;
  REQUIRE(!history.record(stable,pose,config)); // neither distance nor age
  pose.x_m=1.1;
  REQUIRE(history.record(stable,pose,config) && history.size()==2);
  pose.timestamp.nanoseconds=11'000'000'000;
  REQUIRE(!history.record(stable,pose,config));
  pose.timestamp.nanoseconds=16'000'000'000;
  REQUIRE(history.record(stable,pose,config) && history.size()==2);
  REQUIRE(history.snapshots().front().pose.timestamp.nanoseconds==6'000'000'000);
  REQUIRE(history.snapshots().back().pose.timestamp.nanoseconds==16'000'000'000);
  stable.clear();
  REQUIRE(canonical(history.snapshots().front().points)==first);
  pose.timestamp.nanoseconds=26'000'000'000;
  REQUIRE(!history.record(stable,pose,config) && history.size()==2);
  auto local=history.make_matchers(pose,config);
  REQUIRE(local.size()==2 && local[0]->ready() && local[1]->ready());
  auto wrong=pose;wrong.timestamp.source=timesync::ClockSource::Gps;
  REQUIRE(history.make_matchers(wrong,config).empty());
  wrong=pose;wrong.timestamp.nanoseconds=5'000'000'000;
  REQUIRE(history.make_matchers(wrong,config).empty());
  wrong=pose;wrong.x_m=40;
  REQUIRE(history.make_matchers(wrong,config).empty());
  wrong=pose;wrong.state=slam::TrackingState::Lost;
  REQUIRE(!history.record(stable,wrong,config));
  auto too_small=config;too_small.max_matching_blocks=1;
  REQUIRE(history.make_matchers(pose,too_small).empty());
  history.clear();REQUIRE(history.size()==0);
  // 72,000 distinct matching cells inside 15 m must not grow a snapshot past
  // its bound. The selected geometry remains measurements from the source.
  for(int x=0;x<60;++x)for(int y=0;y<60;++y)for(int z=0;z<20;++z)
    stable.insert({.x_m=(x-30)*.25+.03,.y_m=(y-30)*.25+.03,.z_m=(z-10)*.25+.03});
  pose.x_m=0;
  REQUIRE(history.record(stable,pose,config));
  REQUIRE(history.snapshots().front().points.size()==slam::RecoveryReferenceHistory::kMaximumVoxels);
  for(const auto& p:history.snapshots().front().points)REQUIRE(stable.find_at(p));
  std::cout<<"PASS local history keeps two immutable measured references, enforces cadence/range/clock/budgets and caps each at 60000 cells\n";
}
void history_search_uses_the_recorded_position() {
  demo::SyntheticRoom room(scene());
  const auto config = recovery_config(false, false);
  slam::SparseVoxelMap stable(config.canvas);
  const auto frame = room.frame(0);
  for (const auto& p : frame.points)
    stable.insert({.x_m=p.x_m,.y_m=p.y_m,.z_m=p.z_m});
  slam::PoseEstimate reliable;
  reliable.state=slam::TrackingState::Tracking;
  reliable.timestamp={1'000'000'000,timesync::ClockSource::Unsynchronized};
  slam::RecoveryReferenceHistory history;
  REQUIRE(history.record(stable,reliable,config));
  auto weak=reliable;weak.x_m=2.5;weak.timestamp.nanoseconds=10'000'000'000;
  weak.segment_id=2;
  const timesync::SensorTimestamp time{11'000'000'000,timesync::ClockSource::Unsynchronized};
  slam::RecoveryMatcher last_pose_only(stable,weak,config);
  REQUIRE(!last_pose_only.match(frame.points,time).accepted);
  const auto references=history.make_matchers(weak,config);
  REQUIRE(references.size()==1);
  const auto recovered=references.front()->match(frame.points,time);
  REQUIRE(recovered.accepted && std::abs(recovered.registration.pose.x_m)<.04);
  REQUIRE(recovered.registration.pose.segment_id==weak.segment_id);
  REQUIRE(recovered.registration.pose.timestamp.nanoseconds==time.nanoseconds);
  // The historical search is still local to measured geometry. An unrelated
  // far translation cannot pass merely because the latest pose moved away.
  const auto unrelated=shifted(room,0,5.0);
  REQUIRE(!references.front()->match(unrelated.points,time).accepted);
  std::cout<<"PASS historical search returns to its measured pose, preserving clock/segment and spatial guards\n";
}

void transient_nonconvergence_preserves_a_bounded_gap() {
  demo::SyntheticRoom room(scene());
  for (int scenario = 0; scenario < 5; ++scenario) {
    auto config = recovery_config();
    // Isolate the retry state machine with the original deliberately
    // nonconvergent fixture. Region balancing/change rejection can now solve
    // that mixed view, and are exercised with their defaults in other tests.
    config.registration.balance_reference_regions = false;
    config.geometric_change_filter_enabled = false;
    // Keep the prediction identical when replaying the same inconsistent view;
    // all registration acceptance/iteration thresholds retain their defaults.
    config.velocity_smoothing = 0;
    if (scenario == 2) config.maximum_prediction_interval_s = 1.0;
    slam::VoxelSlamEngine engine(config);
    seed(engine, room);
    const auto before = freeze(engine);
    auto inconsistent = shifted(room, 8, .12);
    // Mixed returns in one scan: alternating lateral displacements keep low
    // residual/full observability but prevent convergence after 30 iterations.
    for (size_t i = 0; i < inconsistent.points.size(); ++i)
      inconsistent.points[i].x_m += i % 2 ? .10F : -.10F;
    feed(engine, inconsistent);
    REQUIRE(engine.stats().state == slam::TrackingState::Lost && !engine.stats().fatal_error);
    REQUIRE(!engine.stats().recovery_active && engine.stats().recovery_attempts == 0);
    REQUIRE(engine.stats().recovery_last_reason == "transient_registration_retry");
    REQUIRE(engine.stats().last_rmse_m < config.registration.max_rmse_m);
    unchanged(engine, before);
    auto gaps = engine.tracking_gaps();
    REQUIRE(gaps.size() == 1 && gaps[0].last_accepted_timestamp_ns == before.timestamp);
    REQUIRE(gaps[0].resumed_timestamp_ns == 0);
    if (scenario == 0) {
      feed(engine, shifted(room, 9, .12));
      REQUIRE(engine.stats().state == slam::TrackingState::Tracking && !engine.stats().fatal_error);
      REQUIRE(engine.stats().scans_accepted == before.accepted + 1);
      REQUIRE(engine.trajectory().size() == before.trajectory_count + 1);
      REQUIRE(!engine.stats().recovery_active && engine.stats().recovery_successes == 0);
      const auto pose = engine.latest_pose();
      REQUIRE(pose && pose->segment_id == 1 && std::abs(pose->x_m - .12) < .03);
      gaps = engine.tracking_gaps();
      REQUIRE(gaps.size() == 1 && gaps[0].resumed_timestamp_ns == pose->timestamp.nanoseconds);
    } else if (scenario == 1) {
      for (size_t index : {9, 10}) {
        inconsistent.timestamp.nanoseconds = room.scan_start_ns(index);
        inconsistent.packet_sequence = static_cast<uint16_t>(index);
        inconsistent.frame_index = static_cast<uint8_t>(index);
        feed(engine, inconsistent);
        unchanged(engine, before);
        if (index == 9) REQUIRE(!engine.stats().recovery_active);
      }
      REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
      REQUIRE(engine.tracking_gaps().size() == 1); // Escalate the same gap.
    } else if (scenario == 2) {
      // A permissive normal prediction setting must not extend this grace.
      feed(engine, shifted(room, 12, .12));
      REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
      unchanged(engine, before);
      REQUIRE(engine.tracking_gaps().size() == 1);
    } else if (scenario == 3) {
      engine.on_lidar_frame(room.frame(0));
      engine.wait_until_idle();
      REQUIRE(engine.stats().fatal_error && !engine.stats().recovery_active);
      REQUIRE(engine.stats().recovery_last_reason != "transient_registration_retry");
      unchanged(engine, before, false);
    }
    engine.finish();
    if (scenario == 4) {
      unchanged(engine, before);
      REQUIRE(engine.tracking_gaps().size() == 1);
      REQUIRE(engine.tracking_gaps()[0].resumed_timestamp_ns == 0);
    }
  }
  std::cout << "PASS transient nonconvergence freezes geometry/RGB, resumes with a gap, and stays bounded on persistence/EOF/failure\n";
}
void short_gap_needs_three_confirmations(bool temporal_canvas) {
  auto simulation = scene();
  if (temporal_canvas) simulation.points_per_scan = 12000;
  demo::SyntheticRoom room(simulation);
  auto config = recovery_config(); config.temporal_canvas.enabled = temporal_canvas;
  slam::VoxelSlamEngine engine(config); seed(engine, room, true, temporal_canvas ? 16 : 8);
  const auto before = freeze(engine);
  feed(engine, shifted(room, 20, .12));
  REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
  REQUIRE(engine.stats().recovery_confirmation_scans == 0);
  REQUIRE(engine.stats().recovery_successes == 0); unchanged(engine, before);
  feed(engine, shifted(room, 21, .12));
  REQUIRE(engine.stats().recovery_confirmation_scans == 1);
  REQUIRE(engine.stats().recovery_successes == 0); unchanged(engine, before);
  feed(engine, shifted(room, 22, .12)); // Rate-limited intervening view cannot commit a pose.
  REQUIRE(engine.stats().recovery_confirmation_scans == 1);
  REQUIRE(engine.stats().recovery_successes == 0); unchanged(engine, before);
  feed(engine, shifted(room, 31, .12));
  REQUIRE(engine.stats().recovery_confirmation_scans == 2);
  REQUIRE(engine.stats().recovery_successes == 0); unchanged(engine, before);
  feed(engine, shifted(room, 41, .12));
  if (engine.stats().recovery_successes != 1)
    std::cerr << "Recovery diagnostic canvas=" << temporal_canvas
              << " reason=" << engine.stats().recovery_last_reason << " message=" << engine.stats().message
              << " confirmations=" << engine.stats().recovery_confirmation_scans << '\n';
  REQUIRE(engine.stats().recovery_successes == 1 && !engine.stats().recovery_active);
  REQUIRE(engine.stats().scans_accepted == before.accepted + 1);
  const auto pose = engine.latest_pose();
  REQUIRE(pose && std::abs(pose->x_m - .12) < .05 && std::abs(pose->y_m) < .05);
  REQUIRE(pose->segment_id == 1 && engine.trajectory().front().segment_id == 0);
  const auto gaps = engine.tracking_gaps();
  REQUIRE(gaps.size() == 1 && gaps[0].last_accepted_timestamp_ns == before.timestamp);
  REQUIRE(gaps[0].resumed_timestamp_ns == pose->timestamp.nanoseconds);
  REQUIRE(engine.trajectory().size() == before.trajectory_count + 1); // No invented poses through the hole.
  engine.finish();
  std::cout << "PASS bounded gap recovers only after three confirmations with temporal canvas "
            << (temporal_canvas ? "enabled" : "disabled") << " in the original frame/segment history\n";
}
void recovery_confirms_slow_motion_without_waiting_one_second() {
  demo::SyntheticRoom room(scene());
  slam::VoxelSlamEngine engine(recovery_config(false, false));
  seed(engine,room,false);
  const auto before=freeze(engine);
  feed(engine,shifted(room,20,.12),false);
  REQUIRE(engine.stats().recovery_active);
  feed(engine,shifted(room,21,.12),false);
  REQUIRE(engine.stats().recovery_confirmation_scans==1);unchanged(engine,before);
  feed(engine,shifted(room,22,.14),false); // <250ms cannot count as confirmation
  REQUIRE(engine.stats().recovery_confirmation_scans==1);unchanged(engine,before);
  feed(engine,shifted(room,24,.20),false);
  REQUIRE(engine.stats().recovery_confirmation_scans==2);unchanged(engine,before);
  feed(engine,shifted(room,27,.28),false);
  REQUIRE(engine.stats().recovery_successes==1 && !engine.stats().recovery_active);
  REQUIRE(std::abs(engine.latest_pose()->x_m-.28)<.04);
  REQUIRE(engine.tracking_gaps().size()==1 && engine.trajectory().size()==before.trajectory_count+1);
  engine.finish();
}

void recovery_rotation_requires_continuous_imu() {
  demo::SyntheticRoom room(scene());
  for (bool imu_gap : {false, true}) {
    slam::VoxelSlamEngine engine(recovery_config(true, false));
    uint64_t next_imu = room.config().start_timestamp_ns;
    const uint64_t turn_begin = room.config().start_timestamp_ns + 1'400'000'000;
    const uint64_t turn_end = turn_begin + 400'000'000;
    auto covered_scan = [&](size_t index, bool turned) {
      const uint64_t end = room.scan_start_ns(index) + room.config().scan_duration_ns +
                           room.config().imu_period_ns;
      for (; next_imu <= end; next_imu += room.config().imu_period_ns) {
        // Remove a real interval inside the turn in the negative case. Later
        // scans still have fresh IMU coverage, which cannot reconstruct it.
        if (imu_gap && next_imu >= turn_begin + 100'000'000 &&
            next_imu < turn_end - 100'000'000) continue;
        auto sample = room.imu_at(next_imu);
        if (next_imu >= turn_begin && next_imu < turn_end) sample.gyro_z_rad_s += 2.0F;
        engine.on_imu_sample(sample);
      }
      feed(engine, turned ? yawed(room, index, .8) : room.frame(index), false);
    };
    for (size_t i = 0; i < 12; ++i) covered_scan(i, false);
    REQUIRE(!engine.stats().fatal_error && engine.stats().scans_accepted >= 6);
    const auto before = freeze(engine);
    // The physical 0.8 rad turn exceeds the old 0.45 rad anchor bound.
    covered_scan(20, true);
    REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
    REQUIRE(engine.stats().recovery_confirmation_scans == 0);
    unchanged(engine, before);
    for (size_t i : {22, 32}) {
      covered_scan(i, true);
      if (!imu_gap && engine.stats().recovery_confirmation_scans != (i == 22 ? 1U : 2U))
        std::cerr << "IMU rotation recovery diagnostic: " << engine.stats().recovery_last_reason
                  << " message=" << engine.stats().message << '\n';
      REQUIRE(engine.stats().recovery_successes == 0 && !engine.stats().fatal_error);
      REQUIRE(engine.stats().recovery_confirmation_scans == (imu_gap ? 0U : (i == 22 ? 1U : 2U)));
      unchanged(engine, before);
    }
    // This confirmation is more than the three-second IMU history from the
    // last accepted pose. A valid hint must have been propagated incrementally.
    covered_scan(42, true);
    if (imu_gap) {
      REQUIRE(engine.stats().recovery_active && engine.stats().recovery_successes == 0);
      REQUIRE(engine.stats().recovery_confirmation_scans == 0);
      unchanged(engine, before);
      covered_scan(52, true);  // Aging the gap out of history must not restore the hint.
      REQUIRE(engine.stats().recovery_successes == 0 && !engine.stats().fatal_error);
      unchanged(engine, before);
    } else {
      REQUIRE(engine.stats().recovery_successes == 1 && !engine.stats().recovery_active);
      REQUIRE(engine.stats().scans_accepted == before.accepted + 1);
      REQUIRE(engine.trajectory().size() == before.trajectory_count + 1);
      const auto pose = engine.latest_pose();
      REQUIRE(pose && pose->segment_id == 1);
      REQUIRE(std::hypot(pose->x_m, pose->y_m) < .05 && std::abs(pose->z_m) < .05);
      const double yaw = std::atan2(2 * (pose->qw * pose->qz + pose->qx * pose->qy),
                                   1 - 2 * (pose->qy * pose->qy + pose->qz * pose->qz));
      REQUIRE(std::abs(yaw - .8) < .03);
      const auto gaps = engine.tracking_gaps();
      REQUIRE(gaps.size() == 1 && gaps[0].last_accepted_timestamp_ns == before.timestamp);
      REQUIRE(gaps[0].resumed_timestamp_ns == pose->timestamp.nanoseconds);
    }
    engine.finish();
  }
  std::cout << "PASS large recovery rotation needs continuous IMU and three matches; missing rotation stays frozen\n";
}
void rejected_view_restarts_confirmation() {
  demo::SyntheticRoom room(scene()); slam::VoxelSlamEngine engine(recovery_config()); seed(engine, room);
  const auto before = freeze(engine);
  feed(engine, shifted(room, 20, .12)); unchanged(engine, before);
  feed(engine, shifted(room, 21, .12)); unchanged(engine, before);
  REQUIRE(engine.stats().recovery_confirmation_scans == 1);
  feed(engine, wall(room, 31)); unchanged(engine, before);
  REQUIRE(engine.stats().recovery_confirmation_scans == 0);
  for (size_t i : {41, 51}) { feed(engine, shifted(room, i, .12)); unchanged(engine, before); }
  feed(engine, shifted(room, 61, .12));
  REQUIRE(engine.stats().recovery_successes == 1);
  REQUIRE(engine.trajectory().size() == before.trajectory_count + 1);
  engine.finish();
  std::cout << "PASS degenerate view breaks a candidate confirmation streak without map/RGB mutation\n";
}
void far_and_degenerate_views_stay_frozen() {
  demo::SyntheticRoom room(scene());
  for (bool degenerate : {false, true}) {
    slam::VoxelSlamEngine engine(recovery_config()); seed(engine, room);
    const auto before = freeze(engine);
    for (size_t i : {20, 30, 40, 50}) {
      feed(engine, degenerate ? wall(room, i) : shifted(room, i, 5.0));
      REQUIRE(!engine.stats().fatal_error && engine.stats().recovery_successes == 0);
      unchanged(engine, before);
    }
    engine.finish(); unchanged(engine, before);
  }
  std::cout << "PASS out-of-range displacement and unobservable planar views cannot alter the saved map/RGB\n";
}
sensors::LidarFrame duplicated_room(const demo::SyntheticRoom& room, size_t index) {
  auto result = room.frame(index);
  const auto original = result.points;
  for (auto point : original) { point.y_m += .6F; result.points.push_back(point); }
  return result;
}
void repeated_geometry_is_ambiguous() {
  auto simulation = scene(); simulation.points_per_scan = 12000; simulation.range_noise_stddev_m = 0;
  demo::SyntheticRoom room(simulation);
  auto config = recovery_config(false, false);
  slam::VoxelSlamEngine engine(config);
  for (size_t i = 0; i < 4; ++i) feed(engine, duplicated_room(room, i), false);
  REQUIRE(engine.stats().scans_accepted >= 3 && !engine.stats().fatal_error);
  const auto before = freeze(engine);
  // Independently establish two strong ICP solutions in the captured geometry;
  // this is an ambiguity test, not a merely degenerate/unsupported fixture.
  slam::SparseVoxelMap reference(config.matching_map);
  for (const auto& p : engine.map_points(1'000'000)) reference.insert(p);
  slam::VoxelRegistration registration(config.registration);
  auto query = room.frame(20);
  slam::PoseEstimate alternative; alternative.y_m = .4;
  const auto first = registration.align(query.points, {}, reference);
  const auto second = registration.align(query.points, alternative, reference);
  REQUIRE(first.accepted && second.accepted && std::abs(first.pose.y_m - second.pose.y_m) > .12);
  REQUIRE(std::abs(first.rmse_m - second.rmse_m) <= .005);
  const auto anchor=*engine.latest_pose();
  slam::RecoveryMatcher local(reference,anchor,config);
  auto retained=first.pose;
  retained.timestamp={anchor.timestamp.nanoseconds+500'000'000,anchor.timestamp.source};
  retained.segment_id=anchor.segment_id;
  const timesync::SensorTimestamp current{query.timestamp.nanoseconds+query.duration_ns,query.timestamp.source};
  const auto seeded_alias=local.match(query.points,current,std::nullopt,retained);
  REQUIRE(!seeded_alias.accepted && seeded_alias.ambiguous);
  for (size_t i : {20, 30, 40}) { feed(engine, room.frame(i), false); unchanged(engine, before); }
  REQUIRE(engine.stats().recovery_successes == 0 && !engine.stats().fatal_error);
  REQUIRE(engine.stats().recovery_last_reason.find("ambig") != std::string::npos);
  engine.finish();
  std::cout << "PASS repeated observable geometry with competing good poses remains unresolved\n";
}
void overflow_preserves_raw_and_requires_fresh_imu() {
  TempDirectory directory;
  demo::SyntheticRoom room(scene()); auto config = recovery_config(true);
  config.max_queue_bytes = sizeof(sensors::LidarPoint) * 4500 + 1024;
  auto engine = std::make_shared<slam::VoxelSlamEngine>(config);
  auto recorder = std::make_shared<storage::CaptureRecorder>(directory.path / "raw", "recovery independence test");
  sensors::SensorDataBus bus;
  const auto recording = bus.subscribe(recorder), tracking = bus.subscribe(engine);
  uint64_t expected_imu = 0, expected_frames = 0;
  bool after_interruption = false;
  auto publish_imu = [&](uint64_t time) {
    auto sample = room.imu_at(time);
    if (after_interruption) {
      // A walking-like acceleration variation cannot pass a new stationary
      // calibration. Already-measured gyro bias must survive queue pressure.
      const double elapsed = double(time - room.config().start_timestamp_ns) * 1e-9;
      sample.accel_x_m_s2 += static_cast<float>(0.6 * std::sin(elapsed * 4 * 3.141592653589793));
    }
    bus.publish(sample); ++expected_imu;
  };
  auto publish_frame = [&](sensors::LidarFrame frame) {
    REQUIRE(engine->submit_camera_image(image(frame)));
    bus.publish(frame); ++expected_frames; engine->wait_until_idle();
  };
  uint64_t next_imu = room.config().start_timestamp_ns;
  auto covered_scan = [&](size_t index, bool shifted_view) {
    const auto end = room.scan_start_ns(index) + room.config().scan_duration_ns + room.config().imu_period_ns;
    for (; next_imu <= end; next_imu += room.config().imu_period_ns) publish_imu(next_imu);
    publish_frame(shifted_view ? shifted(room, index, .10) : room.frame(index));
  };
  for (size_t i = 0; i < 12; ++i) covered_scan(i, false);
  if (engine->stats().scans_accepted < 5 || !engine->stats().preview_export_colored_voxels)
    std::cerr << "Overflow fixture seed: accepted=" << engine->stats().scans_accepted
              << " RGB=" << engine->stats().preview_export_colored_voxels
              << " fatal=" << engine->stats().fatal_error << " message=" << engine->stats().message << '\n';
  REQUIRE(engine->stats().scans_accepted >= 5 && engine->stats().preview_export_colored_voxels > 0);
  const auto before = freeze(*engine);
  auto oversized = room.frame(12); oversized.points.resize(9000, oversized.points.front());
  bus.publish(oversized); ++expected_frames;
  for (unsigned i = 0; i < 2000 && !engine->stats().recovery_active && !engine->stats().fatal_error; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  engine->wait_until_idle();
  REQUIRE(engine->stats().recovery_active && !engine->stats().fatal_error); unchanged(*engine, before);
  publish_frame(shifted(room, 30, .10)); // Intentionally no fresh IMU at all.
  REQUIRE(engine->stats().recovery_successes == 0); unchanged(*engine, before);
  // Resume with real new samples around the new acquisition window; the
  // missing interval from the old accepted pose is deliberately NOT filled.
  after_interruption = true;
  // Fresh coverage starts only one IMU sample before the new scan. No fresh
  // half-second initialization window, nor samples bridging the lost interval.
  next_imu = room.scan_start_ns(40) - room.config().imu_period_ns;
  for (size_t i : {40, 50}) { covered_scan(i, true); unchanged(*engine, before); }
  covered_scan(60, true);
  REQUIRE(engine->stats().recovery_successes == 1 && !engine->stats().fatal_error);
  REQUIRE(engine->latest_pose()->segment_id == 1 && std::abs(engine->latest_pose()->x_m - .10) < .05);
  const auto recovered = engine->stats().scans_accepted;
  covered_scan(61, true);
  REQUIRE(engine->stats().scans_accepted == recovered + 1);
  const auto gaps = engine->tracking_gaps();
  REQUIRE(!gaps.empty() && gaps[0].discarded_events > 0);
  REQUIRE(gaps[0].last_accepted_timestamp_ns == before.timestamp && gaps[0].resumed_timestamp_ns > before.timestamp);
  engine->finish(); bus.unsubscribe(tracking); bus.unsubscribe(recording); recorder->close();
  REQUIRE(!recorder->stats().failed);
  storage::CaptureReader raw(directory.path / "raw");
  uint64_t frames = 0, imus = 0; bool saw_oversized = false, saw_missing_interval = false;
  uint64_t previous_imu = 0;
  while (const auto event = raw.next()) {
    if (const auto* frame = std::get_if<sensors::LidarFrame>(&event->data)) {
      ++frames;
      if (frame->timestamp.nanoseconds == oversized.timestamp.nanoseconds)
        saw_oversized = frame->points.size() == 9000;
    } else if (const auto* sample = std::get_if<imu::ImuSample>(&event->data)) {
      ++imus;
      if (previous_imu && sample->timestamp.nanoseconds - previous_imu > 1'000'000'000) saw_missing_interval = true;
      previous_imu = sample->timestamp.nanoseconds;
    }
  }
  REQUIRE(frames == expected_frames && imus == expected_imu && saw_oversized && saw_missing_interval);
  REQUIRE(recorder->stats().written_events == frames + imus);
  std::cout << "PASS forced SLAM queue overflow preserves complete RAW and requires current IMU without bridging the lost interval\n";
}
void clock_reset_stays_fatal() {
  demo::SyntheticRoom room(scene());
  for (bool domain_change : {false, true}) {
    slam::VoxelSlamEngine engine(recovery_config()); seed(engine, room);
    feed(engine, shifted(room, 20, .12)); const auto before = freeze(engine);
    auto bad = room.frame(domain_change ? 30 : 0);
    if (domain_change) bad.timestamp.source = timesync::ClockSource::Gps;
    engine.on_lidar_frame(bad); engine.wait_until_idle();
    REQUIRE(engine.stats().fatal_error && engine.stats().recovery_successes == 0);
    unchanged(engine, before, false);
    engine.finish();
  }
  std::cout << "PASS clock rollback and clock-domain changes remain fatal during recovery\n";
}
}
int main() {
  try {
    iteration_retry_keeps_observable_motion_tracking();
    recovery_residual_limit_keeps_the_stricter_user_setting();
    coarse_sampling_must_not_veto_strict_full_refinement();
    partly_visible_map_requires_independent_spatial_support();
    retained_recovery_hypothesis_requires_fresh_geometry();
    historical_references_are_bounded_frozen_and_local();
    transient_nonconvergence_preserves_a_bounded_gap();
    short_gap_needs_three_confirmations(false); short_gap_needs_three_confirmations(true);
    recovery_rotation_requires_continuous_imu();
    recovery_confirms_slow_motion_without_waiting_one_second();
    history_search_uses_the_recorded_position();
    rejected_view_restarts_confirmation();
    far_and_degenerate_views_stay_frozen(); repeated_geometry_is_ambiguous();
    overflow_preserves_raw_and_requires_fresh_imu(); clock_reset_stays_fatal();
  } catch (const std::exception& error) { std::cerr << "Tracking recovery: " << error.what() << '\n'; return 1; }
}
