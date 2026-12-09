#include "StorageTestSupport.hpp"
#include <atlas/slam/VoxelSlamEngine.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <tuple>

namespace {
using namespace atlas;
constexpr uint64_t start_ns=1'000'000'000;
constexpr uint64_t scan_ns=100'000'000;
using XYZ=std::tuple<double,double,double>;
std::vector<XYZ> geometry(const slam::VoxelSlamEngine& engine) {
  std::vector<XYZ> out;
  for(const auto& p:engine.map_points(1000000))out.emplace_back(p.x_m,p.y_m,p.z_m);
  std::sort(out.begin(),out.end());return out;
}
sensors::LidarFrame observation(size_t index,double sensor_x,double normal_noise,double sensor_z=0) {
  sensors::LidarFrame frame;
  frame.sensor_id=360;
  frame.timestamp={start_ns+index*scan_ns,timesync::ClockSource::Unsynchronized};
  frame.duration_ns=scan_ns;
  const auto add=[&](float x,float y,float z,int axis) {
    const float noise=static_cast<float>((frame.points.size()%2 ? 1:-1)*normal_noise);
    if(axis==0)x+=noise;else if(axis==1)y+=noise;else z+=noise;
    // End-of-scan simultaneous measurements isolate the geometric recovery
    // contract; this fixture is not an intra-scan motion/deskew benchmark.
    frame.points.push_back({.x_m=x-static_cast<float>(sensor_x),.y_m=y,.z_m=z-static_cast<float>(sensor_z),
                            .offset_ns=static_cast<uint32_t>(scan_ns),.reflectivity=80});
  };
  // Three independent finite, separated surfaces constrain all six pose axes.
  // Query XYZ is defined from these fixed world surfaces, never from an
  // estimated pose or the SLAM map under test.
  for(int y=-15;y<=15;++y)for(int z=-10;z<=10;++z)add(6,y*.1F,z*.1F,0);
  for(int x=-20;x<=20;++x)for(int z=-10;z<=10;++z)add(x*.1F,4,z*.1F,1);
  for(int x=-20;x<=20;++x)for(int y=-15;y<=15;++y)add(x*.1F,y*.1F,2.2F,2);
  return frame;
}
void feed(slam::VoxelSlamEngine& engine,size_t index,double x,double noise=0,double z=0) {
  engine.on_lidar_frame(observation(index,x,noise,z));engine.wait_until_idle();
}

void recent_scans_must_corroborate_the_weak_map_pose(bool automatic_recovery, bool small_patches) {
  slam::VoxelSlamConfig config;
  config.use_imu = false;
  config.automatic_recovery_enabled = automatic_recovery;
  slam::VoxelSlamEngine engine(config);
  for (size_t i = 0; i < 4; ++i) feed(engine, i, 0);

  const auto feed_patches = [&](size_t index, float displacement) {
    auto frame = observation(index, 0, 0);
    for (auto& p : frame.points) {
      const bool wall_x = p.x_m == 6.f, wall_y = p.y_m == 4.f;
      const float u = wall_x ? p.y_m : p.x_m;
      const float v = (wall_x || wall_y) ? p.z_m : p.y_m;
      // The opposite shifts cannot be explained by one rigid-body motion.
      // Four wide quadrants leave well-supported planes in the recent scans.
      // Alternating 50 cm patches give the same amplitude with poorer fits.
      const bool positive = small_patches
          ? int(std::floor(std::abs(u) * 2) + std::floor(std::abs(v) * 2)) % 2 == 0
          : (u > 0) == (v > 0);
      float& normal_coordinate = wall_x ? p.x_m : wall_y ? p.y_m : p.z_m;
      normal_coordinate += positive ? displacement : -displacement;
    }
    engine.on_lidar_frame(frame);
    engine.wait_until_idle();
  };
  for (size_t i = 4; i < 7; ++i) feed_patches(i, .028f);
  const auto stable_map = geometry(engine);
  const auto before = engine.stats();
  REQUIRE(before.scans_accepted == 7 && before.temporal_skipped_scans == 0);
  REQUIRE(before.recent_scan_checks == 0 && stable_map.size() > 1000);

  feed_patches(7, .058f);
  const auto after = engine.stats();
  REQUIRE(after.scans_accepted == 8 && !after.recovery_active && !after.fatal_error);
  REQUIRE(after.recent_scan_checks == (automatic_recovery ? 1U : 0U));
  if (automatic_recovery && !small_patches) {
    REQUIRE(after.recent_scan_agreements == 1);
    REQUIRE(after.last_rmse_m < config.temporal_canvas.maximum_pose_rmse_m);
    REQUIRE(after.temporal_skipped_scans == before.temporal_skipped_scans);
    const auto pose = *engine.latest_pose();
    REQUIRE(std::hypot(pose.x_m, pose.y_m, pose.z_m) < .03 && pose.segment_id == 0);
  } else {
    REQUIRE(after.recent_scan_agreements == 0);
    REQUIRE(after.last_rmse_m > config.temporal_canvas.maximum_pose_rmse_m);
    REQUIRE(after.temporal_skipped_scans == before.temporal_skipped_scans + 1);
    REQUIRE(geometry(engine) == stable_map);
  }
  engine.finish();
}

void weak_accepted_poses_do_not_move_the_recovery_origin() {
  slam::VoxelSlamConfig config;
  config.use_imu=false;
  config.automatic_recovery_enabled=true;
  // Exercise the existing distinction between a valid tracking solve and
  // stronger evidence allowed to mutate the confirmed canvas.
  config.temporal_canvas.maximum_pose_rmse_m=.005;
  slam::VoxelSlamEngine engine(config);
  for(size_t i=0;i<4;++i)feed(engine,i,0);
  REQUIRE(engine.stats().scans_accepted==4 && engine.stats().map_voxels>1000);
  REQUIRE(engine.stats().last_rmse_m<config.temporal_canvas.maximum_pose_rmse_m);
  const auto stable=geometry(engine);
  const auto stable_pose=*engine.latest_pose();
  for(size_t i=1;i<=20;++i) {
    feed(engine,3+i,.075*i,.025);
    const auto state=engine.stats();
    if(state.scans_accepted!=4+i)std::cerr<<"weak fixture frame="<<i<<" accepted="<<state.scans_accepted
        <<" rmse="<<state.last_rmse_m<<" message="<<state.message<<'\n';
    REQUIRE(state.scans_accepted==4+i && !state.recovery_active && !state.fatal_error);
    REQUIRE(state.last_rmse_m>config.temporal_canvas.maximum_pose_rmse_m);
    REQUIRE(geometry(engine)==stable);
  }
  const auto weak_pose=*engine.latest_pose();
  REQUIRE(weak_pose.x_m-stable_pose.x_m>1.4);
  REQUIRE(std::abs(weak_pose.x_m-1.5)<.04);
  REQUIRE(engine.stats().temporal_skipped_scans>=20);
  const auto before_accepted=engine.stats().scans_accepted;

  // A later return to the original measured location lies outside the old
  // one-metre search around the weak accepted pose. This gap must recover from
  // the last pose that supplied trustworthy map evidence instead.
  feed(engine,35,0);
  REQUIRE(engine.stats().recovery_active && !engine.stats().fatal_error);
  REQUIRE(engine.stats().scans_accepted==before_accepted && geometry(engine)==stable);
  for(size_t i=0;i<3;++i) {
    feed(engine,36+3*i,0);
    const auto state=engine.stats();
    if(i<2) {
      if(state.recovery_confirmation_scans!=i+1)std::cerr<<"confirmation="<<i
          <<" reason="<<state.recovery_last_reason<<'\n';
      REQUIRE(state.recovery_confirmation_scans==i+1);
      REQUIRE(state.recovery_active && state.scans_accepted==before_accepted);
      REQUIRE(geometry(engine)==stable);
    }
  }
  const auto final=engine.stats();
  REQUIRE(final.recovery_successes==1 && !final.recovery_active && !final.fatal_error);
  REQUIRE(final.recovery_history_attempts==0); // primary reliable origin, not bank fallback
  REQUIRE(final.scans_accepted==before_accepted+1);
  const auto recovered=*engine.latest_pose();
  REQUIRE(std::abs(recovered.x_m)<.04 && std::abs(recovered.y_m)<.04 && std::abs(recovered.z_m)<.04);
  REQUIRE(recovered.segment_id==weak_pose.segment_id+1);
  const auto gaps=engine.tracking_gaps();
  REQUIRE(gaps.size()==1 && gaps[0].last_accepted_timestamp_ns==weak_pose.timestamp.nanoseconds);
  REQUIRE(gaps[0].resumed_timestamp_ns==recovered.timestamp.nanoseconds);
  engine.finish();
  std::cout<<"PASS 20 weak accepted poses advance 1.5m with frozen canvas; recovery uses last reliable support and three fresh strict matches\n";
}
void old_support_cannot_move_recovery_to_another_floor(bool return_to_old_floor,bool overlapping_z_bounds=false) {
  slam::VoxelSlamConfig config;
  config.use_imu=false;
  config.automatic_recovery_enabled=true;
  config.temporal_canvas.maximum_pose_rmse_m=.005;
  slam::VoxelSlamEngine engine(config);
  for(size_t i=0;i<4;++i)feed(engine,i,0);
  // A clean 20 cm movement supplies a reliable keyframe/history snapshot.
  // Later noisy measurements remain valid tracking poses but freeze mapping.
  feed(engine,4,0,0,.1);
  feed(engine,5,0,0,.2);
  REQUIRE(engine.stats().scans_accepted==6 && engine.stats().map_voxels>1000);
  const auto stable_pose=*engine.latest_pose();
  REQUIRE(std::abs(stable_pose.z_m-.2)<.02);
  const auto stable=geometry(engine);
  const double weak_travel=overlapping_z_bounds?.8:1.5;
  const double current_height=.2+weak_travel;
  for(size_t i=1;i<=20;++i) {
    feed(engine,5+i,0,.025,.2+weak_travel*i/20);
    const auto status=engine.stats();
    if(status.scans_accepted!=6+i)std::cerr<<"vertical weak frame="<<i<<" accepted="<<status.scans_accepted
        <<" rmse="<<status.last_rmse_m<<" message="<<status.message<<'\n';
    REQUIRE(status.scans_accepted==6+i && !status.recovery_active && !status.fatal_error);
    REQUIRE(status.last_rmse_m>config.temporal_canvas.maximum_pose_rmse_m);
    REQUIRE(geometry(engine)==stable);
  }
  const auto weak_pose=*engine.latest_pose();
  REQUIRE(weak_pose.z_m-stable_pose.z_m>weak_travel-.1 && std::abs(weak_pose.z_m-current_height)<.04);
  const auto count=engine.stats().scans_accepted;
  const auto trajectory_size=engine.trajectory().size();
  // In the overlapping-bounds variant, reliable origin Z=.2 is within .8 m
  // of the latest pose Z=1.0, and candidate Z=-.6 is within .8 m of that
  // origin. Only the separate bound relative to the latest pose rejects it.
  const double height=return_to_old_floor?(overlapping_z_bounds?-.6:.2):current_height;
  feed(engine,35,0,0,height);
  REQUIRE(engine.stats().recovery_active && engine.stats().scans_accepted==count);
  if(return_to_old_floor) {
    // Enough time for the old reliable history snapshot to be tried too. A
    // good fit there must not override the loss pose's independent Z bound.
    for(size_t i=36;i<=126;i+=3)feed(engine,i,0,0,height);
    const auto status=engine.stats();
    REQUIRE(status.recovery_active && !status.fatal_error && status.recovery_successes==0);
    REQUIRE(status.recovery_history_attempts>0);
    REQUIRE(status.scans_accepted==count && engine.trajectory().size()==trajectory_size);
    REQUIRE(engine.latest_pose()->timestamp.nanoseconds==weak_pose.timestamp.nanoseconds);
    REQUIRE(geometry(engine)==stable);
    REQUIRE(engine.tracking_gaps().size()==1 && engine.tracking_gaps()[0].resumed_timestamp_ns==0);
  } else {
    // Stale support more than a metre below must not trap the main search on
    // that old floor: three strict views at the current height can recover.
    for(size_t i=0;i<3;++i)feed(engine,36+3*i,0,0,height);
    const auto status=engine.stats();
    if(status.recovery_successes!=1)std::cerr<<"vertical recovery: "<<status.recovery_last_reason<<'\n';
    REQUIRE(status.recovery_successes==1 && !status.recovery_active && !status.fatal_error);
    REQUIRE(status.scans_accepted==count+1 && engine.trajectory().size()==trajectory_size+1);
    REQUIRE(status.recovery_history_attempts==0);
    REQUIRE(std::abs(engine.latest_pose()->z_m-current_height)<.04);
    REQUIRE(engine.latest_pose()->segment_id==weak_pose.segment_id+1);
  }
  engine.finish();
  std::cout<<"PASS vertical stale origin: "<<(return_to_old_floor?"old-floor matches stay frozen":"current-floor strict matches recover")<<'\n';
}
}
int main() {
  try {
    recent_scans_must_corroborate_the_weak_map_pose(false, false);
    recent_scans_must_corroborate_the_weak_map_pose(true, false);
    recent_scans_must_corroborate_the_weak_map_pose(true, true);
    std::cout << "PASS recent scans corroborate a weak fit on three measured surfaces; conflicting patches keep the canvas frozen\n";
    weak_accepted_poses_do_not_move_the_recovery_origin();
    old_support_cannot_move_recovery_to_another_floor(false);
    old_support_cannot_move_recovery_to_another_floor(true);
    old_support_cannot_move_recovery_to_another_floor(true,true);
  }
  catch(const std::exception& e){std::cerr<<"Reliable recovery origin: "<<e.what()<<'\n';return 1;}
  return 0;
}
