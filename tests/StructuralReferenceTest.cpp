#include "StructuralReferenceService.hpp"
#include "ImuTracker.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <chrono>
#include <thread>
#include <stdexcept>
using namespace atlas;
namespace {
void check(bool value, const char* message) {if(!value)throw std::runtime_error(message);}
geometry::Surface wall(int axis=0) {
  geometry::Surface s;s.kind=geometry::SurfaceKind::Vertical;s.area_m2=12;
  s.support_count=1600;s.rmse_m=.004;
  if(axis==0) {
    s.origin={-2,0,.5};s.axes={0,1,0,0,0,1,1,0,0};
    s.vertices={{-2,-2,-1},{-2,2,-1},{-2,2,2},{-2,-2,2}};
  }else{
    s.origin={0,2,.5};s.axes={1,0,0,0,0,-1,0,1,0};
    s.vertices={{-2,2,-1},{2,2,-1},{2,2,2},{-2,2,2}};
  }
  return s;
}
geometry::GeometrySnapshot scene(bool corner=true) {
  geometry::GeometrySnapshot result;result.surfaces.push_back(wall());
  if(corner) {
    result.surfaces.push_back(wall(1));auto floor=wall();
    floor.kind=geometry::SurfaceKind::Horizontal;floor.origin={0,0,-1};
    floor.axes={1,0,0,0,1,0,0,0,1};floor.area_m2=16;
    floor.vertices={{-2,-2,-1},{2,-2,-1},{2,2,-1},{-2,2,-1}};
    result.surfaces.push_back(floor);
  }
  return result;
}
slam::ReferenceObservation observation(uint64_t tick, bool still=true) {
  slam::ReferenceObservation o;o.pose.timestamp.nanoseconds=1'000'000'000ULL+tick*500'000'000ULL;
  o.pose.state=slam::TrackingState::Tracking;o.imu_stationary=still;o.gravity_aligned=true;
  for(int a=0;a<35;++a)for(int b=0;b<30;++b) {
    const double u=-2.+a*.11,v=-1.+b*.1;
    o.points.push_back({.x_m=-2,.y_m=u,.z_m=v});
    o.points.push_back({.x_m=u,.y_m=2,.z_m=v});
    o.points.push_back({.x_m=u,.y_m=-2+b*.13,.z_m=-1});
  }
  return o;
}
void confirm(slam::StructuralReferenceTracker& t, const geometry::GeometrySnapshot& s, uint64_t start=0) {
  for(uint64_t i=start;i<=start+16;++i)t.consume(observation(i),s);
}
void primary_plane_needs_measured_support() {
  for (unsigned invalid=0; invalid<4; ++invalid) {
    auto geometry=scene(false);
    auto observation_window=observation(0);
    auto& plane=geometry.surfaces.front();
    switch (invalid) {
      case 0: plane.rmse_m=.03; break;
      case 1: plane.vertices.clear(); break;
      case 2: plane.support_count=79; break;
      case 3: observation_window.points.clear(); break;
    }
    slam::StructuralReferenceTracker tracker;
    tracker.consume(observation_window,geometry);
    check(tracker.status().stage==slam::ReferenceStage::Searching,
          "A plane without enough measured support started a reference");
  }
}
void current_wall_support() {
  const slam::SparseVoxelMap canvas({.voxel_size_m=.05});
  slam::StructuralReferenceTracker tracker(.05);
  auto measured = observation(0);
  auto geometry = scene();
  for (size_t i=0; i<measured.points.size(); i+=3) {
    if (i != 3) geometry.surfaces[0].support_indices.push_back(i);
    geometry.surfaces[1].support_indices.push_back(i+1);
    geometry.surfaces[2].support_indices.push_back(i+2);
  }
  tracker.consume(measured, geometry);
  const auto holding = tracker.status();
  const auto support = tracker.wall_support(holding);
  check(holding.stage == slam::ReferenceStage::Holding && support, "no active wall support");
  const size_t interior = 3*(10*30+16);
  check(support->contains(canvas, measured.points[interior]), "primary inlier missing");
  check(support->contains(canvas, measured.points[interior+1]), "voted second wall missing");
  check(!support->contains(canvas, measured.points[interior+2]), "floor marked as wall");
  check(!support->contains(canvas, measured.points[0]), "ambiguous floor/wall cell was marked");
  check(!support->contains(canvas, measured.points[3]), "coplanar point outside accepted footprint was marked");
  auto behind = measured.points[interior]; behind.x_m += .04;
  check(canvas.voxel_key_for(behind) == canvas.voxel_key_for(measured.points[interior]) &&
        !support->contains(canvas, behind), "off-plane representative sharing wall voxel was marked");
  auto wrong = holding; ++wrong.reference_id;
  check(!tracker.wall_support(wrong), "selected support for different candidate");
  wrong = holding; ++wrong.timestamp_ns;
  check(!tracker.wall_support(wrong), "selected stale observation");
  tracker.pause(measured.pose.timestamp.nanoseconds+1, slam::ReferenceMotionIssue::AngularSpeed);
  check(!tracker.wall_support(holding) && !tracker.wall_support(tracker.status()), "pause retained highlight");
  tracker.consume(observation(1),geometry);
  check(tracker.wall_support(tracker.status()) && !tracker.wall_support(holding),
        "new observation did not replace stale overlay");
  for (uint64_t tick=2; tick<=19; ++tick) tracker.consume(observation(tick),geometry);
  check(!tracker.records().empty() && !tracker.wall_support(tracker.status()), "saved reference retained highlight");
}
void handheld_imu_limits() {
  using Issue=slam::ReferenceMotionIssue;
  slam::VoxelSlamConfig config;
  slam::ImuTracker imu(config);
  uint64_t tick=0;
  auto sample=[&](double gyro,double vertical) {
    imu::ImuSample sample;
    sample.timestamp.nanoseconds=1'000'000'000ULL+5'000'000ULL*tick++;
    sample.gyro_z_rad_s=float(gyro);sample.accel_z_m_s2=float(config.gravity_m_s2+vertical);
    check(imu.add(sample),"IMU sample rejected");
    return sample.timestamp.nanoseconds;
  };
  for(int i=0;i<160;++i)sample(0,0);
  check(imu.ready(),"stationary initialization failed");
  uint64_t end=0;
  for(int i=0;i<120;++i)end=sample(.055,0);
  check(!imu.stationary_now(end) && imu.reference_motion(end)==Issue::None,
        "handheld capture accidentally shares or relaxes the SLAM stillness gate");
  check(imu.reference_motion(sample(.22,0))==Issue::AngularSpeed,"gyro peak missing");
  for(int i=0;i<120;++i)end=sample((i%2?.10:-.10),0);
  check(imu.reference_motion(end)==Issue::AngularVibration,"gyro vibration missing");
  for(int i=0;i<120;++i)end=sample(0,(i%2?.65:-.65));
  check(imu.reference_motion(end)==Issue::AccelerationVibration,"accel vibration missing");
  check(imu.reference_motion(sample(0,1.5))==Issue::Acceleration,"accel peak missing");
  imu.discard_history_preserving_calibration();
  check(imu.reference_motion(end)==Issue::ImuCoverage,"IMU hole reported still");
}
void paused_candidates() {
  slam::StructuralReferenceTracker tracker;
  const auto corner=scene();
  for(uint64_t t=0;t<=6;++t)tracker.consume(observation(t),corner);
  const auto old=tracker.status();
  check(old.reference_id==1 && old.held_seconds==3,"pending reference not identifiable");
  tracker.pause(observation(7).pose.timestamp.nanoseconds,slam::ReferenceMotionIssue::AngularSpeed);
  check(tracker.status().stage==slam::ReferenceStage::Candidate && tracker.status().reference_id==old.reference_id &&
        tracker.status().origin==old.origin && tracker.status().held_seconds==3 &&
        tracker.status().message.find("0,18")!=std::string::npos,"pause lost evidence, anchor or warning");
  auto resumed=observation(15);resumed.pose.y_m=.1;
  tracker.consume(resumed,corner);
  check(tracker.status().stage==slam::ReferenceStage::Holding && tracker.status().held_seconds==3 &&
        tracker.status().message.find("reanudada")!=std::string::npos,"same sector not revalidated or pause counted");
  for(uint64_t i=16;i<=25;++i) {
    auto next=observation(i);next.pose.y_m=.1+.035*std::sin(double(i));
    const Eigen::Quaterniond q(Eigen::AngleAxisd(.045*std::sin(double(i)),Eigen::Vector3d::UnitZ()));
    next.pose.qw=q.w();next.pose.qz=q.z();tracker.consume(next,corner);
  }
  check(tracker.records().size()==1 && tracker.records()[0].observability_rank==3,
        "handheld micro-movement or interruption prevented a supported confirmation");

  // Start another sector ten metres from the saved frame, then substitute a
  // distinct wall while still in the same room. Only the pending evidence goes.
  auto shifted=scene(false);
  shifted.surfaces[0].origin[0]+=10;
  for(auto& v:shifted.surfaces[0].vertices)v[0]+=10;
  auto moved=[](uint64_t time) {
    auto o=observation(time);o.pose.x_m=10;
    for(auto& p:o.points)p.x_m+=10;
    return o;
  };
  for(uint64_t i=30;i<=36;++i)tracker.consume(moved(i),shifted);
  check(tracker.status().held_seconds==3 && tracker.status().reference_id==2,"missing second candidate");
  tracker.pause(moved(37).pose.timestamp.nanoseconds,slam::ReferenceMotionIssue::MissingGeometry);
  shifted.surfaces[0].origin[0]-=.25;
  for(auto& v:shifted.surfaces[0].vertices)v[0]-=.25;
  tracker.consume(moved(38),shifted);
  check(tracker.records().size()==1 && tracker.status().held_seconds==0 &&
        tracker.status().message.find("descartado")!=std::string::npos,"different wall inherited old progress");
  tracker.pause(moved(80).pose.timestamp.nanoseconds,slam::ReferenceMotionIssue::FrameGap);
  check(tracker.status().reference_id==0 && tracker.status().held_seconds==0 && tracker.records().size()==1,
        "expiration erased a saved reference or retained the candidate");

  slam::StructuralReferenceTracker changed_support;
  for(uint64_t i=0;i<=8;++i)changed_support.consume(observation(i),corner);
  changed_support.pause(observation(9).pose.timestamp.nanoseconds,slam::ReferenceMotionIssue::MissingGeometry);
  auto replacement=corner;
  auto& coplanar_patch=replacement.surfaces[1];
  coplanar_patch.origin[0]+=2;
  for(auto& v:coplanar_patch.vertices)v[0]+=2;
  changed_support.consume(observation(10),replacement);
  check(changed_support.status().held_seconds==0 && changed_support.records().empty(),
        "a different coplanar secondary patch inherited a paused sector");
  auto drifting=observation(11);drifting.pose.x_m=.12;
  changed_support.consume(drifting,replacement);
  check(changed_support.status().stage==slam::ReferenceStage::Candidate &&
        changed_support.status().message.find("8 cm")!=std::string::npos,"cumulative translation warning missing");
  auto rotated=observation(12).pose;
  const Eigen::Quaterniond q(Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitY()));
  rotated.qw=q.w();rotated.qy=q.y();
  check(slam::reference_pose_motion(observation(11).pose,rotated)==slam::ReferenceMotionIssue::Rotation,
        "five-degree limit not enforced");
}
void measured_face_limit() {
  auto s=scene();
  auto extra=s.surfaces[1];extra.origin[1]=-2;extra.area_m2=8;
  for(auto& v:extra.vertices)v[1]=-2;
  s.surfaces.push_back(extra);
  auto table=s.surfaces[2];table.origin[2]=-.4F;
  for(auto& v:table.vertices)v[2]=-.4F;
  s.surfaces.push_back(table);
  slam::StructuralReferenceTracker t;
  for(uint64_t i=0;i<=16;++i) {
    auto o=observation(i);
    for(int j=0;j<80;++j) {
      o.points.push_back({.x_m=-.4+j*.01,.y_m=-2,.z_m=.5,.reflectivity=253});
      o.points.push_back({.x_m=.4,.y_m=.6+j*.01,.z_m=-.4,.reflectivity=253});
    }
    t.consume(o,s);
  }
  check(t.records().size()==1 && t.records()[0].observability_rank==3,"corner with extra surfaces lost rank");
  for(const auto& p:t.records()[0].points)check(p.reflectivity!=253,"third wall or second horizontal included");
  std::vector<sensors::LidarPoint> returns;
  for(int a=0;a<=15;++a)for(int b=0;b<=60;++b)
    returns.push_back({.x_m=-2,.y_m=.85F+.02F*a,.z_m=-.75F+.025F*b});
  geometry::LiveGeometryConfig cfg;cfg.surface_cell_size_m=.20;
  const auto slim=geometry::extract_geometry(returns,1,cfg);
  check(slim.surfaces.size()==1 && slim.surfaces[0].kind==geometry::SurfaceKind::Vertical,
        "extractor did not produce a measured vertical face");
  auto observed=observation(0);
  observed.points.clear();
  for(const auto& p:returns)observed.points.push_back({.x_m=p.x_m,.y_m=p.y_m,.z_m=p.z_m});
  slam::StructuralReferenceTracker pillar;
  for(uint64_t i=0;i<=16;++i) {
    observed.pose.timestamp.nanoseconds=1'000'000'000ULL+i*500'000'000ULL;
    pillar.consume(observed,slim);
  }
  check(pillar.records().size()==1 && pillar.records()[0].observability_rank==1 &&
        !pillar.records()[0].points.empty(),"measured narrow pillar face unusable");
  check(pillar.records()[0].origin[1]>.84 && pillar.records()[0].origin[1]<1.16,
        "marker projected away from narrow measured face");
  for(const auto& p:pillar.records()[0].points)check(p.y_m>.79 && p.y_m<1.21,"support beyond pillar edges");
}
void retained_partial_planes() {
  for (bool with_ground : {false,true}) {
    auto surfaces=scene();
    surfaces.surfaces.erase(surfaces.surfaces.begin()+(with_ground?1:2));
    slam::StructuralReferenceTracker tracker;
    confirm(tracker,surfaces);
    check(tracker.records().size()==1,"two independently measured planes did not persist");
    const auto& record=tracker.records().front();
    check(record.observability_rank==2 && record.planes.size()==2,"lost partial plane evidence");
    check(record.planes.front().normal[0]==1 && record.planes.front().support_cells>=6 &&
          record.planes.back().floor==with_ground,"incorrect plane role or insufficient evidence");
    for (const auto& plane:record.planes) {
      const Eigen::Vector3d normal(plane.normal.data()),center(plane.center.data());
      check(std::abs(normal.dot(center)+plane.offset_m)<1e-10,"exported plane equation and measured center disagree");
    }
    const auto& missing_axis=with_ground?Eigen::Vector3d::UnitY().eval():Eigen::Vector3d::UnitZ().eval();
    for (const auto& plane:record.planes)
      check(std::abs(Eigen::Vector3d(plane.normal.data()).dot(missing_axis))<1e-10,
            "a second wall or floor was invented to fill a missing direction");
  }
}
void intermittent_second_wall() {
  using Guide=slam::ReferenceGuidance;
  auto window=[](unsigned index){return observation(index*4);}; // disjoint 2 s windows
  const auto corner=scene();
  auto floor_wall=corner;floor_wall.surfaces.erase(floor_wall.surfaces.begin()+1);
  auto weak=corner;weak.surfaces[1].area_m2=.4F;
  // The broad fragment can guide the operator before any eligible vote.
  slam::StructuralReferenceTracker tracker;
  tracker.consume(window(0),weak);
  check(tracker.status().guidance==Guide::SecondWall && tracker.status().secondary_views==0 &&
        tracker.status().guidance_target && (*tracker.status().guidance_target)[1]==2,
        "weak perpendicular patch did not provide measured aim without a vote");
  tracker.consume(window(1),corner);
  tracker.consume(window(2),corner);
  tracker.consume(window(3),floor_wall);
  check(tracker.status().guidance==Guide::SecondWall && tracker.status().secondary_views==2 &&
        tracker.status().guidance_target_timestamp_ns==window(1).pose.timestamp.nanoseconds,
        "missing secondary reset votes or published a current timestamp on an old target");
  tracker.consume(window(4),corner);
  check(tracker.records().size()==1 && tracker.records()[0].observability_rank==3 &&
        tracker.records()[0].planes.size()==3 && tracker.status().guidance==Guide::None,
        "three nonconsecutive windows did not complete a stable reference");
  // All points carry their window identity. The final window has no secondary.
  slam::StructuralReferenceTracker last_missing;
  for(unsigned i=0;i<5;++i) {
    auto o=window(i);
    for(auto& p:o.points)p.reflectivity=uint8_t(i+1);
    last_missing.consume(o,i==1||i==4?floor_wall:corner);
  }
  check(last_missing.records().size()==1 && last_missing.records()[0].observability_rank==3,
        "last missing window discarded matched secondary");
  std::array<bool,5> support{};
  for(const auto& p:last_missing.records()[0].points)
    if(std::abs(p.y_m-2)<1e-5 && p.x_m>-.8 && p.z_m>0) support.at(p.reflectivity-1)=true;
  check(support==std::array<bool,5>{true,false,true,true,false},
        "secondary support did not come from exactly its three matched windows");

  slam::StructuralReferenceTracker extending;
  for(unsigned i=0;i<5;++i)extending.consume(window(i),i==1||i==3?corner:floor_wall);
  check(extending.records().size()==1 && extending.records()[0].observability_rank==2 &&
        extending.status().secondary_views==2,"partial did not preserve pending votes");
  const auto original_anchor=extending.records()[0].capture_pose.timestamp.nanoseconds;
  extending.consume(window(5),floor_wall);
  extending.consume(window(6),corner);
  check(extending.records().size()==1 && extending.records()[0].observability_rank==3 &&
        extending.records()[0].capture_pose.timestamp.nanoseconds==original_anchor,
        "continued capture did not complete the original partial anchor");

  // The newly visible floor can start the upgrade even when the previous
  // second wall is outside this first window. It must be reidentified later.
  slam::StructuralReferenceTracker find_floor;
  auto two_walls=corner;two_walls.surfaces.pop_back();
  for(unsigned i=0;i<5;++i)find_floor.consume(window(i),two_walls);
  check(find_floor.records().size()==1 && find_floor.status().guidance==Guide::Floor,
        "missing floor not requested for a two-wall reference");
  auto floor_anchor=find_floor.records()[0].capture_pose.timestamp.nanoseconds;
  for(unsigned i=5;i<10;++i)find_floor.consume(window(i),floor_wall);
  check(find_floor.status().guidance==Guide::SecondWall && find_floor.records()[0].observability_rank==2,
        "stable new floor left the operator looking for the already visible floor");
  for(unsigned i=10;i<13;++i)find_floor.consume(window(i),corner);
  check(find_floor.records().size()==1 && find_floor.records()[0].observability_rank==3 &&
        find_floor.records()[0].capture_pose.timestamp.nanoseconds==floor_anchor,
        "adding the stable floor did not complete the same two-wall reference");

  slam::StructuralReferenceTracker other_room;
  for(unsigned i=0;i<5;++i)other_room.consume(window(i),floor_wall);
  auto elevated=corner;
  elevated.surfaces.back().origin[2]+=.3F;
  for(auto& v:elevated.surfaces.back().vertices)v[2]+=.3F;
  for(unsigned i=5;i<10;++i) {
    auto o=window(i);
    for(auto& p:o.points)if(std::abs(p.z_m+1)<1e-6)p.z_m+=.3;
    other_room.consume(o,elevated);
  }
  check(other_room.records().size()==1 && other_room.records()[0].observability_rank==2 &&
        other_room.status().message.find("no coincide")!=std::string::npos,
        "upgrade merged a new floor height into a saved partial reference");

  // A narrow patch on the same infinite plane but with no shared measured cells.
  auto strip=corner;
  const auto narrow=[](geometry::Surface& s, float x) {
    s.origin[0]=x;s.area_m2=.9;
    s.vertices={{x-.15F,2,-1},{x+.15F,2,-1},{x+.15F,2,2},{x-.15F,2,2}};
  };
  narrow(strip.surfaces[1],0);
  auto displaced=strip;narrow(displaced.surfaces[1],.65F);
  slam::StructuralReferenceTracker mixed;
  for(unsigned i=0;i<5;++i)mixed.consume(window(i),i==0||i==2?strip:i==4?displaced:floor_wall);
  check(mixed.records().size()==1 && mixed.records()[0].observability_rank==2 &&
        mixed.status().secondary_views==1,"disjoint coplanar pillar faces pooled their evidence");
  auto section=[&](float left,float right) {
    auto s=corner;
    auto& face=s.surfaces[1];
    face.area_m2=(right-left)*3;face.origin[0]=(left+right)*.5F;
    face.vertices={{left,2,-1},{right,2,-1},{right,2,2},{left,2,2}};
    return s;
  };
  slam::StructuralReferenceTracker split;
  split.consume(window(0),section(-.65F,.65F));
  split.consume(window(1),section(-.65F,-.08F));
  check(split.status().secondary_views==2,"first half of large surface did not overlap the seed");
  split.consume(window(2),floor_wall);
  split.consume(window(3),section(.08F,.65F));
  split.consume(window(4),floor_wall);
  check(split.records().size()==1 && split.records()[0].observability_rank==2 &&
        split.status().secondary_views==1,"opposite ends of a seed counted as three mutually coincident views");
  slam::StructuralReferenceTracker insufficient;
  for(unsigned i=0;i<5;++i) {
    auto o=window(i);
    std::erase_if(o.points,[](const auto& p){return p.y_m>1.95;});
    insufficient.consume(o,corner);
  }
  check(insufficient.records().size()==1 && insufficient.records()[0].observability_rank==2,
        "plane labels without spatially distributed returns added a dimension");

  slam::StructuralReferenceTracker aiming;
  aiming.consume(window(0),floor_wall);aiming.consume(window(1),corner);
  aiming.pause(window(1).pose.timestamp.nanoseconds+100'000'000,slam::ReferenceMotionIssue::AngularSpeed);
  check(!aiming.status().guidance_target,"stale direction survived a moving sensor");
  for(unsigned i=2;i<=5;++i) {
    auto o=window(i);o.pose.qw=std::cos(.4);o.pose.qz=std::sin(.4);  // 46° in place
    aiming.consume(o,corner);
    if(i==2) check(aiming.status().held_seconds==2 && aiming.status().secondary_views==2,
        "guided turn did not resume verified sector, or moving time was credited");
  }
  check(aiming.records().size()==1 && aiming.records()[0].observability_rank==3,
        "guided turn could not finish the reference");
}
void verified_tracking_recovery() {
  const auto region=scene();
  auto original=[](uint64_t tick) {
    auto o=observation(tick);
    o.pose.timestamp.source=timesync::ClockSource::Unsynchronized;
    return o;
  };
  auto continued=[&](uint64_t tick) {
    auto o=original(tick);
    o.pose.segment_id=2;o.pose.x_m=.1;
    return o;
  };
  auto pending=[&] {
    slam::StructuralReferenceTracker result;
    for(uint64_t i=0;i<=6;++i)result.consume(original(i),region);
    result.pause(original(7).pose.timestamp.nanoseconds,slam::ReferenceMotionIssue::FrameGap);
    return result;
  };
  auto tracker=pending();
  tracker.resume_local_tracking(continued(8).pose);
  check(tracker.status().held_seconds==3 && tracker.status().stage==slam::ReferenceStage::Candidate,
        "recovering inside sector counted an unobserved interval");
  tracker.consume(continued(13),region);
  check(tracker.status().held_seconds==3 && tracker.status().stage==slam::ReferenceStage::Holding,
        "verified local tracking recovery did not resume geometric evidence");
  for(uint64_t i=14;i<=23;++i)tracker.consume(continued(i),region);
  check(tracker.records().size()==1 && tracker.records()[0].capture_pose.segment_id==2,
        "revalidated geometry after a tracking interruption did not confirm");
  tracker=pending();
  tracker.resume_local_tracking(continued(8).pose);
  tracker.consume(continued(13),scene(false));
  check(tracker.status().held_seconds==0 && tracker.records().empty(),
        "recovering position without matching planes retained evidence");
  for(unsigned condition=0;condition<3;++condition) {
    tracker=pending();auto recovered=continued(9).pose;
    if(condition==0)recovered.x_m+=1;
    if(condition==1)recovered.timestamp.source=timesync::ClockSource::Gps;
    if(condition==2)recovered.timestamp.nanoseconds+=20'000'000'000ULL;
    tracker.resume_local_tracking(recovered);
    check(tracker.status().reference_id==0 && tracker.status().held_seconds==0 &&
          tracker.status().stage==slam::ReferenceStage::Searching,"different or expired recovery reused candidate");
  }
  tracker=pending();tracker.consume(continued(10),region);
  check(tracker.status().held_seconds==0,"unverified segment change inherited candidate evidence");
}
}
int main() {
  primary_plane_needs_measured_support();
  current_wall_support();
  handheld_imu_limits();paused_candidates();measured_face_limit();retained_partial_planes();verified_tracking_recovery();intermittent_second_wall();
  slam::StructuralReferenceTracker t;confirm(t,scene());
  check(t.records().size()==1,"stable corner did not confirm");
  const auto& r=t.records()[0];check(r.observability_rank==3,"corner not rank three");
  check(t.status().held_seconds==t.status().required_seconds,"saved reference did not finish stability bar");
  check(r.independent_observations>=16 && r.points.size()>3000,"independent observations not accumulated");
  slam::StructuralReferenceTracker insufficient;
  for (uint64_t tick=0;tick<=16;++tick) {
    auto incomplete=observation(tick);
    incomplete.points.assign(500,{.x_m=-2,.y_m=0,.z_m=.2});
    insufficient.consume(incomplete,scene());
  }
  check(insufficient.records().empty() && insufficient.status().message.find("puntos medidos")!=std::string::npos,
        "a saved reference claimed unrepresented planes, or the rejection had no reason");
  const Eigen::Map<const Eigen::Matrix3d> axes(r.axes.data());
  check((axes.transpose()*axes-Eigen::Matrix3d::Identity()).norm()<1e-10 && axes.determinant()>.999,"frame not right handed");
  check(std::abs(r.origin[0]+2)<1e-9,"frame origin not on measured wall");
  t.consume(observation(17),scene());check(t.status().stage==slam::ReferenceStage::Revisit,"no revisit");
  t.invalidate();check(t.records().size()==1 && t.status().held_seconds==0,"loss erased frame or retained hold");
  slam::StructuralReferenceTracker partial;confirm(partial,scene(false));
  check(partial.records().size()==1 && partial.records()[0].observability_rank==1,"single wall claimed full frame");
  auto original_origin=partial.records()[0].origin;
  const auto original_pose=partial.records()[0].capture_pose;
  const auto original_offset=partial.records()[0].wall_offset_m;
  auto upgrade_scene=scene();upgrade_scene.surfaces[0].origin[0]-=.02F;
  for(auto& v:upgrade_scene.surfaces[0].vertices)v[0]-=.02F;
  confirm(partial,upgrade_scene,17);
  check(partial.records().size()==1 && partial.records()[0].observability_rank==3,"partial frame did not upgrade");
  check(partial.records()[0].origin==original_origin,"upgrade moved measurement origin");
  check(partial.records()[0].wall_offset_m==original_offset &&
        partial.records()[0].capture_pose.timestamp.nanoseconds==original_pose.timestamp.nanoseconds,
        "upgrade changed anchor plane/time and would corrupt offline control transform");
  check(partial.records()[0].support_updated_timestamp_ns>original_pose.timestamp.nanoseconds,
        "upgrade did not retain separate support timestamp");
  auto upstairs_scene=scene();
  for(auto& s:upstairs_scene.surfaces) {s.origin[2]+=3;for(auto& v:s.vertices)v[2]+=3;}
  for(uint64_t i=34;i<=50;++i) {
    auto o=observation(i);o.pose.z_m+=3;for(auto& p:o.points)p.z_m+=3;
    partial.consume(o,upstairs_scene);
  }
  check(partial.records().size()==2 && partial.records()[1].id==2,
        "coplanar wall on another floor was mistaken for a revisit");
  slam::StructuralReferenceTracker moving;
  for(uint64_t i=0;i<40;++i)moving.consume(observation(i,false),scene());
  check(moving.records().empty(),"moving IMU confirmed reference");
  slam::StructuralReferenceTracker fluctuating_areas;
  for(uint64_t i=0;i<=16;++i) {
    auto s=scene();s.surfaces[1].area_m2=(i%2)?13.F:11.F;
    fluctuating_areas.consume(observation(i),s);
  }
  check(fluctuating_areas.records().size()==1,"changing visible area switched otherwise stable walls");
  slam::StructuralReferenceTracker duplicate;
  for(int i=0;i<40;++i)duplicate.consume(observation(1),scene());
  check(duplicate.records().empty(),"repeated timestamp confirmed reference");
  slam::StructuralReferenceTracker missing;
  for(uint64_t i=0;i<=16;++i)missing.consume(observation(i),scene(i!=8));
  check(missing.records().size()==1 && missing.records()[0].observability_rank==2 &&
        std::none_of(missing.records()[0].planes.begin(),missing.records()[0].planes.end(),[](const auto& p){return p.floor;}),
        "missing floor was treated as persistent or verified secondary was dropped");
  slam::StructuralReferenceTracker changed;
  for(uint64_t i=0;i<=16;++i) {
    auto s=scene();if(i>=8) {s.surfaces[0].origin[0]-=.2;for(auto& v:s.surfaces[0].vertices)v[0]-=.2;}
    changed.consume(observation(i),s);
  }
  check(changed.records().empty(),"moving wall confirmed reference");
  slam::StructuralReferenceTracker stale;
  for(uint64_t i=0;i<12;++i)stale.consume(observation(i),scene());
  for(uint64_t i=50;i<58;++i)stale.consume(observation(i),scene());
  check(stale.records().empty(),"data gap reused stationary interval");
  slam::StructuralReferenceTracker nearby;confirm(nearby,scene());
  auto shifted_wall=scene(false);
  shifted_wall.surfaces[0].origin[0]-=.5F;
  for(auto& v:shifted_wall.surfaces[0].vertices)v[0]-=.5F;
  for(uint64_t i=17;i<=40;++i) {
    nearby.consume(observation(i),shifted_wall);
    check(nearby.status().stage==slam::ReferenceStage::Candidate && nearby.status().held_seconds==0,
          "blocked nearby reference displayed creation progress");
  }
  check(nearby.records().size()==1,"nearby candidate created a duplicate reference");
  slam::StructuralReferenceTracker full;
  for(uint64_t index=0;index<=64;++index) {
    auto s=scene();const float shift=float(index*10);
    for(auto& surface:s.surfaces) {
      surface.origin[0]+=shift;surface.origin[1]+=shift;
      for(auto& v:surface.vertices) {v[0]+=shift;v[1]+=shift;}
    }
    for(uint64_t tick=0;tick<=16;++tick) {
      auto o=observation(index*17+tick);o.pose.x_m+=shift;o.pose.y_m+=shift;
      for(auto& p:o.points) {p.x_m+=shift;p.y_m+=shift;}
      full.consume(o,s);
      if(index==64)check(full.status().held_seconds==0 && full.status().stage==slam::ReferenceStage::Candidate,
                        "record limit displayed a progressing/full creation bar");
    }
    check(full.records().size()==std::min<size_t>(index+1,64),"record-limit fixture did not fill references");
  }
  slam::StructuralReferenceTracker no_gravity;
  for(uint64_t i=0;i<40;++i){auto o=observation(i);o.gravity_aligned=false;no_gravity.consume(o,scene());}
  check(no_gravity.records().empty(),"unverified gravity confirmed frame");
  // Exercise the actual extractor and background service with nonoverlapping
  // multi-scan windows, not only the tracker's hand-supplied plane fixtures.
  slam::StructuralReferenceService service(true);
  std::vector<slam::MapPoint> dense;
  for(int a=-20;a<=20;++a)for(int b=-20;b<=20;++b) {
    const double u=a*.06,v=b*.06;
    dense.push_back({.x_m=-2,.y_m=u,.z_m=v+.3});
    dense.push_back({.x_m=u,.y_m=2,.z_m=v+.3});
    dense.push_back({.x_m=u,.y_m=v,.z_m=-1});
  }
  for(uint64_t tick=0;tick<=104;++tick) {
    auto o=observation(0);o.pose.timestamp.nanoseconds=1'000'000'000ULL+tick*100'000'000ULL;
    service.submit(dense,o.pose,true,true);
    if((tick+1)%21==0) {
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      while(service.status().timestamp_ns<o.pose.timestamp.nanoseconds && std::chrono::steady_clock::now()<deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      check(service.status().timestamp_ns==o.pose.timestamp.nanoseconds,"reference worker did not process full window");
      check(service.status().reference_id==1,"first and subsequent geometry windows must identify the prospective reference");
      std::cerr<<"worker t="<<tick<<" stage="<<unsigned(service.status().stage)<<" held="<<service.status().held_seconds
               <<" rank="<<service.status().observability_rank
               <<" message="<<service.status().message<<'\n';
      if(tick<104)check(service.records().empty(),"worker confirmed before eight seconds of independent evidence");
    }
  }
  service.finish();
  check(service.records().size()==1 && service.records()[0].observability_rank==3,
        "actual dense scan extractor never confirmed stationary corner");
  check(service.records()[0].independent_observations==5,"multi-scan windows were counted more than once");
  slam::StructuralReferenceService interrupted(true);
  for(uint64_t tick=0;tick<42;++tick) {
    auto o=observation(0);o.pose.timestamp.nanoseconds=1'000'000'000ULL+tick*100'000'000ULL;
    interrupted.submit(dense,o.pose,true,true);
    if((tick+1)%21==0) {
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      while(interrupted.status().timestamp_ns<o.pose.timestamp.nanoseconds && std::chrono::steady_clock::now()<deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      check(interrupted.status().timestamp_ns==o.pose.timestamp.nanoseconds,"interrupt fixture worker stalled");
    }
  }
  check(interrupted.status().held_seconds>0,"interrupt fixture never accumulated stability");
  auto motion=observation(0);motion.pose.timestamp.nanoseconds=5'200'000'000ULL;
  interrupted.submit(dense,motion.pose,false,true);
  check(interrupted.status().held_seconds>0 && interrupted.status().stage==slam::ReferenceStage::Candidate &&
        interrupted.status().timestamp_ns==motion.pose.timestamp.nanoseconds,
        "motion did not immediately pause the pending reference");
  interrupted.finish();
  check(interrupted.records().empty(),"interrupted reference was saved");
  std::cout<<"Structural references: stability, independent timestamps, rank, upgrade, invalidation passed\n";
}
