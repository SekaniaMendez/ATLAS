#include "../apps/slam_demo/SyntheticRoom.hpp"
#include "../apps/common/SlamAppSupport.hpp"
#include "../core/slam/src/DirectionalMapView.hpp"
#include "../core/slam/src/CameraPreviewArchive.hpp"
#include "StorageTestSupport.hpp"
#include <atlas/storage/VoxelMapArchive.hpp>
#include <Eigen/Geometry>
#include <iostream>
#include <sstream>

namespace {
using namespace atlas::slam;
std::string text(const std::filesystem::path& path) {
  std::ifstream file(path); REQUIRE(file.good());
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}
void coverage_and_removal() {
  SparseVoxelMap map({.voxel_size_m=.1,.max_samples_per_voxel=1});
  DirectionalMapView view(true);
  const MapPoint front{.x_m=-1.01,.y_m=.01,.z_m=.02,.reflectivity=75,
      .rgb={0,0,0},.has_color=true,.color_timestamp_ns=123};
  const MapPoint back{.x_m=1.01,.y_m=.01,.z_m=.02,.reflectivity=91};
  const std::vector<MapPoint> visible{front};
  view.observe(map,visible); REQUIRE(view.size(map)==0); // candidates cannot leak
  REQUIRE(map.insert(front)==VoxelInsertResult::Inserted);
  REQUIRE(map.insert(back)==VoxelInsertResult::Inserted);
  view.apply_changes(map,map.take_changes()); view.observe(map,visible);
  REQUIRE(view.size(map)==1); REQUIRE(view.contains(map,front)); REQUIRE(!view.contains(map,back));
  auto copy=view.snapshot(map);
  REQUIRE(copy.voxel_count()==1);
  const auto& point=copy.find_at(front)->samples.back();
  REQUIRE(point.x_m==front.x_m && point.has_color && point.rgb==front.rgb && point.color_timestamp_ns==123);
  // Revisit from behind retains coverage and uses the actual current sample.
  auto newer=front; newer.x_m-=.01; newer.rgb={12,34,56};
  REQUIRE(map.insert(newer)==VoxelInsertResult::Inserted);
  view.apply_changes(map,map.take_changes());
  REQUIRE(view.size(map)==1 && view.snapshot(map).find_at(newer)->samples.back().rgb==newer.rgb);
  REQUIRE(map.erase(*map.voxel_key_for(front)));
  view.apply_changes(map,map.take_changes()); REQUIRE(view.size(map)==0);
  REQUIRE(map.insert(front)==VoxelInsertResult::Inserted);
  view.apply_changes(map,map.take_changes()); REQUIRE(view.size(map)==0); // no inherited visibility
  view.observe(map,visible); REQUIRE(view.size(map)==1);
  map.clear(); view.apply_changes(map,map.take_changes()); REQUIRE(view.size(map)==0);
}
void rgb_snapshot_keeps_archive() {
  SparseVoxelMap map({.voxel_size_m=.1,.max_samples_per_voxel=1});
  std::vector<MapPoint> points{{.x_m=-2.01},{.x_m=2.01}};
  for (auto p:points) REQUIRE(map.insert(p)==VoxelInsertResult::Inserted);
  DirectionalMapView view(true); view.apply_changes(map,map.take_changes());
  view.observe(map,std::span<const MapPoint>(points).first(1));
  CameraRgbArchive archive;
  const std::vector<ProjectedCameraColor> colors{{.point_index=0,.rgb={0,0,0},.camera_timestamp_ns=1},
      {.point_index=1,.rgb={255,20,30},.camera_timestamp_ns=2}};
  archive.update(map,points,colors); REQUIRE(archive.size()==2);
  const auto output=view.snapshot(map);
  size_t count=0;
  archive.for_each(output,false,[&](const MapPoint& p){++count;REQUIRE(p.x_m<0 && p.has_color && p.rgb==points[0].rgb);});
  REQUIRE(count==1 && archive.size()==2);
  count=0; archive.for_each(map,false,[&](const MapPoint&){++count;}); REQUIRE(count==2);
}
void sparse_coverage_tracks_partial_block_removal() {
  SparseVoxelMap map({.voxel_size_m = .125, .max_samples_per_voxel = 1});
  DirectionalMapView view(true);
  std::vector<MapPoint> points;
  // Exercise all eight bit words of a block and negative block addressing.
  for (int z = -8; z < 0; ++z) for (int x : {-8, -1})
    points.push_back({.x_m = (x + .5) * .125, .y_m = -.0625, .z_m = (z + .5) * .125});
  for (const auto& point : points) REQUIRE(map.insert(point) == VoxelInsertResult::Inserted);
  view.apply_changes(map, map.take_changes());
  view.observe(map, points); view.observe(map, points);
  REQUIRE(view.size(map) == points.size());
  const MapPoint unseen{.x_m = -.4375, .y_m = -.0625, .z_m = -.0625};
  REQUIRE(map.insert(unseen) == VoxelInsertResult::Inserted);
  REQUIRE(map.erase(*map.voxel_key_for(points[0])));
  REQUIRE(map.erase(*map.voxel_key_for(points[9])));
  view.apply_changes(map, map.take_changes());
  REQUIRE(view.size(map) == points.size() - 2 && !view.contains(map, unseen));
  for (size_t i = 0; i < points.size(); ++i)
    REQUIRE(view.contains(map, points[i]) == (i != 0 && i != 9));
  REQUIRE(view.snapshot(map).voxel_count() == points.size() - 2);
  std::vector<MapPoint> expected, actual;
  for (const auto& [key, block] : map.blocks()) {
    (void)key;
    for (const auto& voxel : block.voxels)
      if (!voxel.samples.empty() && view.contains(map, voxel.samples.back()))
        expected.push_back(voxel.samples.back());
  }
  view.for_each(map, [&](const auto& point) { actual.push_back(point); });
  REQUIRE(actual.size() == expected.size());
  for (size_t i = 0; i < actual.size(); ++i)
    REQUIRE(actual[i].x_m == expected[i].x_m && actual[i].y_m == expected[i].y_m &&
            actual[i].z_m == expected[i].z_m);
  for (const auto& point : points) (void)map.erase(*map.voxel_key_for(point));
  REQUIRE(map.erase(*map.voxel_key_for(unseen)));
  view.apply_changes(map, map.take_changes());
  REQUIRE(view.size(map) == 0);
  for (const auto& point : points) REQUIRE(map.insert(point) == VoxelInsertResult::Inserted);
  view.apply_changes(map, map.take_changes());
  REQUIRE(view.size(map) == 0);
}
void native_view_before_world_transform() {
  atlas::demo::SlamDemoConfig simulation;
  simulation.scan_count=7; simulation.points_per_scan=4200;
  simulation.stationary_duration_ns=2'000'000'000;
  simulation.initial_pitch_rad=.5;
  atlas::demo::SyntheticRoom room(simulation);
  VoxelSlamConfig config; config.temporal_canvas.enabled=false;
  config.output_view_mask.enabled=true;
  VoxelSlamEngine engine(config); room.feed(engine); engine.finish();
  const auto poses=engine.trajectory(); REQUIRE(!poses.empty());
  const auto& pose=poses.front();
  const Eigen::Quaterniond inverse=Eigen::Quaterniond(pose.qw,pose.qx,pose.qy,pose.qz).conjugate();
  bool positive_world_x=false;
  for(const auto& p:engine.map_points(1000000)) {
    const auto native=inverse*(Eigen::Vector3d(p.x_m,p.y_m,p.z_m)-Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m));
    REQUIRE(native.x()<.03); // small registration noise, not a global-X crop
    positive_world_x=positive_world_x || p.x_m>.2;
  }
  REQUIRE(positive_world_x);
}
void engine_output_independent_of_tracking() {
  atlas::demo::SlamDemoConfig simulation;
  simulation.scan_count=22; simulation.points_per_scan=4200;
  simulation.initial_roll_rad=.2; simulation.yaw_rate_rad_s=.45;
  atlas::demo::SyntheticRoom room(simulation);
  VoxelSlamConfig config;
  config.camera_preview.enabled=true;
  config.camera_preview.clock_uncertainty_ns=0;
  config.camera_preview.lidar_clock=atlas::timesync::ClockSource::Unsynchronized;
  config.camera_preview.valid_for_ns=60'000'000'000;
  config.camera_preview.expected_rotation={1,0,0,0,1,0,0,0,1};
  config.camera_preview.persist_colors_for_export=true; // full/RGB-only exports without images
  VoxelSlamEngine all(config); room.feed(all); all.finish();
  config.output_view_mask.enabled=true;
  VoxelSlamEngine front(config); room.feed(front); front.finish();
  REQUIRE(all.stats().map_voxels>1000);
  REQUIRE(front.stats().map_voxels==all.stats().map_voxels);
  REQUIRE(front.stats().scans_rejected==all.stats().scans_rejected);
  const auto a=all.trajectory(),b=front.trajectory(); REQUIRE(a.size()==b.size() && a.size()>10);
  for(size_t i=0;i<a.size();++i) {
    REQUIRE(a[i].timestamp.nanoseconds==b[i].timestamp.nanoseconds);
    REQUIRE(a[i].x_m==b[i].x_m && a[i].y_m==b[i].y_m && a[i].z_m==b[i].z_m);
    REQUIRE(a[i].qx==b[i].qx && a[i].qy==b[i].qy && a[i].qz==b[i].qz && a[i].qw==b[i].qw);
  }
  const auto visible=front.map_points(1000000);
  REQUIRE(!visible.empty() && visible.size()<all.map_points(1000000).size());
  REQUIRE(front.preview_map_points(1000000).size()==visible.size());
  TempDirectory temp;
  front.save_map(temp.path/"map"); front.export_ply(temp.path/"map.ply");
  front.export_full_rgb_ply(temp.path/"full.ply"); front.export_preview_ply(temp.path/"rgb.ply");
  const auto loaded=atlas::storage::VoxelMapArchive::load(temp.path/"map");
  REQUIRE(loaded.voxel_count()==visible.size());
  for(const auto& p:visible) {
    const auto* v=loaded.find_at(p); REQUIRE(v && v->samples.back().x_m==p.x_m);
  }
  const auto header="element vertex "+std::to_string(visible.size())+"\n";
  REQUIRE(text(temp.path/"map.ply").find(header)!=std::string::npos);
  REQUIRE(text(temp.path/"full.ply").find(header)!=std::string::npos);
  REQUIRE(text(temp.path/"rgb.ply").find("element vertex 0\n")!=std::string::npos);
  const auto report=text(temp.path/"map"/"slam_session.txt");
  REQUIRE(report.find("output_view_mask_enabled=1\n")!=std::string::npos);
  REQUIRE(report.find("output_map_voxels="+std::to_string(visible.size())+"\n")!=std::string::npos);
  std::cout<<"independent tracking: "<<a.size()<<" poses, "<<all.stats().map_voxels
           <<" internal / "<<visible.size()<<" output voxels\n";
}
void empty_output_keeps_trajectory() {
  atlas::demo::SlamDemoConfig simulation;simulation.scan_count=12;simulation.points_per_scan=4200;
  atlas::demo::SyntheticRoom room(simulation);
  VoxelSlamConfig config;config.output_view_mask.enabled=true;
  config.output_view_mask.forward_yaw_degrees=123.456789;
  config.output_view_mask.horizontal_fov_degrees=.000001;
  VoxelSlamEngine engine(config);room.feed(engine);engine.finish();
  REQUIRE(engine.stats().map_voxels>0 && engine.map_points(1).empty());
  TempDirectory temp;atlas::apps::SlamOutputPaths paths;
  paths.map=temp.path/"map";paths.ply=temp.path/"map.ply";
  paths.trajectory=temp.path/"poses.csv";paths.session_report=temp.path/"session.txt";
  paths.references=temp.path/"references.json";
  paths.validate(true);paths.save(engine);
  REQUIRE(!std::filesystem::exists(paths.map) && !std::filesystem::exists(paths.ply));
  REQUIRE(std::filesystem::file_size(paths.trajectory)>100);
  REQUIRE(std::filesystem::is_regular_file(paths.references));
}
}
int main() {
  try { coverage_and_removal();rgb_snapshot_keeps_archive();sparse_coverage_tracks_partial_block_removal();native_view_before_world_transform();engine_output_independent_of_tracking();empty_output_keeps_trajectory(); }
  catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
