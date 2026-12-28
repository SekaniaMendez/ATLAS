#include "StorageTestSupport.hpp"
#include "CameraColorizer.hpp"
#include "CameraPreview.hpp"
#include "DirectionalMapView.hpp"
#include "TemporalCanvas.hpp"
#include "../apps/common/SlamAppSupport.hpp"
#include "../apps/slam_demo/SyntheticRoom.hpp"
#include <atlas/storage/VoxelMapArchive.hpp>
#include <iostream>
#include <sstream>
#include <thread>

using namespace atlas;
namespace {
constexpr uint64_t time_ns = 1'000'000'000;
slam::CameraFusionConfig configuration() {
  slam::CameraFusionConfig c;
  c.clock_alignment_verified = true; c.clock_uncertainty_ns = 1'000'000;
  c.lidar_clock = timesync::ClockSource::Unsynchronized;
  return c;
}
sensors::CameraRgbFrame image(uint64_t timestamp = time_ns) {
  sensors::CameraRgbFrame f;
  f.timestamp_ns = timestamp; f.width = 8; f.height = 8;
  f.intrinsics = {4, 4, 4, 4};
  f.camera_from_lidar_rotation = {1,0,0,0,1,0,0,0,1};
  f.calibration_verified = f.tracking_normal = true;
  f.rgb.resize(8*8*3);
  for (size_t y = 0; y < 8; ++y) for (size_t x = 0; x < 8; ++x) {
    const size_t i = (y*8+x)*3;
    f.rgb[i] = uint8_t(x*20); f.rgb[i+1] = uint8_t(y*20); f.rgb[i+2] = 25;
  }
  return f;
}
void projection_guards() {
  auto c = configuration(); c.depth_cell_pixels = 1;
  slam::CameraColorizer color(c);
  REQUIRE(color.submit(image())); REQUIRE(!color.submit(image()));
  std::vector<sensors::LidarPoint> p{{.x_m=0,.y_m=0,.z_m=-2},
      {.x_m=0,.y_m=0,.z_m=-4}, {.x_m=0,.y_m=0,.z_m=2},
      {.x_m=0,.y_m=1,.z_m=-2}, {.x_m=20,.y_m=0,.z_m=-2}};
  REQUIRE(color.colorize(p, {time_ns, c.lidar_clock}) == 2);
  REQUIRE(p[0].rgb == std::array<uint8_t,3>{80,80,25});
  REQUIRE(p[3].rgb == std::array<uint8_t,3>{80,40,25}); // top-row-first, Y up
  REQUIRE(!p[1].has_color && !p[2].has_color && !p[4].has_color);
  REQUIRE(color.colorize(p, {time_ns+14'000'001,c.lidar_clock}) == 0);
  REQUIRE(color.colorize(p, {time_ns,timesync::ClockSource::Ptp}) == 0);
  p[0].offset_ns = 100'000'000; p[3].offset_ns = 0;
  REQUIRE(color.colorize(p, {time_ns,c.lidar_clock}, time_ns-100'000'000) == 1);
  c.phone_to_lidar_offset_ns = -100'000'000;
  slam::CameraColorizer offset(c); REQUIRE(offset.submit(image(time_ns+100'000'000)));
  REQUIRE(offset.colorize(p, {time_ns,c.lidar_clock}) == 2);
  c.phone_to_lidar_offset_ns = INT64_MIN;
  slam::CameraColorizer underflow(c); REQUIRE(underflow.submit(image()));
  REQUIRE(underflow.colorize(p, {time_ns,c.lidar_clock}) == 0);
  c = configuration(); c.clock_alignment_verified = false;
  slam::CameraColorizer unaligned(c); REQUIRE(unaligned.submit(image()));
  REQUIRE(unaligned.colorize(p, {time_ns,c.lidar_clock}) == 0);
  for (bool tracking : {false,true}) {
    auto f = image(); f.tracking_normal = tracking; f.calibration_verified = !tracking;
    slam::CameraColorizer invalid(configuration()); REQUIRE(invalid.submit(f));
    REQUIRE(invalid.colorize(p, {time_ns,c.lidar_clock}) == 0);
  }
  auto rig_frame = image();
  rig_frame.camera_from_lidar_rotation = {0,0,-1,0,-1,0,-1,0,0};
  rig_frame.camera_from_lidar_translation = {.075,-.025,-.031};
  slam::CameraColorizer rig(configuration()); REQUIRE(rig.submit(rig_frame));
  std::vector<sensors::LidarPoint> rig_point{{.x_m=1.969F,.y_m=-.825F,.z_m=-.125F}};
  REQUIRE(rig.colorize(rig_point,{time_ns,c.lidar_clock}) == 1);
  REQUIRE(rig_point[0].rgb == std::array<uint8_t,3>{80,40,25});
  auto bad = image(); bad.rgb.pop_back(); REQUIRE(!color.submit(bad));
  bad = image(); bad.camera_from_lidar_rotation[0] = -1; REQUIRE(!color.submit(bad));
  bad = image(); bad.intrinsics[0] = 0; REQUIRE(!color.submit(bad));
  bad = image(); bad.width = UINT32_MAX; REQUIRE(!color.submit(bad));
}
void color_delays_candidates_only() {
  slam::SparseVoxelMap canvas({.voxel_size_m=.125, .max_samples_per_voxel=1});
  slam::SparseVoxelMap matching({.voxel_size_m=.5, .max_samples_per_voxel=8});
  slam::TemporalCanvas temporal({});
  uint64_t t = time_ns;
  slam::MapPoint p{.x_m=2.0625,.y_m=.0625,.z_m=.0625,.rgb={200,40,40},.has_color=true};
  auto step = [&](uint64_t exposure) {
    p.color_timestamp_ns = exposure;
    const std::vector<slam::RayObservation> rays{{{.x_m=.0625,.y_m=.0625,.z_m=.0625},p}};
    temporal.update(t += 100'000'000,rays,true,canvas,matching);
  };
  step(1); step(2);
  p.rgb = {40,40,200}; step(3);
  REQUIRE(canvas.voxel_count() == 0 && temporal.stats().color_conflicts == 1);
  for (int i=0;i<5;++i) step(3); // repeated image is not independent evidence
  REQUIRE(canvas.voxel_count() == 0);
  p.rgb = {20,20,100}; step(4); // uniform exposure change is not a color change
  REQUIRE(canvas.voxel_count() == 0 && temporal.stats().color_conflicts == 1);
  step(5); REQUIRE(canvas.voxel_count() == 1);
  const auto original = canvas.find_at(p)->samples[0].rgb;
  for (uint64_t i=6;i<12;++i) { p.rgb = i%2 ? std::array<uint8_t,3>{200,40,40} : std::array<uint8_t,3>{40,200,40}; step(i); }
  REQUIRE(canvas.voxel_count() == 1 && canvas.find_at(p)->samples[0].rgb == original);
  REQUIRE(temporal.stats().cleared_cells == 0);
  p.x_m = 4.0625; p.has_color = false;
  for (int i=0;i<3;++i) step(0);
  REQUIRE(!canvas.find_at({.x_m=2.0625,.y_m=.0625,.z_m=.0625}));
  REQUIRE(temporal.stats().cleared_cells == 1); // only geometric rays can clear
}
void engine_preserves_rgb() {
  demo::SlamDemoConfig simulation; simulation.scan_count = 4; simulation.points_per_scan = 4000;
  demo::SyntheticRoom room(simulation);
  slam::VoxelSlamConfig c; c.use_imu = false; c.camera_fusion = configuration();
  c.camera_fusion.maximum_wait_ns = 0;
  slam::VoxelSlamEngine engine(c);
  for (size_t i=0;i<4;++i) {
    auto scan = room.frame(i);
    auto f = image(scan.timestamp.nanoseconds + scan.duration_ns);
    REQUIRE(engine.submit_camera_image(f));
    engine.on_lidar_frame(scan); engine.wait_until_idle();
  }
  engine.finish(); REQUIRE(!engine.stats().fatal_error && engine.stats().colored_points > 0);
  auto points = engine.map_points(100'000);
  REQUIRE(std::any_of(points.begin(),points.end(),[](auto& p){return p.has_color;}));
  TempDirectory temp; engine.save_map(temp.path/"map"); engine.export_ply(temp.path/"map.ply");
  auto restored = storage::VoxelMapArchive::load(temp.path/"map");
  size_t colors=0;
  for (const auto& p : points) if (p.has_color) {
    const auto* cell = restored.find_at(p); REQUIRE(cell && cell->samples[0].rgb == p.rgb); ++colors;
  }
  REQUIRE(colors > 0);
  std::ifstream file(temp.path/"map.ply");
  std::string line;
  bool red_channel = false;
  while (std::getline(file,line) && line != "end_header")
    if (line == "property uchar red") red_channel = true;
  REQUIRE(red_channel);
  for (const auto& p : points) {
    double x,y,z;
    unsigned intensity,r,g,b,valid;
    REQUIRE(file >> x >> y >> z >> intensity >> r >> g >> b >> valid);
    REQUIRE(valid == p.has_color && intensity == p.reflectivity);
    if (valid) REQUIRE(r == p.rgb[0] && g == p.rgb[1] && b == p.rgb[2]);
  }
}

slam::CameraPreviewConfig preview_configuration() {
  slam::CameraPreviewConfig c;
  c.enabled = true; c.clock_uncertainty_ns = 16'667'000;
  c.lidar_clock = timesync::ClockSource::Unsynchronized;
  c.valid_for_ns = 60'000'000'000;
  c.expected_rotation = {1,0,0,0,1,0,0,0,1};
  return c;
}
sensors::CameraRgbFrame preview_image(uint64_t timestamp = time_ns) {
  auto frame = image(timestamp);
  frame.calibration_verified = false;
  frame.lens_matches_calibration = true;
  return frame;
}

void semantic_filter_preserves_rgb_row_alignment() {
  TempDirectory temp;
  slam::VoxelSlamConfig config;
  config.use_imu = false;
  config.temporal_canvas.enabled = false;
  config.input_voxel_size_m = config.canvas.voxel_size_m;
  config.camera_preview = preview_configuration();
  config.camera_preview.semantic_directory = temp.path;
  config.camera_preview.persist_colors_for_export = true;
  slam::VoxelSlamEngine engine(config);
  const auto scan = demo::SyntheticRoom().frame(0);
  auto frame = preview_image(scan.timestamp.nanoseconds + scan.duration_ns);
  std::fill(frame.rgb.begin(), frame.rgb.end(), 0);
  REQUIRE(engine.submit_camera_image(frame));
  engine.on_lidar_frame(scan);
  engine.wait_until_idle();

  // Reply to the single ASG1 request as if YOLO had flagged one person return.
  const auto request = temp.path / "request.bin";
  for (int i=0; i<200 && !std::filesystem::exists(request); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  std::ifstream input(request, std::ios::binary);
  uint32_t samples = 0;
  input.seekg(36); // magic, ticket, camera time, segment, width and height
  input.read(reinterpret_cast<char*>(&samples),sizeof(samples));
  REQUIRE(input && samples > 1 && samples <= scan.points.size());
  std::ofstream reply(temp.path / "response.tmp", std::ios::binary);
  const uint64_t ticket = 1;
  reply.write(reinterpret_cast<const char*>(&ticket),sizeof(ticket));
  reply.put(1);
  for (uint32_t i=1; i<samples; ++i) reply.put(0);
  reply.close();
  std::filesystem::rename(temp.path / "response.tmp",temp.path / "response.bin");
  engine.finish();
  engine.export_ply(temp.path / "measurements.ply");
  engine.export_full_rgb_ply(temp.path / "full.ply");
  engine.export_preview_ply(temp.path / "observed.ply");

  std::ifstream raw(temp.path / "measurements.ply"), full(temp.path / "full.ply"),
      observed(temp.path / "observed.ply");
  std::string line;
  for (auto* file : {&raw,&full,&observed}) {
    while (std::getline(*file,line) && line != "end_header") {}
    REQUIRE(*file);
  }
  size_t rows = 0, colored = 0;
  double x,y,z;
  unsigned intensity,r,g,b,valid;
  while (raw >> x >> y >> z >> intensity >> r >> g >> b >> valid) {
    REQUIRE(valid == 0);
    REQUIRE(std::getline(full,line));
    std::istringstream row(line);
    double fx,fy,fz;
    unsigned fi;
    REQUIRE(row >> fx >> fy >> fz >> fi >> r >> g >> b >> valid);
    REQUIRE(fx == x && fy == y && fz == z && fi == intensity);
    ++rows;
    if (valid) {
      REQUIRE(r == 0 && g == 0 && b == 0);
      std::string subset;
      REQUIRE(std::getline(observed,subset) && subset == line);
      ++colored;
    }
  }
  REQUIRE(rows + 1 == engine.stats().map_voxels);
  REQUIRE(colored + 1 == samples && colored < rows);
  REQUIRE(!std::getline(full,line) && !std::getline(observed,line));
}
void preview_projection_guards_and_expiry() {
  using Clock = std::chrono::steady_clock;
  Clock::time_point now{};
  const auto c = preview_configuration();
  slam::CameraPreviewColorizer preview(c, [&] { return now; });
  REQUIRE(preview.active()); REQUIRE(preview.submit(preview_image()));
  REQUIRE(!preview.submit(preview_image())); REQUIRE(preview.active());
  std::vector<sensors::LidarPoint> points{{.x_m=0,.y_m=0,.z_m=-2},
      {.x_m=0,.y_m=0,.z_m=-4}, {.x_m=0,.y_m=0,.z_m=2},
      {.x_m=0,.y_m=1,.z_m=-2}, {.x_m=20,.y_m=0,.z_m=-2}};
  const auto projected = preview.project(points,{time_ns,c.lidar_clock});
  REQUIRE(projected.size() == 2);
  REQUIRE(projected[0].point_index == 0 && projected[0].rgb == std::array<uint8_t,3>{80,80,25});
  REQUIRE(projected[1].point_index == 3 && projected[1].rgb == std::array<uint8_t,3>{80,40,25});
  REQUIRE(std::none_of(points.begin(),points.end(),[](auto& p){return p.has_color || p.color_timestamp_ns;}));
  const uint64_t budget = c.maximum_time_error_ns - c.clock_uncertainty_ns;
  REQUIRE(preview.project(points,{time_ns+budget,c.lidar_clock}).size() == 2);
  REQUIRE(preview.project(points,{time_ns+budget+1,c.lidar_clock}).empty());
  points[3].offset_ns = 100'000'000;
  const auto acquired = preview.project(points,{time_ns,c.lidar_clock},time_ns-100'000'000);
  REQUIRE(acquired.size() == 1 && acquired[0].point_index == 3);
  now += std::chrono::nanoseconds(c.valid_for_ns);
  REQUIRE(!preview.active() && preview.project(points,{time_ns,c.lidar_clock}).empty());
  REQUIRE(!preview.submit(preview_image(time_ns+1)));

  for (int invalid = 0; invalid < 5; ++invalid) {
    slam::CameraPreviewColorizer guarded(c);
    auto frame = preview_image();
    if (invalid == 0) frame.lens_matches_calibration = false;
    if (invalid == 1) frame.camera_from_lidar_translation[0] = .01;
    if (invalid == 2) frame.camera_from_lidar_rotation = {0,-1,0,1,0,0,0,0,1};
    if (invalid == 3) frame.tracking_normal = false;
    if (invalid == 4) frame.rgb.pop_back();
    REQUIRE(!guarded.submit(frame));
    REQUIRE(guarded.project(points,{time_ns,c.lidar_clock}).empty());
  }
  slam::CameraPreviewColorizer clock_change(c); REQUIRE(clock_change.submit(preview_image()));
  REQUIRE(clock_change.project(points,{time_ns,timesync::ClockSource::Ptp}).empty());
  REQUIRE(!clock_change.active());
  slam::CameraPreviewColorizer backwards(c); REQUIRE(backwards.submit(preview_image()));
  REQUIRE(!backwards.submit(preview_image(time_ns-1)) && !backwards.active());
  slam::CameraPreviewColorizer tracking_gap(c); REQUIRE(tracking_gap.submit(preview_image()));
  auto lost = preview_image(time_ns+10); lost.tracking_normal = false;
  REQUIRE(!tracking_gap.submit(lost));
  REQUIRE(tracking_gap.project(points,{time_ns,c.lidar_clock}).empty());
  REQUIRE(!tracking_gap.submit(preview_image(time_ns+5)) && !tracking_gap.active());

  auto offset_config = c; offset_config.phone_to_lidar_offset_ns = -100'000'000;
  slam::CameraPreviewColorizer offset(offset_config);
  REQUIRE(offset.submit(preview_image(time_ns+100'000'000)));
  REQUIRE(offset.project(points,{time_ns,c.lidar_clock}).size() == 2);
  offset_config.phone_to_lidar_offset_ns = INT64_MIN;
  slam::CameraPreviewColorizer underflow(offset_config);
  REQUIRE(underflow.submit(preview_image()));
  REQUIRE(underflow.project(points,{time_ns,c.lidar_clock}).empty());
  offset_config.phone_to_lidar_offset_ns = INT64_MAX;
  slam::CameraPreviewColorizer overflow(offset_config);
  REQUIRE(overflow.submit(preview_image(UINT64_MAX-1)));
  REQUIRE(overflow.project(points,{time_ns,c.lidar_clock}).empty());
  for (int invalid = 0; invalid < 6; ++invalid) {
    auto bad = c;
    if (invalid == 0) bad.valid_for_ns = 0;
    if (invalid == 1) bad.valid_for_ns = 900'000'000'001;
    if (invalid == 2) bad.lidar_clock = timesync::ClockSource::Unknown;
    if (invalid == 3) bad.clock_uncertainty_ns = 50'000'001;
    if (invalid == 4) bad.expected_rotation[0] = -1;
    if (invalid == 5) bad.maximum_time_error_ns = 50'000'001;
    bool rejected = false;
    try { slam::CameraPreviewColorizer unused(bad); }
    catch (const std::invalid_argument&) { rejected = true; }
    REQUIRE(rejected);
  }
  // An unverified candidate still cannot enter the original evidence path.
  slam::CameraColorizer strict(configuration()); REQUIRE(strict.submit(preview_image()));
  REQUIRE(strict.colorize(points,{time_ns,c.lidar_clock}) == 0);
}
void preview_cache_tracks_stable_geometry_only() {
  slam::SparseVoxelMap canvas({.voxel_size_m=.125,.max_samples_per_voxel=1});
  slam::CameraPreviewCache cache;
  std::vector<slam::MapPoint> points{{.x_m=2.0625,.y_m=.0625,.z_m=.0625}};
  std::vector<slam::ProjectedCameraColor> colors{{.point_index=0,.rgb={200,20,30}}};
  cache.update(canvas,points,colors); REQUIRE(cache.size() == 0);
  REQUIRE(canvas.insert(points[0]) == slam::VoxelInsertResult::Inserted);
  cache.update(canvas,points,colors); REQUIRE(cache.size() == 1);
  auto display = points; cache.apply(canvas,display);
  REQUIRE(display[0].has_color && display[0].rgb == colors[0].rgb && !display[0].color_timestamp_ns);
  REQUIRE(!canvas.find_at(points[0])->samples.back().has_color);
  REQUIRE(cache.colored_points(canvas).size() == 1);
  auto changed = points[0]; changed.x_m += .01; canvas.insert(changed);
  cache.prune(canvas); REQUIRE(cache.size() == 0);
  cache.update(canvas,points,colors); REQUIRE(cache.size() == 1);
  REQUIRE(canvas.erase(*canvas.voxel_key_for(points[0])));
  REQUIRE(cache.colored_points(canvas).empty()); // no erased vertices in an export
  cache.prune(canvas); REQUIRE(cache.size() == 0);
  canvas.insert(points[0]); cache.update(canvas,points,colors); cache.clear();
  REQUIRE(cache.size() == 0);
}
void continuous_rgb_uses_exposures_inside_a_scan() {
  auto config = preview_configuration();
  config.continuous_time_sync = true;
  const auto now = [] { return std::chrono::steady_clock::time_point{}; };
  auto sync = std::make_shared<slam::ContinuousCameraSync>(config.lidar_clock, now);
  slam::CameraPreviewColorizer preview(config, now, sync);
  // Establish a measured alignment with nonrepeating angular motion, as on
  // the live stream. The camera geometry and its exposure are tested below.
  double angle = 0;
  uint64_t exposure = 0;
  for (unsigned i = 0; i <= 2000; ++i) {
    exposure = time_ns + uint64_t(i) * 10'000'000;
    const double t = .01*i;
    const double speed = 1.4 + .6*std::sin(.75*t+.035*t*t) + .5*std::sin(4.61*t+.03*t*t) + .2*std::cos(7.27*t);
    angle += .01*speed;
    sync->gyro({.timestamp={exposure+2'000'000'000,config.lidar_clock},.gyro_x_rad_s=static_cast<float>(speed)});
    if (i%2==0) {
      const sensors::CameraMotionSample pose{exposure,{0,0,std::sin(angle/2),std::cos(angle/2)},true};
      sync->camera(exposure,std::span(&pose,1));
      sync->wait_until_idle();
    }
  }
  const auto fit = sync->estimate(exposure);
  REQUIRE(fit.ready && fit.uncertainty_ns < config.maximum_time_error_ns);
  REQUIRE(preview.submit(preview_image(exposure)));
  const uint64_t aligned = static_cast<uint64_t>(static_cast<int64_t>(exposure)+fit.offset_ns);
  const uint64_t start = aligned-40'000'000;
  const timesync::SensorTimestamp end{start+100'000'000,config.lidar_clock};
  const std::array<sensors::LidarPoint,3> points{{
      {.z_m=-2,.offset_ns=40'000'000}, {.z_m=-4,.offset_ns=40'000'000},
      {.x_m=-.5,.y_m=-.5,.z_m=-2,.offset_ns=100'000'000}}};
  const auto result = preview.project(points,end,start);
  REQUIRE(result.size()==1 && result[0].point_index==0);
  REQUIRE(result[0].camera_timestamp_ns==exposure && result[0].point_timestamp_ns==aligned);
  REQUIRE(preview.project(points,end).empty());  // no individual acquisition times available
  REQUIRE(preview.project(points,{end.nanoseconds+200'000'000,config.lidar_clock},start+200'000'000).empty());
}
void observed_colors_use_the_entire_budget_after_coverage() {
  slam::SparseVoxelMap canvas({.voxel_size_m=.1,.max_samples_per_voxel=1});
  slam::CameraPreviewCache cache;
  slam::DirectionalMapView coverage(true);
  std::vector<slam::MapPoint> points;
  for (size_t i=0; i<127; ++i) {
    points.push_back({.x_m=static_cast<double>(i)+.05});
    canvas.insert(points.back());
  }
  coverage.observe(canvas, std::span(points).subspan(5,100));
  REQUIRE(cache.colored_points(canvas,1,&coverage).empty());
  const std::vector<slam::ProjectedCameraColor> colors{
    {.point_index=1,.rgb={10,20,30}}, {.point_index=71,.rgb={0,0,0}}, {.point_index=119,.rgb={50,60,70}}};
  cache.update(canvas,points,colors);
  const auto in_view = cache.colored_points(canvas,1,&coverage);
  REQUIRE(in_view.size()==1 && in_view[0].x_m==points[71].x_m);
  REQUIRE(in_view[0].has_color && in_view[0].rgb==colors[1].rgb && !in_view[0].color_timestamp_ns);
  REQUIRE(cache.colored_points(canvas,0,&coverage).empty());
  REQUIRE(cache.colored_points(canvas,2).size()==2);
  canvas.erase(*canvas.voxel_key_for(points[71]));
  REQUIRE(cache.colored_points(canvas,1,&coverage).empty());
}
std::string file_contents(const std::filesystem::path& path) {
  std::ifstream file(path);
  return std::string(std::istreambuf_iterator<char>(file), {});
}
void engine_preview_cannot_change_mapping_or_exports() {
  demo::SlamDemoConfig simulation;
  simulation.scan_count = 10; simulation.points_per_scan = 4000;
  simulation.stationary_duration_ns = 100'000'000'000;
  demo::SyntheticRoom room(simulation);
  slam::VoxelSlamConfig baseline_config; baseline_config.use_imu = false;
  baseline_config.camera_fusion.maximum_wait_ns = 0;
  auto preview_config = baseline_config; preview_config.camera_preview = preview_configuration();
  preview_config.camera_preview.persist_colors_for_export = true;
  slam::VoxelSlamEngine baseline(baseline_config), preview(preview_config);
  for (size_t i=0;i<simulation.scan_count;++i) {
    const auto scan = room.frame(i);
    if (i) {
      // Arrives one scan late: the visual backlog must work without holding
      // back SLAM, altering its IMU coverage or feeding RGB to its filter.
      const auto previous = room.frame(i-1);
      auto frame = preview_image(previous.timestamp.nanoseconds + previous.duration_ns);
      for (size_t j=0;j<frame.rgb.size();j+=3) {
        frame.rgb[j] = i%2 ? 200 : 30; frame.rgb[j+1] = i%2 ? 30 : 200;
      }
      REQUIRE(baseline.submit_camera_image(frame)); REQUIRE(preview.submit_camera_image(frame));
    }
    baseline.on_lidar_frame(scan); preview.on_lidar_frame(scan);
    baseline.wait_until_idle(); preview.wait_until_idle();
  }
  const auto a = baseline.stats(), b = preview.stats();
  REQUIRE(!a.fatal_error && !b.fatal_error && b.preview_rgb_active && !a.preview_rgb_active);
  REQUIRE(b.preview_rgb_enabled && !a.preview_rgb_enabled);
  REQUIRE(b.preview_colored_voxels > 0 && a.preview_colored_voxels == 0);
  REQUIRE(b.preview_export_colored_voxels > 0 && a.preview_export_colored_voxels == 0);
  REQUIRE(a.scans_processed == b.scans_processed && a.scans_accepted == b.scans_accepted);
  REQUIRE(a.scans_rejected == b.scans_rejected && a.rejected_events == b.rejected_events);
  REQUIRE(a.map_voxels == b.map_voxels && a.map_blocks == b.map_blocks);
  REQUIRE(a.candidate_voxels == b.candidate_voxels && a.cleared_voxels == b.cleared_voxels);
  REQUIRE(a.contradicted_candidate_voxels == b.contradicted_candidate_voxels);
  REQUIRE(a.expired_candidate_voxels == b.expired_candidate_voxels);
  REQUIRE(a.color_conflicts == b.color_conflicts && b.color_conflicts == 0);
  REQUIRE(a.colored_points == b.colored_points && b.colored_points == 0);
  REQUIRE(a.last_rmse_m == b.last_rmse_m && a.state == b.state);
  const auto normal = preview.map_points(100'000), display = preview.preview_map_points(100'000);
  REQUIRE(normal.size() == display.size() && !normal.empty());
  REQUIRE(std::none_of(normal.begin(),normal.end(),[](auto& p){return p.has_color;}));
  REQUIRE(std::any_of(display.begin(),display.end(),[](auto& p){return p.has_color;}));
  const auto observed = apps::map_snapshot(preview,3,b.preview_rgb_enabled);
  REQUIRE(observed.points.size()==std::min<size_t>(3,b.preview_colored_voxels));
  REQUIRE(std::all_of(observed.points.begin(),observed.points.end(),[](const auto& p){return p.has_color;}));
  for (size_t i=0;i<normal.size();++i) {
    REQUIRE(normal[i].x_m == display[i].x_m && normal[i].y_m == display[i].y_m && normal[i].z_m == display[i].z_m);
    REQUIRE(!display[i].color_timestamp_ns);
  }
  REQUIRE(!preview.submit_camera_image(preview_image(time_ns)) || !preview.stats().preview_rgb_active);
  baseline.finish(); preview.finish();
  // A mapper frozen for RAW-only capture must stop accepting camera work.
  REQUIRE(!preview.submit_camera_image(preview_image(time_ns+10'000'000'000)));
  TempDirectory temp;
  baseline.export_ply(temp.path/"baseline.ply"); preview.export_ply(temp.path/"preview.ply");
  baseline.export_trajectory(temp.path/"baseline.csv"); preview.export_trajectory(temp.path/"preview.csv");
  REQUIRE(file_contents(temp.path/"baseline.ply") == file_contents(temp.path/"preview.ply"));
  REQUIRE(file_contents(temp.path/"baseline.csv") == file_contents(temp.path/"preview.csv"));
  preview.save_map(temp.path/"archive");
  const auto restored = storage::VoxelMapArchive::load(temp.path/"archive");
  for (const auto& point : normal) REQUIRE(!restored.find_at(point)->samples.back().has_color);
  REQUIRE(!preview.stats().preview_rgb_active);
  REQUIRE(preview.stats().preview_colored_voxels == 0);
  REQUIRE(preview.stats().preview_export_colored_voxels == b.preview_export_colored_voxels);
  const auto invalidated = preview.preview_map_points(100'000);
  REQUIRE(std::none_of(invalidated.begin(),invalidated.end(),[](auto& p){return p.has_color;}));
  preview.reset(); REQUIRE(!preview.stats().preview_rgb_active);
  REQUIRE(preview.stats().preview_export_colored_voxels == 0);
  REQUIRE(preview.preview_map_points(100'000).empty());
}

void persistent_preview_exports_black_after_expiry() {
  demo::SlamDemoConfig simulation; simulation.points_per_scan = 4000;
  simulation.stationary_duration_ns = 100'000'000'000;
  demo::SyntheticRoom room(simulation);
  slam::VoxelSlamConfig config; config.use_imu = false;
  config.camera_preview = preview_configuration();
  config.camera_preview.persist_colors_for_export = true;
  config.camera_preview.valid_for_ns = 2'000'000'000;
  const auto before_creation = std::chrono::steady_clock::now();
  slam::VoxelSlamEngine engine(config);
  TempDirectory temp;
  bool rejected = false;
  try { engine.export_preview_ply(temp.path/"running.ply"); }
  catch (const std::logic_error&) { rejected = true; }
  REQUIRE(rejected && !std::filesystem::exists(temp.path/"running.ply"));
  for (size_t i=0; i<6; ++i) {
    const auto scan = room.frame(i);
    auto frame = preview_image(scan.timestamp.nanoseconds+scan.duration_ns);
    std::fill(frame.rgb.begin(),frame.rgb.end(),0); // black is valid RGB, not missing
    REQUIRE(engine.submit_camera_image(frame));
    engine.on_lidar_frame(scan); engine.wait_until_idle();
  }
  engine.finish();
  const auto count = engine.stats().preview_export_colored_voxels;
  REQUIRE(count > 0 && engine.stats().preview_rgb_active);
  engine.export_preview_ply(temp.path/"before_expiry.ply");
  const auto original = file_contents(temp.path/"before_expiry.ply");
  REQUIRE(original.find("comment spatial_calibration_verified=false\n") != std::string::npos);
  REQUIRE(original.find("comment clock_alignment_verified=false\n") != std::string::npos);
  REQUIRE(original.find("comment georeferenced=false\n") != std::string::npos);
  REQUIRE(original.find("element vertex "+std::to_string(count)+"\n") != std::string::npos);
  std::istringstream data(original.substr(original.find("end_header\n")+11));
  const auto normal = engine.map_points(100'000);
  double x,y,z; unsigned reflectivity,r,g,b,valid; size_t vertices = 0;
  while (data >> x >> y >> z >> reflectivity >> r >> g >> b >> valid) {
    REQUIRE(r == 0 && g == 0 && b == 0 && valid == 1);
    REQUIRE(std::any_of(normal.begin(),normal.end(),[&](const auto& point) {
      return std::abs(point.x_m-x)<1e-8 && std::abs(point.y_m-y)<1e-8 &&
          std::abs(point.z_m-z)<1e-8 && point.reflectivity==reflectivity && !point.has_color;
    }));
    ++vertices;
  }
  REQUIRE(vertices == count);
  rejected = false;
  try { engine.export_preview_ply(temp.path/"before_expiry.ply"); }
  catch (const std::runtime_error&) { rejected = true; }
  REQUIRE(rejected && file_contents(temp.path/"before_expiry.ply") == original);
  // Real monotonic expiry exercises the engine's cache-clearing path; the
  // projection unit test separately controls a fake clock at the exact limit.
  std::this_thread::sleep_until(before_creation+std::chrono::milliseconds(2050));
  REQUIRE(!engine.stats().preview_rgb_active && engine.stats().preview_colored_voxels == 0);
  REQUIRE(engine.stats().preview_rgb_enabled && !engine.map_points(1).empty());
  REQUIRE(apps::map_snapshot(engine,1,engine.stats().preview_rgb_enabled).points.empty());
  REQUIRE(engine.stats().preview_export_colored_voxels == count);
  const auto view = engine.preview_map_points(100'000);
  REQUIRE(std::none_of(view.begin(),view.end(),[](const auto& point){return point.has_color;}));
  engine.export_preview_ply(temp.path/"after_expiry.ply");
  REQUIRE(file_contents(temp.path/"after_expiry.ply") == original);
  engine.reset(); engine.finish();
  REQUIRE(engine.stats().preview_export_colored_voxels == 0);
  rejected = false;
  try { engine.export_preview_ply(temp.path/"after_reset.ply"); }
  catch (const std::logic_error&) { rejected = true; }
  REQUIRE(rejected && !std::filesystem::exists(temp.path/"after_reset.ply"));

  slam::VoxelSlamEngine empty(config); empty.finish();
  empty.export_preview_ply(temp.path/"empty.ply");
  const auto no_points = file_contents(temp.path/"empty.ply");
  REQUIRE(no_points.find("element vertex 0\n") != std::string::npos);
  REQUIRE(no_points.ends_with("end_header\n"));
  config.camera_preview.persist_colors_for_export = false;
  slam::VoxelSlamEngine no_opt_in(config); no_opt_in.finish();
  rejected = false;
  try { no_opt_in.export_preview_ply(temp.path/"no_opt_in.ply"); }
  catch (const std::logic_error&) { rejected = true; }
  REQUIRE(rejected && !std::filesystem::exists(temp.path/"no_opt_in.ply"));
  config.camera_preview.enabled = false;
  config.camera_preview.persist_colors_for_export = true;
  rejected = false;
  try { slam::VoxelSlamEngine invalid(config); }
  catch (const std::invalid_argument&) { rejected = true; }
  REQUIRE(rejected);
}
void isolated_large_packets_do_not_defer_optional_rgb() {
  demo::SlamDemoConfig simulation; simulation.points_per_scan=4000;
  simulation.stationary_duration_ns=100'000'000'000;
  demo::SyntheticRoom room(simulation);
  slam::VoxelSlamConfig config;config.use_imu=false;
  // Whole scans occupy >1/4 of this queue, but there are no waiting events.
  // In-flight memory must count for overflow while not masquerading as backlog.
  // Later small packet delivery must behave identically for geometry and RGB.
  config.max_queue_bytes=2*(sizeof(sensors::LidarFrame)+simulation.points_per_scan*sizeof(sensors::LidarPoint)+256);
  auto rgb_config=config;rgb_config.camera_preview=preview_configuration();
  rgb_config.camera_preview.persist_colors_for_export=true;
  slam::VoxelSlamEngine baseline(config),preview(rgb_config);
  for(size_t i=0;i<8;++i) {
    const auto scan=room.frame(i);
    REQUIRE(preview.submit_camera_image(preview_image(scan.timestamp.nanoseconds+scan.duration_ns)));
    const size_t parts=i<4?1:20;
    for(size_t part=0;part<parts;++part) {
      const size_t begin=part*scan.points.size()/parts,end=(part+1)*scan.points.size()/parts;
      const uint32_t first_offset=scan.points[begin].offset_ns;
      auto packet=scan;packet.points.assign(scan.points.begin()+begin,scan.points.begin()+end);
      packet.timestamp.nanoseconds+=first_offset;
      packet.duration_ns=(end<scan.points.size()?scan.points[end].offset_ns:scan.duration_ns)-first_offset;
      for(auto& point:packet.points)point.offset_ns-=first_offset;
      baseline.on_lidar_frame(packet);preview.on_lidar_frame(packet);
      baseline.wait_until_idle();preview.wait_until_idle();
    }
    if(i==3) {
      const auto status=preview.stats();
      REQUIRE(!status.fatal_error && !status.preview_backpressure_active && status.preview_deferred_scans==0);
      REQUIRE(status.preview_colored_voxels>0 && status.preview_export_colored_voxels>0);
      REQUIRE(status.queue_capacity_bytes==config.max_queue_bytes);
    }
  }
  baseline.finish();preview.finish();
  const auto status=preview.stats();
  REQUIRE(!status.fatal_error && !status.preview_backpressure_active && status.preview_colored_voxels>0);
  REQUIRE(status.preview_export_colored_voxels>0 && status.preview_deferred_scans==0);
  REQUIRE(status.scans_accepted==baseline.stats().scans_accepted && status.scans_rejected==baseline.stats().scans_rejected);
  TempDirectory temp;
  baseline.export_ply(temp.path/"baseline.ply");preview.export_ply(temp.path/"preview.ply");
  baseline.export_trajectory(temp.path/"baseline.csv");preview.export_trajectory(temp.path/"preview.csv");
  REQUIRE(file_contents(temp.path/"baseline.ply")==file_contents(temp.path/"preview.ply"));
  REQUIRE(file_contents(temp.path/"baseline.csv")==file_contents(temp.path/"preview.csv"));
}
}
int main() {
  try {
    projection_guards(); color_delays_candidates_only(); engine_preserves_rgb();
    semantic_filter_preserves_rgb_row_alignment();
    preview_projection_guards_and_expiry(); preview_cache_tracks_stable_geometry_only();
    observed_colors_use_the_entire_budget_after_coverage();
    continuous_rgb_uses_exposures_inside_a_scan();
    engine_preview_cannot_change_mapping_or_exports();
    persistent_preview_exports_black_after_expiry();
    isolated_large_packets_do_not_defer_optional_rgb();
  }
  catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
  std::cout<<"Camera projection, clock/calibration guards, color evidence and RGB export passed\n";
}
