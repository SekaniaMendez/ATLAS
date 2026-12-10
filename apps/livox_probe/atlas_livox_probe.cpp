#include "../common/SlamCaptureStatus.hpp"
#include "../common/LidarViewOptions.hpp"
#include "../common/LiveLoopOptions.hpp"
#include "../common/CameraFusionOptions.hpp"
#include "../common/CameraPreviewOptions.hpp"
#include <atlas/livox/LivoxSource.hpp>
#include <atlas/preprocessing/SensorPreprocessor.hpp>
#include <atlas/sensors/ISensorDataSink.hpp>
#include <atlas/sensors/SensorDataBus.hpp>
#include <atlas/storage/Capture.hpp>
#include "../common/SlamAppSupport.hpp"

#ifdef ATLAS_HAS_UI_STREAM
#include <atlas/ui/UiStreamServer.hpp>
#endif
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <memory>
#include <fstream>
#include <sstream>
#include <thread>

namespace {

std::atomic_bool g_running{true};

void on_signal(int) { g_running.store(false); }

class ConsoleSink final : public atlas::sensors::ISensorDataSink {
 public:
  explicit ConsoleSink(bool report_packets) : report_packets_(report_packets) {}
  void on_lidar_frame(const atlas::sensors::LidarFrame& frame) override {
    if (!report_packets_) return;
    const auto packet_number = point_packets_.fetch_add(1) + 1;
    if (packet_number % 50 == 0) {
      std::cout << "[MID-360] point packets=" << packet_number
                << " latest_points=" << frame.points.size()
                << " timestamp_ns=" << frame.timestamp.nanoseconds << '\n';
    }
  }

  void on_imu_sample(const atlas::imu::ImuSample& sample) override {
    if (!report_packets_) return;
    const auto sample_number = imu_samples_.fetch_add(1) + 1;
    if (sample_number % 100 == 0) {
      std::cout << "[MID-360] IMU samples=" << sample_number
                << " gyro_z_rad_s=" << sample.gyro_z_rad_s
                << " accel_z_m_s2=" << sample.accel_z_m_s2 << '\n';
    }
  }

  void on_sensor_status(const atlas::sensors::SensorStatus& status) override {
    std::cout << "[MID-360] status=" << static_cast<int>(status.state)
              << " handle=" << status.sensor_id;
    if (!status.serial_number.empty()) {
      std::cout << " serial=" << status.serial_number;
    }
    if (!status.ip_address.empty()) {
      std::cout << " ip=" << status.ip_address;
    }
    std::cout << " message=" << status.message << '\n';
  }

  void on_sensor_warning(const atlas::sensors::SensorWarning& warning) override {
    std::cout << "[ATLAS WARNING] code=" << static_cast<int>(warning.code)
              << " measured=" << warning.measured_value << " threshold=" << warning.threshold
              << '\n';
  }

 private:
  bool report_packets_;
  std::atomic_uint64_t point_packets_{0};
  std::atomic_uint64_t imu_samples_{0};
};

}  // namespace

int run_probe(int argc, char** argv) {
  std::signal(SIGINT, on_signal);

  atlas::livox::LivoxSourceConfig config;
  const atlas::apps::SlamAppConfig app_config;
  atlas::apps::SlamOutputPaths outputs;
  std::string record_directory, metadata_path;
  std::filesystem::path semantic_directory, photo_directory;
  bool save_photo_returns = false;
  atlas::apps::CameraFusionOptions camera_options;
  atlas::apps::CameraPreviewOptions preview_options;
  atlas::slam::VoxelSlamConfig slam_config;
  atlas::apps::LidarViewOptions view_options(true);
  atlas::apps::LiveLoopOptions loop_options;
  slam_config.automatic_recovery_enabled = true;
  slam_config.structural_references_enabled = true;
  bool has_config = false, use_slam = false, require_ui = false;
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if (camera_options.parse(argument, i, argc, argv) || preview_options.parse(argument, i, argc, argv) ||
        view_options.parse(argument, i, argc, argv) || loop_options.parse(argument)) {
      continue;
    } else if ((argument == "--record" || argument == "--metadata") && i + 1 < argc) {
      (argument == "--record" ? record_directory : metadata_path) = argv[++i];
    } else if (argument == "--semantic-guide" && i+1<argc && !std::string(argv[i+1]).starts_with("--")) {
      semantic_directory = argv[++i];
    } else if (argument == "--photo-sectors" && i+1<argc && !std::string(argv[i+1]).starts_with("--")) {
      photo_directory=argv[++i];
    } else if (argument == "--photo-returns") {
      save_photo_returns = true;
    } else if (argument == "--slam") {
      use_slam = true;
    } else if (argument == "--require-ui") {
      require_ui = true;
    } else if (argument == "--no-auto-recovery") {
      slam_config.automatic_recovery_enabled = false;
    } else if (argument == "--no-structural-references") {
      slam_config.structural_references_enabled = false;
    } else if (argument == "--no-motion-compensation") {
      slam_config.motion_compensation.enabled = false;
    } else if ((argument == "--rgb-preview-ply" || argument == "--rgb-full-ply" || argument == "--rgb-archive")) {
      if (i + 1 >= argc || std::string(argv[i + 1]).empty() || std::string(argv[i + 1]).starts_with("--"))
        throw std::runtime_error("--rgb-preview-ply requires a new output file path");
      const std::filesystem::path path = argv[++i];
      if (argument == "--rgb-preview-ply") outputs.preview_ply = path;
      else if (argument == "--rgb-full-ply") outputs.full_rgb_ply = path;
      else outputs.rgb_archive = path;
    } else if ((argument == "--map" || argument == "--ply" || argument == "--trajectory" ||
                argument == "--session-report") && i + 1 < argc) {
      const std::filesystem::path path = argv[++i];
      if (argument == "--map") outputs.map = path;
      else if (argument == "--ply") outputs.ply = path;
      else if (argument == "--session-report") outputs.session_report = path;
      else outputs.trajectory = path;
    } else if (argument == "--help") {
      std::cout << "atlas_livox_probe [config.json] [--record NEW_DIRECTORY] [--metadata CALIBRATION_FILE]\n"
                   "                  [--slam] [--map NEW_DIRECTORY] [--ply NEW_FILE] [--trajectory NEW_FILE]\n"
                   "                  [--session-report NEW_FILE] [--no-auto-recovery]\n"
#ifdef ATLAS_HAS_UI_STREAM
                   "                  [--require-ui] (fail if the viewer stream cannot start)\n"
#endif
                   "                  [--lidar-view cable-front|logo-front|all] [--lidar-min-range METRES]\n"
                   "                  [--lidar-view-scope map|all] (default map; tracking retains 360 degrees)\n"
                   "                  [--no-structural-references] [--no-motion-compensation]\n"
                   "                  [--live-loop-closure | --no-live-loop-closure]\n"
                   "                  [--camera-offset-ns N --camera-uncertainty-ns N --camera-lidar-clock TYPE]\n"
                   "                  [--rgb-preview-offset-ns N --rgb-preview-uncertainty-ns N\n"
                   "                   --rgb-preview-lidar-clock TYPE --rgb-preview-valid-for-s 1..900\n"
                   "                   --rgb-preview-rotation r00,r01,r02,r10,r11,r12,r20,r21,r22\n"
                   "                   --rgb-preview-translation tx,ty,tz]\n"
                   "                  [--rgb-preview-continuous-sync --rgb-preview-lidar-clock TYPE\n"
                   "                   --rgb-preview-rotation MATRIX --rgb-preview-translation VECTOR]\n"
                   "                  [--rgb-preview-display-voxels 2000000]\n"
                   "                  [--rgb-preview-ply NEW_FILE] [--rgb-full-ply NEW_FILE] [--rgb-archive NEW_SQLITE]\n"
                   "                  [--semantic-guide DIRECTORY] (local YOLO worker and RGB preview)\n"
                   "                  [--photo-sectors NEW_DIRECTORY [--photo-returns]] (requires RGB preview)\n"
                   "Camera clocks require measured alignment; TYPE: unsynchronized, ptp, gps.\n"
                   "RGB preview requires all six options and --slam; excludes --camera-* and never verifies fusion.\n"
                   "Preview transform is native ARKit camera <- LiDAR (row-major rotation, translation in meters).\n"
                   "--rgb-preview-ply requires RGB preview; saves only camera-colored vertices after capture,\n"
                   "including a zero-vertex PLY when no RGB was captured. This archive remains provisional.\n"
                   "SLAM starts in a local metric frame. Keep the sensor still during IMU initialization.\n"
                   "Local tracking recovery is enabled by default; return near the last mapped area if tracking is lost.\n"
                   "Live loop closure corrects the local pose on a verified structural reference revisit.\n"
                   "Session launchers enable it by default. --no-structural-references also disables these corrections.\n"
                   "Map/PLY/trajectory outputs require --slam and are written on Ctrl+C.\n";
      return 0;
    } else if (!argument.starts_with("--") && !has_config) {
      config.config_path = argument; has_config = true;
    } else throw std::runtime_error("Unknown/incomplete option: " + argument);
  }
  if (!metadata_path.empty() && record_directory.empty()) throw std::runtime_error("--metadata requires --record");
#ifndef ATLAS_HAS_UI_STREAM
  if (require_ui) throw std::runtime_error("UI stream requested but compiled without ATLAS_ENABLE_UI_STREAM");
#endif
  loop_options.validate(use_slam);
  slam_config.live_loop_closure_enabled = loop_options.enabled && slam_config.structural_references_enabled;
  slam_config.camera_preview = preview_options.config(use_slam, camera_options.specified());
  if (!photo_directory.empty() && !slam_config.camera_preview.enabled)
    throw std::runtime_error("--photo-sectors requires RGB preview");
  if (save_photo_returns && photo_directory.empty()) throw std::runtime_error("--photo-returns requires --photo-sectors");
  if (!semantic_directory.empty() && !slam_config.camera_preview.enabled)
    throw std::runtime_error("--semantic-guide requires RGB preview");
  slam_config.camera_preview.semantic_directory = semantic_directory;
  slam_config.camera_preview.photo_sector_directory = photo_directory;
  slam_config.camera_preview.save_photo_returns = save_photo_returns;
  slam_config.camera_fusion = camera_options.config(use_slam);
  slam_config.view_mask = view_options.tracking_mask();
  slam_config.output_view_mask = view_options.output_mask();
  slam_config.minimum_range_m = view_options.minimum_range_m;
  if(use_slam && !outputs.session_report.empty())outputs.references=outputs.session_report.parent_path()/"referencias.json";
  outputs.validate(use_slam, slam_config.camera_preview.enabled);
  slam_config.camera_preview.persist_colors_for_export = !outputs.preview_ply.empty() || !outputs.full_rgb_ply.empty() || !outputs.rgb_archive.empty();
  slam_config.camera_preview.rgb_archive_path = outputs.rgb_archive;

  atlas::sensors::SensorDataBus raw_data_bus;
  atlas::sensors::SensorDataBus processed_data_bus;
  std::shared_ptr<atlas::storage::CaptureRecorder> recorder;
  atlas::sensors::SensorDataBus::SubscriptionId recording_subscription = 0;
  if (!record_directory.empty()) {
    const auto read_text = [](const std::string& path) {
      std::ifstream file(path, std::ios::binary);
      if (!file) throw std::runtime_error("Cannot read capture metadata: " + path);
      std::ostringstream text; text << file.rdbuf();
      if (file.bad()) throw std::runtime_error("Metadata read failed: " + path);
      return text.str();
    };
    const auto utc_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    std::string metadata = "source=MID-360 raw bus\ncreated_unix_ns=" + std::to_string(utc_ns) +
        "\nclock_policy=preserve source plus Mac steady arrival offsets\ncamera_images=record separately on iPhone\n" +
        "lidar_view_mask=" + (view_options.mask.enabled ?
          std::string(view_options.mask.forward_yaw_degrees == 180. ? "cable-front" : "logo-front") : std::string("all")) +
        "\nlidar_min_range_m=" + std::to_string(view_options.minimum_range_m) +
        "\nlidar_view_scope=" + (view_options.map_only ? std::string("map") : std::string("all")) +
        "\nraw_mask_applied=false\n[livox_config]\n" +
        (config.config_path.empty() ? "SDK default; no configuration file supplied" : read_text(config.config_path)) +
        "\n[external_calibration]\n" +
        (metadata_path.empty() ? "not supplied; no verified transform assumed" : read_text(metadata_path));
    recorder = std::make_shared<atlas::storage::CaptureRecorder>(record_directory, metadata);
    recording_subscription = raw_data_bus.subscribe(recorder);
    std::cout << "[ATLAS CAPTURE] recording raw LiDAR/IMU to " << record_directory << '\n';
  }
  atlas::preprocessing::SensorPreprocessorConfig preprocessing_config;
  preprocessing_config.filter_mid360_low_confidence_tags = true;
  preprocessing_config.view_mask = view_options.tracking_mask();
  preprocessing_config.minimum_lidar_distance_m = static_cast<float>(view_options.minimum_range_m);
  auto preprocessor =
      std::make_shared<atlas::preprocessing::SensorPreprocessor>(processed_data_bus, preprocessing_config);
  std::cout << "[ATLAS PREPROCESSING] MID-360 low-confidence tag filtering enabled\n";
  std::cout << "[ATLAS PREPROCESSING] view_mask=" << (view_options.mask.enabled
      ? (view_options.mask.forward_yaw_degrees == 180. ? "cable-front (-X), 180 degrees" : "logo-front (+X), 180 degrees")
      : "all, 360 degrees") << "; scope=" << (view_options.map_only ? "map coverage; 360-degree tracking" : "tracking and map")
      << "; raw recording unchanged\n";
  std::cout << "[ATLAS PREPROCESSING] minimum LiDAR distance="
            << preprocessing_config.minimum_lidar_distance_m << " m; raw recording unchanged\n";
  const auto preprocessing_subscription = raw_data_bus.subscribe(preprocessor);

  auto console = std::make_shared<ConsoleSink>(!use_slam);
  const auto subscription = processed_data_bus.subscribe(console);
  std::shared_ptr<atlas::slam::VoxelSlamEngine> slam;
  atlas::sensors::SensorDataBus::SubscriptionId slam_subscription = 0;
  if (use_slam) {
    std::cout << "[ATLAS LOOPS] structural_revisit_correction="
              << (slam_config.live_loop_closure_enabled ? "enabled" : "disabled") << '\n';
    slam = std::make_shared<atlas::slam::VoxelSlamEngine>(slam_config);
    slam_subscription = processed_data_bus.subscribe(slam);
    std::cout << "[ATLAS SLAM] local voxel map enabled; keep MID-360 stationary for initialization\n";
  }

#ifdef ATLAS_HAS_UI_STREAM
  atlas::ui::UiStreamServerConfig ui_config;
  ui_config.source_kind = atlas::ui::StreamSourceKind::LiveLidar;
  ui_config.world_frame = use_slam;
  ui_config.live_geometry = !slam_config.camera_preview.enabled;
  if (use_slam) {
    ui_config.max_points_per_frame = app_config.maximum_snapshot_points;
    ui_config.max_pending_points = app_config.maximum_snapshot_points;
  }
  auto ui_stream = std::make_shared<atlas::ui::UiStreamServer>(ui_config,
      [slam](atlas::sensors::CameraRgbFrame image) {
        return slam && slam->submit_camera_image(std::move(image));
      });
  if (!ui_stream->start()) {
    if (require_ui) throw std::runtime_error("UI stream failed to start: " + ui_stream->last_error());
    std::cerr << "[ATLAS UI] stream unavailable: " << ui_stream->last_error() << '\n';
  } else {
    std::cout << "[ATLAS UI] " << (use_slam ? "SLAM map" : "point")
              << " stream listening on TCP " << ui_config.port << " (_atlas._tcp)\n";
    if (use_slam && ui_config.live_geometry)
      std::cout << "[ATLAS GEOMETRY] live measured-plane preview enabled; background updates every "
                << ui_config.geometry_interval.count() << " ms\n";
  }
  std::shared_ptr<atlas::sensors::ISensorDataSink> ui_sink = ui_stream;
  if (use_slam) ui_sink = std::make_shared<atlas::apps::WarningRelay>(ui_stream);
  const auto ui_subscription = processed_data_bus.subscribe(ui_sink);
#endif

  if (use_slam)
    std::cout << "[ATLAS CAMERA] " << (slam_config.camera_fusion.clock_alignment_verified
        ? "clock alignment configured; awaiting verified camera frames"
        : "RGB evidence disabled: measured phone/LiDAR clock alignment required") << '\n';
  if (slam_config.camera_preview.enabled) {
    if (slam_config.camera_preview.continuous_time_sync)
      std::cout << "[ATLAS CAMERA] continuous provisional RGB sync; waiting for shared motion; no fixed 15 minute cutoff\n";
    else
      std::cout << "[ATLAS CAMERA] provisional RGB display configured for "
                << *preview_options.valid_for_s << " s; RGB does not contribute to movement evidence\n";
  }
  if (!outputs.preview_ply.empty())
    std::cout << "[ATLAS CAMERA] provisional RGB archive enabled: " << outputs.preview_ply
              << "; historical camera-colored points retained for export after capture\n";

  std::string first_failure;
  const auto report_failure = [&](std::string line) {
    if (line == first_failure) return;
    if (first_failure.empty()) first_failure = line;
    std::cerr << line << '\n';
  };
#ifdef ATLAS_HAS_UI_STREAM
  const auto send_final_failure = [&] {
    if (first_failure.empty() || !ui_stream->stats().client_connected) return;
    atlas::ui::wire::SlamStatus status;
    status.state = atlas::ui::wire::SlamTrackingState::Lost;
    status.fatal_error = true;
    status.message = first_failure;
    if (slam) {
      const auto stats = slam->stats();
      status.scans_accepted = stats.scans_accepted;
      status.scans_rejected = stats.scans_rejected;
      if (const auto pose = slam->latest_pose()) status.timestamp_ns = pose->timestamp.nanoseconds;
    }
    ui_stream->publish_slam_status(status, true);
  };
#endif
  atlas::livox::LivoxSource source(raw_data_bus, std::move(config));
  if (!source.start()) {
    report_failure("[MID-360] start failed: " + source.last_error());
#ifdef ATLAS_HAS_UI_STREAM
    send_final_failure();
#endif
    return 1;
  }

  std::cout << "[MID-360] source initialized; waiting for data (Ctrl+C to exit)\n";
  auto next_status = std::chrono::steady_clock::now();
#ifdef ATLAS_HAS_UI_STREAM
  auto next_map = next_status;
#endif
  std::string slam_failure, source_failure;
  while (g_running.load()) {
    source_failure = source.last_error();
    if (!source_failure.empty()) {
      report_failure("[MID-360] stream failed: " + source_failure);
      break;
    }
    if (recorder) {
      const auto raw_stats = recorder->stats();
      if (raw_stats.failed) {
        report_failure("[ATLAS CAPTURE] RAW failed: " + raw_stats.error);
        break;
      }
    }
    const auto now = std::chrono::steady_clock::now();
    if (slam) {
      if (now >= next_status) {
        atlas::apps::print_slam_status(*slam);
        next_status = now + app_config.status_interval;
      }
      slam_failure = atlas::apps::capture_stop_reason(slam->stats());
      if (!slam_failure.empty()) {
        report_failure("[ATLAS SLAM] stopping after fatal error: " + slam_failure);
        break;
      }
#ifdef ATLAS_HAS_UI_STREAM
      if (now >= next_map) {
        atlas::apps::publish_slam_snapshot(*slam, *ui_stream, app_config.maximum_snapshot_points);
        next_map = now + app_config.map_snapshot_interval;
      }
#endif
    }
    std::this_thread::sleep_for(app_config.live_poll_interval);
  }

  source.stop();
  if (source_failure.empty()) {
    source_failure = source.last_error();
    if (!source_failure.empty()) {
      report_failure("[MID-360] stream failed: " + source_failure);
    }
  }
  if (recorder) {
    raw_data_bus.unsubscribe(recording_subscription);
    try {
      recorder->close();
      std::cout << "[ATLAS CAPTURE] complete: events=" << recorder->stats().written_events << '\n';
    } catch (const std::exception& error) {
      report_failure(std::string("[ATLAS CAPTURE] RAW failed: ") + error.what());
    }
  }
  if (slam) {
    processed_data_bus.unsubscribe(slam_subscription);
    slam->finish();
    atlas::apps::print_slam_status(*slam);
    if (slam_failure.empty()) {
      slam_failure = atlas::apps::capture_stop_reason(slam->stats(), true);
      if (!slam_failure.empty()) {
        report_failure("[ATLAS SLAM] capture failed: " + slam_failure);
      }
    }
#ifdef ATLAS_HAS_UI_STREAM
    atlas::apps::publish_slam_snapshot(*slam, *ui_stream, app_config.maximum_snapshot_points);
#endif
    try {
      outputs.save(*slam);
    } catch (const std::exception& error) {
      report_failure(std::string("[ATLAS] ") + error.what());
    }
#ifdef ATLAS_HAS_UI_STREAM
    if (ui_stream->stats().client_connected)
      std::this_thread::sleep_for(app_config.final_snapshot_grace);
#endif
  }
  const auto stats = source.stats();
  const auto preprocessing_stats = preprocessor->stats();
  std::cout << "[MID-360] stopped: point_packets=" << stats.point_packets
            << " points=" << stats.points << " imu_samples=" << stats.imu_samples
            << " rejected_packets=" << stats.rejected_packets << '\n';
  std::cout << "[ATLAS PREPROCESSING] lidar_points_received="
            << preprocessing_stats.lidar_points_received
            << " lidar_points_rejected=" << preprocessing_stats.lidar_points_rejected
            << " lidar_points_rejected_by_tag=" << preprocessing_stats.lidar_points_rejected_by_tag
            << " imu_samples=" << preprocessing_stats.imu_samples_received
            << " warnings=" << preprocessing_stats.warnings_published << '\n';
#ifdef ATLAS_HAS_UI_STREAM
  processed_data_bus.unsubscribe(ui_subscription);
  send_final_failure();
  ui_stream->stop();
  const auto ui_stats = ui_stream->stats();
  std::cout << "[ATLAS UI] frames_sent=" << ui_stats.frames_sent
            << " points_sent=" << ui_stats.points_sent
            << " dropped_points=" << ui_stats.dropped_points
            << " warnings_sent=" << ui_stats.warnings_sent << '\n';
  std::cout << "[ATLAS CAMERA] received=" << ui_stats.camera_frames_received
            << " rejected=" << ui_stats.camera_frames_rejected << '\n';
  std::cout << "[ATLAS UI] slam_statuses_sent=" << ui_stats.slam_statuses_sent << '\n';
#endif
  processed_data_bus.unsubscribe(subscription);
  raw_data_bus.unsubscribe(preprocessing_subscription);
  if (first_failure.empty()) return 0;
  std::cout.flush();
  std::cerr << first_failure << '\n';
  return 1;
}

int main(int argc, char** argv) {
  try { return run_probe(argc, argv); }
  catch (const std::exception& error) { std::cerr << "[ATLAS] " << error.what() << '\n'; return 1; }
}
