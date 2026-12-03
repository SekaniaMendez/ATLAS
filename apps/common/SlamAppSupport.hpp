#pragma once

#include "slam_app_config.hpp"
#include <atlas/slam/VoxelSlamEngine.hpp>
#ifdef ATLAS_HAS_UI_STREAM
#include <atlas/ui/UiStreamServer.hpp>
#endif
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace atlas::apps {

class WarningRelay final : public sensors::ISensorDataSink {
 public:
  explicit WarningRelay(std::shared_ptr<sensors::ISensorDataSink> sink) : sink_(std::move(sink)) {}
  void on_sensor_warning(const sensors::SensorWarning& warning) override {
    sink_->on_sensor_warning(warning);
  }
 private:
  std::shared_ptr<sensors::ISensorDataSink> sink_;
};

struct SlamOutputPaths {
  std::filesystem::path map;
  std::filesystem::path ply;
  std::filesystem::path preview_ply;
  std::filesystem::path full_rgb_ply;
  std::filesystem::path rgb_archive;
  std::filesystem::path trajectory;
  std::filesystem::path session_report;
  std::filesystem::path references;

  void validate(bool slam_enabled, bool rgb_preview_enabled = false) const {
    if (!slam_enabled && (!map.empty() || !ply.empty() || !preview_ply.empty() || !full_rgb_ply.empty() || !rgb_archive.empty() ||
                          !trajectory.empty() || !session_report.empty() || !references.empty()))
      throw std::runtime_error("--map, --ply, --rgb-preview-ply, --trajectory and --session-report require --slam");
    if ((!preview_ply.empty() || !full_rgb_ply.empty() || !rgb_archive.empty()) && !rgb_preview_enabled)
      throw std::runtime_error("--rgb-preview-ply requires a complete enabled --rgb-preview-* configuration");
    const std::vector<std::filesystem::path> paths{map, ply, preview_ply, full_rgb_ply, rgb_archive, trajectory, session_report, references};
    for (const auto& path : paths) {
      if (!path.empty() && (std::filesystem::exists(path) || std::filesystem::is_symlink(path)))
        throw std::runtime_error("Output already exists; choose a new destination: " + path.string());
    }
    for (size_t i = 0; i < paths.size(); ++i)
      for (size_t j = i + 1; j < paths.size(); ++j)
        if (!paths[i].empty() && !paths[j].empty() &&
            std::filesystem::weakly_canonical(std::filesystem::absolute(paths[i])) ==
            std::filesystem::weakly_canonical(std::filesystem::absolute(paths[j])))
          throw std::runtime_error("Each SLAM output needs a different destination");
  }

  void save(const slam::VoxelSlamEngine& engine) const {
    const auto stats = engine.stats();
    if(!references.empty()) {engine.export_references(references);std::cout<<"[ATLAS REFERENCES] "<<references<<'\n';}
    if (!session_report.empty()) {
      engine.export_session_report(session_report);
      std::cout << "[ATLAS SLAM] session_report=" << session_report << '\n';
    }
    // An output coverage mask may be empty while the internal tracking map is
    // populated. Keep exporting trajectory/diagnostics even in that case.
    if (stats.map_voxels != 0 && !engine.map_points(1).empty()) {
      if ((stats.fatal_error || stats.state == slam::TrackingState::Lost) &&
          (!map.empty() || !ply.empty() || !preview_ply.empty() || !full_rgb_ply.empty() || !rgb_archive.empty() || !trajectory.empty()))
        std::cerr << "[ATLAS SLAM] partial local map; tracking stopped; exporting accepted scans only\n";
      if (!map.empty()) { engine.save_map(map); std::cout << "[ATLAS SLAM] map=" << map << '\n'; }
      if (!ply.empty()) { engine.export_ply(ply); std::cout << "[ATLAS SLAM] PLY=" << ply << '\n'; }
    } else if (!map.empty() || !ply.empty()) {
      std::cerr << "[ATLAS SLAM] no stable points in output coverage; map and PLY outputs were not created; RAW and trajectory remain available\n";
    }
    if (!trajectory.empty()) {
      engine.export_trajectory(trajectory);
      std::cout << "[ATLAS SLAM] trajectory=" << trajectory << '\n';
      if (stats.scans_accepted == 0)
        std::cerr << "[ATLAS SLAM] trajectory is empty: no accepted poses\n";
    }
    if (!full_rgb_ply.empty()) {
      engine.export_full_rgb_ply(full_rgb_ply);
      std::cout << "[ATLAS CAMERA] complete geometry with provisional RGB=" << full_rgb_ply << '\n';
    }
    if (!preview_ply.empty()) {
      // The caller has finished acquisition. This separate archive is allowed
      // even after display expiry and is intentionally created when empty.
      engine.export_preview_ply(preview_ply);
      std::cout << "[ATLAS CAMERA] provisional RGB PLY=" << preview_ply
                << "; camera-colored vertices only; calibration remains unverified\n";
    }
  }
};

inline const char* tracking_state_name(slam::TrackingState state) {
  switch (state) {
    case slam::TrackingState::Uninitialized: return "uninitialized";
    case slam::TrackingState::Initializing: return "initializing";
    case slam::TrackingState::Tracking: return "tracking";
    case slam::TrackingState::Lost: return "lost";
  }
  return "unknown";
}

/// Coordinates are local SLAM/world coordinates, never a geographic claim.
inline sensors::LidarFrame map_snapshot(const std::vector<slam::MapPoint>& points,
                                       const std::optional<slam::PoseEstimate>& pose) {
  sensors::LidarFrame frame;
  if (pose) frame.timestamp = pose->timestamp;
  frame.points.reserve(points.size());
  for (const auto& point : points) {
    frame.points.push_back({.x_m = static_cast<float>(point.x_m),
                            .y_m = static_cast<float>(point.y_m),
                            .z_m = static_cast<float>(point.z_m),
                            .reflectivity = point.reflectivity, .rgb = point.rgb, .has_color = point.has_color});
  }
  return frame;
}

inline sensors::LidarFrame map_snapshot(const slam::VoxelSlamEngine& engine, size_t maximum_points,
                                       bool provisional_rgb = false) {
  const auto pose = engine.latest_pose();
  return map_snapshot(provisional_rgb ? engine.observed_rgb_map_points(maximum_points)
                                      : engine.map_points(maximum_points), pose);
}

#ifdef ATLAS_HAS_UI_STREAM
inline void publish_slam_snapshot(const slam::VoxelSlamEngine& engine,
                                  ui::UiStreamServer& server, size_t maximum_points) {
  if (!server.stats().client_connected) return;
  const auto stats = engine.stats();
  const auto accepted_pose = engine.latest_pose();
  auto reference = engine.reference_status();
  const bool provisional_rgb = stats.preview_rgb_enabled;
  std::optional<sensors::LidarFrame> snapshot;
  ui::wire::ReferenceWallSelection wall;
  if (!stats.queue_capacity_bytes || stats.queued_bytes < stats.queue_capacity_bytes / 4) {
    if (provisional_rgb) {
      wall.reference_id = reference.reference_id;
      wall.reference_timestamp_ns = reference.timestamp_ns;
      snapshot = map_snapshot(engine.observed_rgb_map_points(maximum_points, reference, wall.point_indices),
                              accepted_pose);
    } else {
      snapshot = map_snapshot(engine.map_points(maximum_points), accepted_pose);
    }
  }
  // Collect the complete bundle before publishing it. A concurrent revisit
  // can change both pose and map coordinates between the individual reads.
  const auto latest_stats = engine.stats();
  if (stats.live_loop_closures != latest_stats.live_loop_closures) return;
  if (provisional_rgb && !latest_stats.preview_rgb_active) {
    snapshot.emplace();
    if (accepted_pose) snapshot->timestamp = accepted_pose->timestamp;
  }
  if (stats.live_loop_enabled) {
    ui::wire::LiveLoopStatus loops;
    if (accepted_pose) loops.timestamp_ns = accepted_pose->timestamp.nanoseconds;
    loops.enabled = true;
    loops.revision = loops.loop_count = stats.live_loop_closures;
    if (loops.loop_count) loops.message = "Ref. " + std::to_string(stats.live_loop_last_reference_id) +
        " · " + (stats.live_loop_last_reference_rank < 3 ? "corrección parcial " : "corrección completa ") +
        std::to_string(stats.live_loop_last_reference_rank) + "/3";
    server.publish_loop_closure(loops);
  }
  ui::wire::SlamStatus status;
  switch (stats.state) {
    case slam::TrackingState::Uninitialized: status.state = ui::wire::SlamTrackingState::Uninitialized; break;
    case slam::TrackingState::Initializing: status.state = ui::wire::SlamTrackingState::Initializing; break;
    case slam::TrackingState::Tracking: status.state = ui::wire::SlamTrackingState::Tracking; break;
    case slam::TrackingState::Lost: status.state = ui::wire::SlamTrackingState::Lost; break;
  }
  status.fatal_error = stats.fatal_error;
  status.scans_accepted = stats.scans_accepted;
  status.scans_rejected = stats.scans_rejected;
  status.message = stats.message;
  if (stats.recovery_active && !stats.fatal_error && !status.message.starts_with("RECOVERING:"))
    status.message = "RECOVERING: " + status.message;
  if (accepted_pose) status.timestamp_ns = accepted_pose->timestamp.nanoseconds;
  server.publish_slam_status(status);
  ui::wire::SlamPoseStatus pose_status;
  if (accepted_pose) {
    pose_status.timestamp_ns = accepted_pose->timestamp.nanoseconds;
    pose_status.valid_pose = true;
    pose_status.tracking = stats.state == slam::TrackingState::Tracking && !stats.fatal_error;
    pose_status.segment_id = accepted_pose->segment_id;
    pose_status.x_m = accepted_pose->x_m;
    pose_status.y_m = accepted_pose->y_m;
    pose_status.z_m = accepted_pose->z_m;
  }
  server.publish_slam_pose(pose_status);
  if (!pose_status.tracking) {
    wall.point_indices.clear();
    const bool paused_candidate = !stats.fatal_error && stats.state == slam::TrackingState::Lost &&
        reference.stage == slam::ReferenceStage::Candidate && reference.reference_id > 0;
    reference.stage = slam::ReferenceStage::Suspended;
    if (!paused_candidate) {
      reference.reference_id = 0;
      reference.held_seconds = 0;
      if (stats.fatal_error || reference.timestamp_ns != 0)
        reference.message = "Espera seguimiento activo para confirmar referencias";
    }
  }
  server.publish_structural_reference(reference);
  ui::wire::CameraSyncStatus camera;
  camera.timestamp_ns = status.timestamp_ns;
  camera.continuous = stats.camera_sync_continuous;
  camera.ready = stats.camera_sync_ready;
  camera.provisional = stats.preview_rgb_active;
  camera.archive_error = !stats.preview_archive_error.empty();
  camera.state = stats.camera_sync_state == "synchronized" ? 2 :
                 stats.camera_sync_state == "stale" ? 3 :
                 stats.camera_sync_state == "reacquiring" ? 4 :
                 stats.camera_sync_state == "error" ? 5 :
                 stats.camera_sync_continuous ? 1 : 0;
  camera.offset_ns = stats.camera_sync_offset_ns;
  camera.uncertainty_ns = stats.camera_sync_uncertainty_ns;
  camera.age_ns = stats.camera_sync_age_ns;
  camera.drift_ppm = stats.camera_sync_drift_ppm;
  camera.validation_correlation = stats.camera_sync_validation_correlation;
  camera.display_colored = stats.preview_colored_voxels;
  camera.map_voxels = stats.map_voxels;
  camera.archive_colored = stats.preview_export_colored_voxels;
  camera.display_drops = stats.preview_display_dropped;
  camera.message = camera.archive_error ? stats.preview_archive_error : stats.camera_sync_reason;
  server.publish_camera_sync_status(camera);
  if (snapshot) server.publish_map_snapshot(*snapshot, provisional_rgb, std::move(wall));
}
#endif

// Keep status records on one line and make quoted fields JSON-decodable by the
// supervisor, including diagnostic reasons containing quotes or line breaks.
inline std::string quoted_status_text(const std::string& text) {
  constexpr char hex[] = "0123456789abcdef";
  std::string result = "\"";
  for (const unsigned char ch : text) {
    if (ch == '"' || ch == '\\') { result += '\\'; result += static_cast<char>(ch); }
    else if (ch < 0x20) {
      result += "\\u00"; result += hex[ch >> 4]; result += hex[ch & 0xf];
    } else result += static_cast<char>(ch);
  }
  return result + '"';
}

inline void print_slam_status(const slam::VoxelSlamEngine& engine) {
  const auto stats = engine.stats();
  const auto reference = engine.reference_status();
  std::cout << "[ATLAS SLAM] state=" << tracking_state_name(stats.state)
            << " scans=" << stats.scans_processed << " accepted=" << stats.scans_accepted
            << " rejected=" << stats.scans_rejected
            << " voxels=" << stats.map_voxels << " blocks=" << stats.map_blocks
            << " map_capacity_pct=" << stats.map_capacity_percent
            << " candidates=" << stats.candidate_voxels << " cleared=" << stats.cleared_voxels
            << " provisional_reference=" << stats.provisional_matching_voxels
            << " contradicted_candidates=" << stats.contradicted_candidate_voxels
            << " expired_candidates=" << stats.expired_candidate_voxels
            << " temporal_skipped=" << stats.temporal_skipped_scans
            << " temporal_capacity_deferred=" << stats.temporal_capacity_deferred_candidates
            << " temporal_capacity_scans=" << stats.temporal_capacity_limited_scans
            << " temporal_capacity_last=" << stats.temporal_capacity_deferred_last_scan
            << " colored=" << stats.colored_points << " color_conflicts=" << stats.color_conflicts
            << " rgb_preview_active=" << stats.preview_rgb_active
            << " rgb_preview_voxels=" << stats.preview_colored_voxels
            << " rgb_preview_export_voxels=" << stats.preview_export_colored_voxels
            << " rgb_sync=" << stats.camera_sync_state
            << " rgb_uncertainty_ms=" << stats.camera_sync_uncertainty_ns / 1e6
            << " rgb_drift_ppm=" << stats.camera_sync_drift_ppm
            << " rgb_display_drops=" << stats.preview_display_dropped
            << " rgb_backlog_drops=" << stats.preview_backlog_dropped_scans
            << " rgb_deferred_scans=" << stats.preview_deferred_scans
            << " rgb_backpressure=" << stats.preview_backpressure_active
            << " rmse_m=" << stats.last_rmse_m
            << " correspondences=" << stats.last_correspondences
            << " reference_regions=" << stats.last_reference_regions
            << " effective_correspondences=" << stats.last_effective_correspondences
            << " change_candidates=" << stats.last_change_candidate_points
            << " change_candidates_total=" << stats.change_candidate_points
            << " rejected_events=" << stats.rejected_events
            << " queue_bytes=" << stats.queued_bytes << " peak_queue_bytes=" << stats.peak_queued_bytes
            << " fatal_error=" << stats.fatal_error
            << " recovery_active=" << stats.recovery_active
            << " recovery_attempts=" << stats.recovery_attempts
            << " recent_scan_checks=" << stats.recent_scan_checks
            << " recent_scan_agreements=" << stats.recent_scan_agreements
            << " recovery_successes=" << stats.recovery_successes
            << " recovery_confirmations=" << stats.recovery_confirmation_scans
            << " recovery_reason=" << quoted_status_text(stats.recovery_last_reason);
  std::cout << " reference_stage=" << static_cast<unsigned>(reference.stage)
            << " reference_count=" << reference.reference_count
            << " reference_hold_s=" << reference.held_seconds
            << " reference_message=" << quoted_status_text(reference.message)
            << " live_loop_enabled=" << stats.live_loop_enabled
            << " live_loop_closures=" << stats.live_loop_closures
            << " live_loop_partial_closures=" << stats.live_loop_partial_closures
            << " live_loop_attempts=" << stats.live_loop_attempts
            << " live_loop_last_reason=" << quoted_status_text(stats.live_loop_last_reason)
            << " live_loop_last_reference_id=" << stats.live_loop_last_reference_id
            << " live_loop_last_reference_rank=" << stats.live_loop_last_reference_rank
            << " live_loop_last_displacement_m=" << stats.live_loop_last_displacement_m
            << " live_loop_last_rotation_rad=" << stats.live_loop_last_rotation_rad;
  if (const auto pose = engine.latest_pose())
    std::cout << " position_m=(" << pose->x_m << ',' << pose->y_m << ',' << pose->z_m << ')';
  std::cout << " message=" << quoted_status_text(stats.message) << '\n' << std::flush;
}

}  // namespace atlas::apps
