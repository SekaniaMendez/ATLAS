#pragma once

#include <atlas/slam/ISlamEngine.hpp>
#include <atlas/slam/StructuralReference.hpp>
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <atlas/slam/SparseVoxelMap.hpp>
#include <atlas/slam/voxel_slam_config.hpp>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace atlas::slam {

struct SlamStats {
  bool live_loop_enabled = false;
  uint64_t live_loop_closures = 0;
  uint64_t live_loop_partial_closures = 0;
  uint64_t live_loop_attempts = 0;
  std::string live_loop_last_reason;
  uint32_t live_loop_last_reference_id = 0;
  uint32_t live_loop_last_reference_rank = 0;
  double live_loop_last_displacement_m = 0;
  double live_loop_last_rotation_rad = 0;
  bool recovery_active = false;
  uint64_t recovery_attempts = 0, recovery_successes = 0;
  uint64_t recovery_history_attempts = 0, recovery_history_successes = 0;
  uint64_t recent_scan_checks = 0, recent_scan_agreements = 0;
  uint32_t recovery_confirmation_scans = 0;
  std::string recovery_last_reason;
  uint64_t scans_processed = 0;
  uint64_t scans_accepted = 0;
  uint64_t scans_rejected = 0;
  uint64_t rejected_events = 0;
  uint64_t map_voxels = 0;
  uint64_t map_blocks = 0;
  unsigned map_capacity_percent = 0; // maximum utilization of the two maps' row-storage and block limits
  uint64_t imu_samples = 0;
  uint64_t candidate_voxels = 0;
  uint64_t colored_points = 0;
  uint64_t color_conflicts = 0;
  bool preview_rgb_enabled = false; // the session requested an observed-RGB-only display
  bool preview_rgb_active = false; // current experimental display permission, never evidence
  uint64_t preview_colored_voxels = 0; // separate from trusted colored_points
  uint64_t preview_export_colored_voxels = 0; // historical, explicitly opt-in
  uint64_t preview_display_dropped = 0;
  uint64_t preview_backlog_dropped_scans = 0;
  uint64_t preview_deferred_scans = 0; // optional RGB work skipped to protect sensor processing
  bool preview_backpressure_active = false;
  std::string preview_archive_error;
  bool camera_sync_continuous = false, camera_sync_ready = false;
  std::string camera_sync_state = "disabled", camera_sync_reason;
  int64_t camera_sync_offset_ns = 0;
  uint64_t camera_sync_uncertainty_ns = UINT64_MAX, camera_sync_age_ns = UINT64_MAX;
  double camera_sync_training_correlation = 0, camera_sync_validation_correlation = 0;
  double camera_sync_peak_margin = 0, camera_sync_drift_ppm = 0;
  uint64_t provisional_matching_voxels = 0;
  uint64_t cleared_voxels = 0;
  uint64_t contradicted_candidate_voxels = 0;
  uint64_t expired_candidate_voxels = 0;
  uint64_t temporal_skipped_scans = 0;
  uint64_t temporal_capacity_deferred_candidates = 0;
  uint64_t temporal_capacity_limited_scans = 0;
  size_t temporal_capacity_deferred_last_scan = 0;
  size_t queued_bytes = 0;
  size_t queue_capacity_bytes = 0;
  size_t peak_queued_bytes = 0;
  double last_rmse_m = 0.0;
  size_t last_correspondences = 0;
  size_t last_reference_regions = 0;
  double last_effective_correspondences = 0.0;
  uint64_t change_candidate_points = 0;
  size_t last_change_candidate_points = 0;
  bool fatal_error = false;
  TrackingState state = TrackingState::Uninitialized;
  std::string message = "Waiting for sensor data";
};

struct TrackingGapEvent {
  uint64_t last_accepted_timestamp_ns = 0;
  uint64_t resumed_timestamp_ns = 0; // zero means the gap remains open
  uint64_t discarded_events = 0;
  std::string reason;
};

/// Single-sensor local mapping prototype. Callbacks only enqueue bounded copies;
/// one worker owns scan assembly, registration and the voxel maps. Public reads
/// return copies under a mutex. Caller must stop producers before finish.
/// reset() requires that ALL other calls (including readers) have stopped.
/// IMU must share sensor_id and device clock with LiDAR when use_imu is enabled.
class VoxelSlamEngine final : public ISlamEngine {
 public:
  explicit VoxelSlamEngine(VoxelSlamConfig config = {});
  ~VoxelSlamEngine() override;
  VoxelSlamEngine(const VoxelSlamEngine&) = delete;
  VoxelSlamEngine& operator=(const VoxelSlamEngine&) = delete;
  void on_lidar_frame(const sensors::LidarFrame&) override;
  bool submit_camera_image(sensors::CameraRgbFrame frame);
  void on_imu_sample(const imu::ImuSample&) override;
  void reset() override;
  [[nodiscard]] std::optional<PoseEstimate> latest_pose() const override;
  [[nodiscard]] SlamStats stats() const;
  [[nodiscard]] StructuralReferenceStatus reference_status() const;
  void export_references(const std::filesystem::path& new_file) const;
  [[nodiscard]] std::vector<MapPoint> map_points(size_t max_points) const;
  /// Presentation copy only. Provisional RGB is never stored in the SLAM map,
  /// used as temporal evidence, or included by save_map/export_ply.
  [[nodiscard]] std::vector<MapPoint> preview_map_points(size_t max_points) const;
  /// Current, camera-observed representatives within output coverage, capped after selection.
  [[nodiscard]] std::vector<MapPoint> observed_rgb_map_points(size_t max_points) const;
  /// Indices of RGB representatives supported by the displayed reference's
  /// current wall observation. RGB and the returned point order are unchanged.
  [[nodiscard]] std::vector<MapPoint> observed_rgb_map_points(size_t max_points,
      const StructuralReferenceStatus& reference, std::vector<uint32_t>& wall_indices) const;
  [[nodiscard]] std::vector<PoseEstimate> trajectory() const;
  [[nodiscard]] std::vector<TrackingGapEvent> tracking_gaps() const;
  /// Backpressure for unpaced replay/tests. Does not close the current scan.
  void wait_until_idle();
  /// Drain all enqueued events, process a final partial scan if valid, and stop.
  /// Idempotent. Incomplete IMU coverage is reported as a rejected scan.
  void finish();
  /// New destinations only; never overwrite a prior capture/result.
  void save_map(const std::filesystem::path& new_directory) const;
  void export_ply(const std::filesystem::path& new_file) const;
  /// Opt-in experimental RGB subset, including valid black pixels. Requires
  /// finish() and persist_colors_for_export; creates a new file even if empty.
  /// Historical accepted colors survive TTL expiry but are never verified.
  void export_preview_ply(const std::filesystem::path& new_file) const;
  /// Full geometry with provisional RGB where available and explicit has_color
  /// elsewhere. Streamed from the disk archive; no intensity-as-RGB substitution.
  void export_full_rgb_ply(const std::filesystem::path& new_file) const;
  void export_trajectory(const std::filesystem::path& new_file) const;
  /// Coordinate frame and quality metadata without storing a point-cloud archive.
  void export_session_report(const std::filesystem::path& new_file) const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace atlas::slam
