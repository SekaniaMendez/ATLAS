#include <atlas/slam/VoxelSlamEngine.hpp>
#include <atlas/storage/VoxelMapArchive.hpp>
#include "ImuTracker.hpp"
#include "MotionTrajectory.hpp"
#include "VoxelRegistration.hpp"
#include "DirectionalMapView.hpp"
#include "TemporalCanvas.hpp"
#include "MapGrowthBudget.hpp"
#include "RegistrationChangeFilter.hpp"
#include "CameraColorizer.hpp"
#include "CameraPreview.hpp"
#include "LivePhotoSectors.hpp"
#include "SemanticGuide.hpp"
#include "CameraPreviewArchive.hpp"
#include "RecoveryMatcher.hpp"
#include "RecoveryReferenceHistory.hpp"
#include "StructuralReferenceService.hpp"
#include "LiveMapCorrection.hpp"
#include "ReferenceAimGuidance.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_set>
#include <variant>

namespace atlas::slam {
namespace {
using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;
Rotation rotation(const PoseEstimate& p) { return {p.qw, p.qx, p.qy, p.qz}; }
Vector position(const PoseEstimate& p) { return {p.x_m, p.y_m, p.z_m}; }
void assign(PoseEstimate& p, const Vector& t, const Rotation& r) {
  p.x_m = t.x(); p.y_m = t.y(); p.z_m = t.z();
  p.qx = r.x(); p.qy = r.y(); p.qz = r.z(); p.qw = r.w();
}
bool positive(double value) { return std::isfinite(value) && value > 0; }
VoxelRegistrationConfig tracking_registration_config(VoxelRegistrationConfig config) {
  // Balance is a separate measured hypothesis after ordinary registration
  // fails, rather than changing every otherwise healthy pose from startup.
  config.balance_reference_regions = false;
  return config;
}
VoxelRegistrationConfig retry_registration_config(VoxelRegistrationConfig config) {
  // Keep every geometric acceptance gate; only give an otherwise valid solve
  // more iterations before freezing a live map for relocalization.
  config.max_iterations=std::min<size_t>(100,std::max<size_t>(30,config.max_iterations*2));
  return config;
}
std::string registration_failure_message(const RegistrationResult& result,
                                         const VoxelRegistrationConfig& config) {
  switch (result.failure) {
    case RegistrationFailure::InsufficientCorrespondences: {
      const auto required = std::max(config.minimum_correspondences,
          static_cast<size_t>(std::ceil(result.query_count * config.minimum_correspondence_ratio)));
      return "Insufficient map support: " + std::to_string(result.correspondences) + "/" +
          std::to_string(result.query_count) + " correspondences; require " + std::to_string(required);
    }
    case RegistrationFailure::DegenerateGeometry:
      return "Degenerate geometry: observe surfaces in more directions";
    case RegistrationFailure::DidNotConverge:
      return "Scan registration did not converge after " + std::to_string(result.iterations) +
          " iterations; last step " + std::to_string(result.last_translation_step_m) + " m / " +
          std::to_string(result.last_rotation_step_rad) + " rad (limits " +
          std::to_string(config.convergence_translation_m) + " m / " +
          std::to_string(config.convergence_rotation_rad) + " rad), RMSE=" +
          std::to_string(result.rmse_m) + " m, correspondences=" + std::to_string(result.correspondences) +
          "/" + std::to_string(result.query_count);
    case RegistrationFailure::ExcessiveCorrection:
      return "Scan registration correction exceeds configured translation or rotation limit";
    case RegistrationFailure::ExcessiveResidual:
      return "Scan registration residual exceeds configured limit: RMSE=" +
          std::to_string(result.rmse_m) + " m";
    case RegistrationFailure::InsufficientPoints:
      return "Insufficient usable points for scan registration";
    case RegistrationFailure::EmptyMap:
      return "Scan registration reference map is empty";
    case RegistrationFailure::InvalidInput:
      return "Invalid pose prediction for scan registration";
    case RegistrationFailure::NumericalFailure:
      return "Scan registration numerical solver failed";
    case RegistrationFailure::None:
      return "Scan registration rejected without a result";
  }
  return "Scan registration rejected";
}
void validate(const VoxelSlamConfig& c) {
  c.view_mask.validate();
  c.output_view_mask.validate();
  if (c.camera_preview.enabled && c.camera_fusion.clock_alignment_verified)
    throw std::invalid_argument("Strict camera fusion and provisional RGB preview are mutually exclusive");
  if (!c.scan_duration_ns || c.scan_duration_ns > c.max_scan_duration_ns ||
      c.max_scan_duration_ns > UINT32_MAX || c.minimum_scan_points < 6 ||
      c.maximum_scan_points < c.minimum_scan_points || c.maximum_scan_points > 1'000'000 ||
      !positive(c.input_voxel_size_m) || !positive(c.maximum_range_m) ||
      !std::isfinite(c.minimum_range_m) || c.minimum_range_m < 0 ||
      c.maximum_range_m <= c.minimum_range_m || !c.max_queue_bytes || !c.max_pending_scans ||
      !c.max_canvas_blocks || !c.max_matching_blocks || !c.max_trajectory_poses ||
      !c.max_canvas_block_storage_bytes || !c.max_matching_block_storage_bytes ||
      !c.imu_initialization_ns || c.minimum_initialization_imu_samples < 2 ||
      !c.maximum_imu_gap_ns || c.imu_history_ns < c.imu_initialization_ns ||
      c.imu_history_ns - c.imu_initialization_ns < c.max_scan_duration_ns ||
      c.maximum_imu_samples < c.minimum_initialization_imu_samples ||
      !positive(c.gravity_m_s2) || !positive(c.stationary_gyro_limit_rad_s) ||
      !positive(c.maximum_initialization_gyro_bias_rad_s) || !positive(c.stationary_gyro_stddev_rad_s) ||
      !positive(c.stationary_accel_tolerance_m_s2) || !positive(c.stationary_accel_stddev_m_s2) ||
      !positive(c.maximum_prediction_interval_s) || !positive(c.maximum_speed_m_s) ||
      !positive(c.matching_keyframe_translation_m) || !positive(c.matching_keyframe_rotation_rad) ||
      (c.temporal_canvas.enabled && c.canvas.voxel_size_m > c.matching_map.voxel_size_m) ||
      !std::isfinite(c.velocity_smoothing) || c.velocity_smoothing < 0 || c.velocity_smoothing > 1)
    throw std::invalid_argument("Invalid VoxelSlamConfig: sizes, durations and thresholds must be bounded and positive");
  double norm = 0;
  for (double v : c.imu_to_lidar_rotation_xyzw) norm += v * v;
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3)
    throw std::invalid_argument("IMU-to-LiDAR rotation must be a finite unit quaternion");
}
class NewFile {
 public:
  explicit NewFile(const std::filesystem::path& path) {
    file_ = std::fopen(path.string().c_str(), "wx");
    if (!file_) throw std::runtime_error("Cannot create new output file: " + path.string());
  }
  ~NewFile() { if (file_) std::fclose(file_); }
  FILE* get() const { return file_; }
  void close() {
    const bool failed = std::ferror(file_);
    const int result = std::fclose(file_);
    file_ = nullptr;
    if (failed || result) throw std::runtime_error("Failed to write SLAM output file");
  }
 private:
  FILE* file_ = nullptr;
};
}

class VoxelSlamEngine::Impl {
 public:
  explicit Impl(VoxelSlamConfig config)
      : config_(std::move(config)), canvas_(config_.canvas), matching_(config_.matching_map),
        output_view_(config_.output_view_mask.enabled),
        registration_(tracking_registration_config(config_.registration)),
        retry_registration_(retry_registration_config(tracking_registration_config(config_.registration))),
        balanced_registration_(retry_registration_config(config_.registration)), imu_(config_),
        motion_(config_.motion_compensation, config_.maximum_speed_m_s),
        references_(config_.structural_references_enabled, config_.live_loop_closure_enabled,
                    config_.camera_preview.enabled ? std::optional(config_.canvas.voxel_size_m) : std::nullopt),
        temporal_(config_.temporal_canvas, config_.max_canvas_blocks, config_.max_matching_blocks,
                  config_.max_canvas_block_storage_bytes, config_.max_matching_block_storage_bytes),
        change_filter_({.enabled = config_.geometric_change_filter_enabled}),
        colorizer_(config_.camera_fusion),
        continuous_sync_(config_.camera_preview.enabled && config_.camera_preview.continuous_time_sync
            ? std::make_shared<ContinuousCameraSync>(config_.camera_preview.lidar_clock) : nullptr),
        preview_colorizer_(config_.camera_preview, [] { return std::chrono::steady_clock::now(); }, continuous_sync_),
        preview_colors_(config_.camera_preview.maximum_display_voxels),
        preview_archive_(config_.camera_preview.persist_colors_for_export
            ? std::make_unique<CameraRgbArchive>(config_.camera_preview.rgb_archive_path) : nullptr) {
    validate(config_);
    if (config_.camera_preview.enabled && !config_.camera_preview.semantic_directory.empty())
      semantic_ = std::make_unique<SemanticGuide>(config_.camera_preview.semantic_directory);
    if (config_.camera_preview.enabled && !config_.camera_preview.photo_sector_directory.empty())
      photo_sectors_ = std::make_unique<LivePhotoSectors>(config_.camera_preview.photo_sector_directory);
    stats_.live_loop_enabled = config_.live_loop_closure_enabled && config_.structural_references_enabled;
    worker_ = std::thread([this] { run(); });
  }
  ~Impl() { finish(); }
  using Event = std::variant<sensors::LidarFrame, imu::ImuSample>;
  struct QueuedEvent { Event value; size_t bytes; };
  struct TimedPoint { sensors::LidarPoint point; uint64_t time; };
  struct Scan {
    uint64_t begin = 0, end = 0;
    std::vector<TimedPoint> points;
    bool incomplete_at_eof = false;
  };

  void enqueue(const sensors::LidarFrame& frame) {
    if (frame.points.size() > config_.maximum_scan_points) {
      rejected_input_.fetch_add(1); return;
    }
    const size_t bytes = sizeof(QueuedEvent) + frame.points.size() * sizeof(sensors::LidarPoint);
    std::lock_guard lock(queue_mutex_);
    if (!can_enqueue(bytes)) return;
    try { queue_.push_back({frame, bytes}); }
    catch (...) { overflow_.store(true); rejected_input_.fetch_add(1); wake_.notify_one(); return; }
    queued_bytes_ += bytes; peak_queued_bytes_ = std::max(peak_queued_bytes_, queued_bytes_);
    wake_.notify_one();
  }
  void enqueue(const imu::ImuSample& sample) {
    if (continuous_sync_ && sync_sensor_identity_.load()==sample.sensor_id &&
        sample.timestamp.source==config_.camera_preview.lidar_clock) {
      bool running;
      {std::lock_guard lock(queue_mutex_);running=!stopping_&&!finished_;}
      if(running)continuous_sync_->gyro(sample);
    }
    std::lock_guard lock(queue_mutex_);
    const size_t bytes = sizeof(QueuedEvent);
    if (!can_enqueue(bytes)) return;
    try { queue_.push_back({sample, bytes}); }
    catch (...) { overflow_.store(true); rejected_input_.fetch_add(1); wake_.notify_one(); return; }
    queued_bytes_ += bytes; peak_queued_bytes_ = std::max(peak_queued_bytes_, queued_bytes_);
    wake_.notify_one();
  }
  void wait_until_idle() {
    {
      std::unique_lock lock(queue_mutex_);
      idle_.wait(lock, [this] { return queue_.empty() && !busy_; });
    }
    if (config_.structural_references_enabled) references_.wait_until_idle();
  }
  void finish() {
    std::lock_guard finish_lock(finish_mutex_);
    {
      std::lock_guard lock(queue_mutex_);
      stopping_ = true;
    }
    wake_.notify_all();
    if (worker_.joinable()) worker_.join();
    if (semantic_) semantic_->finish();
    if (photo_sectors_) photo_sectors_->finish();
    references_.finish();
    std::lock_guard lock(state_mutex_);
    if (references_.failed() && !stats_.fatal_error) fail(references_.fatal_reason());
    if (pose_ && !stats_.fatal_error && stats_.state == TrackingState::Tracking && !stats_.recovery_active)
      accept_structural_revisit(*pose_);
  }
  StructuralReferenceStatus reference_status() const {
    std::lock_guard lock(state_mutex_);
    auto status = references_.status(&map_correction_);
    if (!pose_ || stats_.state != TrackingState::Tracking || stats_.fatal_error || references_.failed() ||
        !status.reference_id || status.stage == ReferenceStage::Suspended) {
      status.guidance = ReferenceGuidance::None;
      status.guidance_target.reset();
      return status;
    }
    const auto& front = config_.output_view_mask.enabled ? config_.output_view_mask : config_.view_mask;
    add_reference_aim_instruction(status, map_correction_.apply(*pose_), front.forward_yaw_degrees);
    return status;
  }
  void export_references(const std::filesystem::path& path) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    references_.save(path, &map_correction_);
  }
  SlamStats stats() const {
    SlamStats result;
    {
      std::lock_guard lock(state_mutex_);
      result = stats_;
      const auto diagnostics = references_.diagnostics();
      result.live_loop_attempts = diagnostics.attempts;
      result.live_loop_last_reason = diagnostics.reason;
      if (references_.failed() && !result.fatal_error) {
        result.fatal_error = true;
        result.state = TrackingState::Lost;
        result.message = references_.fatal_reason();
      }
      result.preview_rgb_enabled = config_.camera_preview.enabled;
      result.preview_rgb_active = preview_colorizer_.active();
      if (!result.preview_rgb_active) { preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0; }
      result.preview_colored_voxels = preview_colors_.size();
      result.preview_display_dropped = preview_colors_.dropped_updates();
      if (preview_archive_) {
        result.preview_export_colored_voxels = preview_archive_->size();
        result.preview_archive_error = preview_archive_->last_error();
      }
      result.camera_sync_continuous = config_.camera_preview.continuous_time_sync;
      if (continuous_sync_) {
        const auto sync=preview_colorizer_.sync_estimate();
        result.camera_sync_ready=sync.ready;result.camera_sync_state=sync.state;result.camera_sync_reason=sync.reason;
        result.camera_sync_offset_ns=sync.offset_ns;result.camera_sync_uncertainty_ns=sync.uncertainty_ns;
        result.camera_sync_age_ns=sync.age_ns;result.camera_sync_training_correlation=sync.training_correlation;
        result.camera_sync_validation_correlation=sync.validation_correlation;result.camera_sync_peak_margin=sync.peak_margin;
        result.camera_sync_drift_ppm=sync.drift_ppm;
      }
    }
    {
      std::lock_guard lock(queue_mutex_);
      result.queued_bytes = queued_bytes_;
      result.queue_capacity_bytes = config_.max_queue_bytes;
      result.peak_queued_bytes = peak_queued_bytes_;
    }
    result.rejected_events += rejected_input_.load();
    return result;
  }
  std::optional<PoseEstimate> pose() const {
    std::lock_guard lock(state_mutex_);
    auto pose = pose_;
    if (pose) { *pose = map_correction_.apply(*pose); pose->state = stats_.state; }
    return pose;
  }
  std::vector<PoseEstimate> trajectory() const {
    std::lock_guard lock(state_mutex_);
    auto result = trajectory_;
    if (!map_correction_.empty())
      for (auto& pose : result) pose = map_correction_.apply(pose);
    return result;
  }
  std::vector<TrackingGapEvent> gaps() const {
    std::lock_guard lock(state_mutex_); return tracking_gaps_;
  }
  std::vector<MapPoint> points(size_t maximum, bool preview = false) const {
    std::lock_guard lock(state_mutex_);
    std::vector<MapPoint> result;
    if (!maximum) return result;
    const size_t count = output_view_.size(canvas_);
    const size_t stride = count / maximum + (count % maximum != 0);
    result.reserve(std::min(maximum, count));
    size_t index = 0, next_index = 0;
    output_view_.for_each(canvas_, [&](const MapPoint& point) {
      if (index++ >= next_index && result.size() < maximum && (!semantic_ || !semantic_->excluded(point))) {
        result.push_back(point);
        next_index = index - 1 + std::max<size_t>(1, stride);
      }
    });
    if (preview) {
      if (preview_colorizer_.active()) {
        if (!preview_backpressure_) preview_colors_.prune(canvas_);
        preview_colors_.apply(canvas_, result);
        if (!preview_colorizer_.active()) {
          for (auto& point : result) {
            if (const auto* voxel = canvas_.find_at(point); voxel && !voxel->samples.empty())
              point = voxel->samples.back();
          }
          preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0;
        }
      } else { preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0; }
    }
    if (!map_correction_.empty())
      for (auto& point : result) point = map_correction_.apply(point);
    return result;
  }
  std::vector<MapPoint> observed_rgb_points(size_t maximum, const StructuralReferenceStatus* reference,
                                            std::vector<uint32_t>& wall_indices) const {
    std::lock_guard lock(state_mutex_);
    wall_indices.clear();
    if (!preview_colorizer_.active()) return {};
    auto result = preview_colors_.colored_points(canvas_, maximum, &output_view_);
    if (semantic_) std::erase_if(result, [&](const MapPoint& p){ return semantic_->excluded(p); });
    if (reference && reference->stage == ReferenceStage::Holding && stats_.state == TrackingState::Tracking &&
        !stats_.fatal_error && !stats_.recovery_active) {
      if (const auto support = references_.wall_support(*reference); support && !support->cells.empty()) {
        // Match native voxel IDs before time-dependent display correction. Only
        // visit the bounded, already selected RGB representatives.
        for (size_t i = 0; i < result.size(); ++i)
          if (support->contains(canvas_, result[i])) wall_indices.push_back(static_cast<uint32_t>(i));
      }
    }
    if (!map_correction_.empty())
      for (auto& point : result) point = map_correction_.apply(point);
    if (!preview_colorizer_.active()) {
      wall_indices.clear();
      return {};
    }
    return result;
  }
  void save(const std::filesystem::path& path) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    if (!output_view_.size(canvas_)) throw std::runtime_error("Cannot save an empty output SLAM map");
    size_t archived_voxels = output_view_.size(canvas_);
    if (!map_correction_.empty()) {
      auto config = canvas_.config();
      config.bounds.reset(); // Admission bounds were expressed in the original odometry frame.
      SparseVoxelMap corrected(config);
      for_each_archive_point([&](const MapPoint& point) {
        if (corrected.insert(point) != VoxelInsertResult::Inserted)
          throw std::runtime_error("Corrected sample outside archive coordinate range");
      });
      archived_voxels = corrected.voxel_count();
      storage::VoxelMapArchive::save(path, corrected);
    } else if (output_view_.enabled()) storage::VoxelMapArchive::save(path, output_view_.snapshot(canvas_));
    else storage::VoxelMapArchive::save(path, canvas_);
    write_session_report(path / "slam_session.txt", archived_voxels);
  }
  template<class Visit> void for_each_archive_point(Visit visit) const {
    for (const auto& entry : canvas_.blocks())
      for (const auto& voxel : entry.second.voxels) {
        if (voxel.samples.empty() || !output_view_.contains(canvas_, voxel.samples.back())) continue;
        if (output_view_.enabled()) visit(map_correction_.apply(voxel.samples.back()));
        else for (const auto& sample : voxel.samples) visit(map_correction_.apply(sample));
      }
  }
  void session_report(const std::filesystem::path& path) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    size_t archived_voxels = output_view_.size(canvas_);
    if (!map_correction_.empty()) {
      std::unordered_set<VoxelKey, VoxelKeyHash> keys;
      keys.reserve(archived_voxels);
      for_each_archive_point([&](const MapPoint& point) {
        const auto key = canvas_.voxel_key_for(point);
        if (!key) throw std::runtime_error("Corrected sample outside archive coordinate range");
        keys.insert(*key);
      });
      archived_voxels = keys.size();
    }
    write_session_report(path, archived_voxels);
  }
  // Caller holds state_mutex_; keep standalone and archive metadata identical.
  void write_session_report(const std::filesystem::path& path, size_t archived_voxels) const {
    NewFile metadata(path);
    std::fprintf(metadata.get(),
        "algorithm=ATLAS voxel scan-to-map prototype\n"
        "frame=local metric; initial position and yaw arbitrary\n"
        "georeferenced=false\nloop_closure=%s\n"
        "imu_mode=%s\nclock_source=%u\n"
        "canvas_voxel_size_m=%.9g\nmatching_voxel_size_m=%.9g\n"
        "input_voxel_size_m=%.9g\nscan_duration_ns=%llu\n"
        "matching_keyframe_translation_m=%.9g\nmatching_keyframe_rotation_rad=%.9g\n"
        "scans_accepted=%llu\nscans_rejected=%llu\ntracking_state=%u\nfatal_error=%u\n"
        "status=%s\n",
        stats_.live_loop_closures ? "true" : "false",
        config_.use_imu ? "gyro prediction and rotational deskew; stationary gravity initialization"
                        : "disabled; constant-velocity translation prediction",
        static_cast<unsigned>(clock_), config_.canvas.voxel_size_m, config_.matching_map.voxel_size_m,
        config_.input_voxel_size_m, static_cast<unsigned long long>(config_.scan_duration_ns),
        config_.matching_keyframe_translation_m, config_.matching_keyframe_rotation_rad,
        static_cast<unsigned long long>(stats_.scans_accepted),
        static_cast<unsigned long long>(stats_.scans_rejected),
        static_cast<unsigned>(stats_.state), static_cast<unsigned>(stats_.fatal_error),
        stats_.message.c_str());
    std::fprintf(metadata.get(),
        "live_loop_mode=local_structural_revisit\nlive_loop_enabled=%u\nlive_loop_closures=%llu\n"
        "live_loop_partial_closures=%llu\nlive_loop_last_reference_id=%u\nlive_loop_last_reference_rank=%u\n"
        "live_loop_last_displacement_m=%.9g\nlive_loop_last_rotation_rad=%.9g\n",
        unsigned(stats_.live_loop_enabled), static_cast<unsigned long long>(stats_.live_loop_closures),
        static_cast<unsigned long long>(stats_.live_loop_partial_closures),
        stats_.live_loop_last_reference_id, stats_.live_loop_last_reference_rank,
        stats_.live_loop_last_displacement_m, stats_.live_loop_last_rotation_rad);
    std::fprintf(metadata.get(),
        "archive_output_voxels=%zu\noutput_point_count_basis=odometry_voxel_representatives\n"
        "rgb_archive_lookup_frame=local_odometry\n", archived_voxels);
    const auto diagnostics = references_.diagnostics();
    std::fprintf(metadata.get(), "live_loop_attempts=%llu\nlive_loop_last_reason=%s\n",
        static_cast<unsigned long long>(diagnostics.attempts), diagnostics.reason.c_str());
    std::fprintf(metadata.get(), "minimum_range_m=%.9g\nmaximum_range_m=%.9g\n",
                 config_.minimum_range_m, config_.maximum_range_m);
    std::fprintf(metadata.get(), "view_mask_enabled=%u\nview_mask_forward_yaw_degrees=%.9g\nview_mask_horizontal_fov_degrees=%.9g\nstructural_references_enabled=%u\nstructural_reference_count=%zu\n",
      unsigned(config_.view_mask.enabled),config_.view_mask.forward_yaw_degrees,config_.view_mask.horizontal_fov_degrees,
      unsigned(config_.structural_references_enabled),references_.records().size());
    std::fprintf(metadata.get(),
        "output_view_mask_enabled=%u\noutput_view_mask_forward_yaw_degrees=%.9g\n"
        "output_view_mask_horizontal_fov_degrees=%.9g\ninternal_map_voxels=%zu\noutput_map_voxels=%zu\n"
        "output_view_semantics=stable_cells_observed_in_native_view; current_representative_may_use_any_view\n"
        "map_voxels_stats=internal_tracking_canvas\n",
        unsigned(config_.output_view_mask.enabled), config_.output_view_mask.forward_yaw_degrees,
        config_.output_view_mask.horizontal_fov_degrees, canvas_.voxel_count(), output_view_.size(canvas_));
    std::fprintf(metadata.get(), "max_canvas_blocks=%zu\nmax_matching_blocks=%zu\nmax_trajectory_poses=%zu\n",
        config_.max_canvas_blocks, config_.max_matching_blocks, config_.max_trajectory_poses);
    std::fprintf(metadata.get(), "canvas_blocks=%zu\ncanvas_block_storage_bytes=%zu\nmax_canvas_block_storage_bytes=%zu\n"
        "matching_blocks=%zu\nmatching_block_storage_bytes=%zu\nmax_matching_block_storage_bytes=%zu\n",
        canvas_.block_count(), canvas_.block_storage_bytes(), config_.max_canvas_block_storage_bytes,
        matching_.block_count(), matching_.block_storage_bytes(), config_.max_matching_block_storage_bytes);
    const auto& motion_stats = motion_.stats();
    const auto& mc = config_.motion_compensation;
    const auto& bias = imu_.gyro_bias_rad_s();
    std::fprintf(metadata.get(),
        "translation_deskew=bounded_accepted_pose_quadratic_with_constant_velocity_fallback\n"
        "motion_compensation_enabled=%u\nmotion_history_poses=%zu\nmotion_minimum_poses=%zu\n"
        "motion_maximum_acceleration_m_s2=%.9g\nmotion_maximum_correction_m=%.9g\n"
        "motion_maximum_fit_residual_m=%.9g\nmotion_maximum_prediction_s=%.9g\n"
        "motion_curved_accepted_scans=%llu\nmotion_history_resets=%llu\n"
        "motion_observed_max_acceleration_m_s2=%.9g\nmotion_observed_max_correction_bound_m=%.9g\n"
        "motion_selected_max_fit_residual_m=%.9g\n"
        "motion_accelerometer_position_integration=false\nmotion_full_lio=false\n"
        "motion_timestamps=sensor_packet_timestamp_plus_per_point_offset_ns; same_sensor_clock_required\n"
        "imu_to_lidar_rotation_xyzw=%.12g,%.12g,%.12g,%.12g\n"
        "imu_extrinsics=configuration_only; not_estimated_or_verified_by_motion_compensation\n"
        "imu_gyro_bias_ready=%u\nimu_gyro_bias_rad_s=%.12g,%.12g,%.12g\n",
        static_cast<unsigned>(mc.enabled), mc.history_poses, mc.minimum_poses,
        mc.maximum_acceleration_m_s2, mc.maximum_correction_m,
        mc.maximum_fit_residual_m, mc.maximum_prediction_s,
        static_cast<unsigned long long>(motion_stats.accepted_curved_scans),
        static_cast<unsigned long long>(motion_stats.history_resets),
        motion_stats.maximum_acceleration_m_s2, motion_stats.maximum_correction_bound_m,
        motion_stats.maximum_selected_fit_residual_m,
        config_.imu_to_lidar_rotation_xyzw[0], config_.imu_to_lidar_rotation_xyzw[1],
        config_.imu_to_lidar_rotation_xyzw[2], config_.imu_to_lidar_rotation_xyzw[3],
        static_cast<unsigned>(imu_.ready()), bias.x(), bias.y(), bias.z());
    for (size_t i = 0; i < motion_stats.decisions.size(); ++i)
      std::fprintf(metadata.get(), "motion_decision_%s=%llu\n", MotionTrajectory::names[i],
          static_cast<unsigned long long>(motion_stats.decisions[i]));
    std::fprintf(metadata.get(), "registration_search_backend=%s\n",
        config_.registration.search_backend == RegistrationSearchBackend::IncrementalKdTree ? "ikd" : "voxel");
    std::fprintf(metadata.get(), "matching_kd_index_bytes=%zu\n",
        config_.registration.search_backend == RegistrationSearchBackend::IncrementalKdTree
            ? matching_.memory_stats().kd_index_bytes : size_t{0});
    std::fprintf(metadata.get(),
        "registration_neighborhoods=adaptive_retry_on_insufficient_support\n"
        "registration_nearest_neighbors=%zu\nregistration_adaptive_minimum_neighbors=%zu\n",
        config_.registration.nearest_neighbors,
        std::max<size_t>(6, config_.registration.minimum_plane_neighbors));
    std::fprintf(metadata.get(),
        "registration_balance_mode=retry_and_recovery\nregistration_balanced_regions=%u\nregistration_region_size_m=%.9g\n"
        "registration_maximum_region_correspondences=%zu\n"
        "geometric_change_filter_enabled=%u\nchange_candidate_points=%llu\n"
        "change_evidence_cells=%zu\nchange_evidence_reliable_scans=%llu\n"
        "change_filter=recent_confirmed_free_ray_segments; no_neural_network\n",
        static_cast<unsigned>(config_.registration.balance_reference_regions),
        config_.registration.reference_region_size_m,
        config_.registration.maximum_region_correspondences,
        static_cast<unsigned>(config_.geometric_change_filter_enabled),
        static_cast<unsigned long long>(stats_.change_candidate_points),
        change_filter_.stats().evidence_cells,
        static_cast<unsigned long long>(change_filter_.stats().reliable_scans));
    std::fprintf(metadata.get(),
        "recovery_local_history_snapshots=%zu\nrecovery_history_attempts=%llu\nrecovery_history_successes=%llu\n",
        recovery_history_.size(),
        static_cast<unsigned long long>(stats_.recovery_history_attempts),
        static_cast<unsigned long long>(stats_.recovery_history_successes));
    std::fprintf(metadata.get(),
        "registration_balanced_retry_accepts=%llu\nregistration_fixed_plane_retry_accepts=%llu\n",
        static_cast<unsigned long long>(balanced_registration_accepts_),
        static_cast<unsigned long long>(stable_registration_accepts_));
    std::fprintf(metadata.get(), "registration_recent_scan_checks=%llu\nregistration_recent_scan_agreements=%llu\n",
                 static_cast<unsigned long long>(stats_.recent_scan_checks),
                 static_cast<unsigned long long>(stats_.recent_scan_agreements));
    std::fprintf(metadata.get(),
        "temporal_canvas_enabled=%u\nconfirmation_scans=%u\nclearing_scans=%u\n"
        "temporal_evidence_window_ns=%llu\ncandidate_lifetime_ns=%llu\n"
        "ray_tolerance_m=%.9g\nsurface_margin_m=%.9g\nmaximum_rays_per_scan=%zu\n"
        "candidate_voxels=%llu\ncleared_voxels=%llu\nexpired_candidate_voxels=%llu\n"
        "temporal_skipped_scans=%llu\nprovisional_matching_voxels=%llu\ncontradicted_candidate_voxels=%llu\n",
        static_cast<unsigned>(config_.temporal_canvas.enabled), config_.temporal_canvas.confirmation_scans,
        config_.temporal_canvas.clearing_scans,
        static_cast<unsigned long long>(config_.temporal_canvas.evidence_window_ns),
        static_cast<unsigned long long>(config_.temporal_canvas.candidate_lifetime_ns),
        config_.temporal_canvas.ray_tolerance_m, config_.temporal_canvas.surface_margin_m,
        config_.temporal_canvas.maximum_rays_per_scan,
        static_cast<unsigned long long>(stats_.candidate_voxels),
        static_cast<unsigned long long>(stats_.cleared_voxels),
        static_cast<unsigned long long>(stats_.expired_candidate_voxels),
        static_cast<unsigned long long>(stats_.temporal_skipped_scans),
        static_cast<unsigned long long>(stats_.provisional_matching_voxels),
        static_cast<unsigned long long>(stats_.contradicted_candidate_voxels));
    std::fprintf(metadata.get(),
        "temporal_unconfirmed_cell_limit=%zu\n"
        "temporal_capacity_deferred_candidates=%llu\n"
        "temporal_capacity_limited_scans=%llu\n"
        "temporal_capacity_deferred_last_scan=%zu\n",
        config_.temporal_canvas.maximum_cells,
        static_cast<unsigned long long>(stats_.temporal_capacity_deferred_candidates),
        static_cast<unsigned long long>(stats_.temporal_capacity_limited_scans),
        stats_.temporal_capacity_deferred_last_scan);
    std::fprintf(metadata.get(),
        "camera_clock_alignment_verified=%u\nphone_to_lidar_offset_ns=%lld\n"
        "camera_clock_uncertainty_ns=%llu\ncamera_lidar_clock=%u\n"
        "colored_points=%llu\ncolor_conflicts=%llu\n",
        static_cast<unsigned>(config_.camera_fusion.clock_alignment_verified),
        static_cast<long long>(config_.camera_fusion.phone_to_lidar_offset_ns),
        static_cast<unsigned long long>(config_.camera_fusion.clock_uncertainty_ns),
        static_cast<unsigned>(config_.camera_fusion.lidar_clock),
        static_cast<unsigned long long>(stats_.colored_points),
        static_cast<unsigned long long>(stats_.color_conflicts));
    std::fprintf(metadata.get(),
        "automatic_recovery_enabled=%u\nrecovery_active=%u\n"
        "recovery_attempts=%llu\nrecovery_successes=%llu\nrecovery_confirmation_scans=%u\n"
        "recovery_last_reason=%s\ntracking_gap_count=%zu\ntrajectory_segments=%llu\n"
        "tracking_gap_interpolation=false\n",
        static_cast<unsigned>(config_.automatic_recovery_enabled),
        static_cast<unsigned>(stats_.recovery_active),
        static_cast<unsigned long long>(stats_.recovery_attempts),
        static_cast<unsigned long long>(stats_.recovery_successes),
        stats_.recovery_confirmation_scans, stats_.recovery_last_reason.c_str(), tracking_gaps_.size(),
        static_cast<unsigned long long>(trajectory_.empty() ? 0 : trajectory_.back().segment_id + 1));
    for (size_t i = 0; i < tracking_gaps_.size(); ++i) {
      const auto& gap = tracking_gaps_[i];
      std::fprintf(metadata.get(),
          "tracking_gap_%zu_last_accepted_ns=%llu\ntracking_gap_%zu_resumed_ns=%llu\n"
          "tracking_gap_%zu_discarded_events=%llu\ntracking_gap_%zu_reason=%s\n",
          i, static_cast<unsigned long long>(gap.last_accepted_timestamp_ns),
          i, static_cast<unsigned long long>(gap.resumed_timestamp_ns),
          i, static_cast<unsigned long long>(gap.discarded_events), i, gap.reason.c_str());
    }
    metadata.close();
  }
  void ply(const std::filesystem::path& path) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    if (!output_view_.size(canvas_)) throw std::runtime_error("Cannot export an empty output SLAM map");
    size_t count = output_view_.size(canvas_);
    if (semantic_) output_view_.for_each(canvas_, [&](const MapPoint& p){
      if (semantic_->excluded(p)) --count;
    });
    NewFile file(path);
    std::fprintf(file.get(), "ply\nformat ascii 1.0\ncomment ATLAS local SLAM; one measured point per output odometry voxel\n"
                 "comment yolo_person_points_excluded=%zu\n"
                 "element vertex %zu\nproperty double x\nproperty double y\nproperty double z\n"
                 "property uchar reflectivity\nproperty uchar red\nproperty uchar green\n"
                 "property uchar blue\nproperty uchar has_color\nend_header\n", output_view_.size(canvas_) - count, count);
    for (const auto& [key, block] : canvas_.blocks()) {
      (void)key;
      for (const auto& voxel : block.voxels) {
        if (voxel.samples.empty() || !output_view_.contains(canvas_, voxel.samples.back())) continue;
        if (semantic_ && semantic_->excluded(voxel.samples.back())) continue;
        const auto p = map_correction_.apply(voxel.samples.back());
        std::fprintf(file.get(), "%.9f %.9f %.9f %u %u %u %u %u\n", p.x_m, p.y_m, p.z_m,
                     static_cast<unsigned>(p.reflectivity),
                     static_cast<unsigned>(p.has_color ? p.rgb[0] : p.reflectivity),
                     static_cast<unsigned>(p.has_color ? p.rgb[1] : p.reflectivity),
                     static_cast<unsigned>(p.has_color ? p.rgb[2] : p.reflectivity),
                     static_cast<unsigned>(p.has_color));
      }
    }
    file.close();
  }
  void csv(const std::filesystem::path& path) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    NewFile file(path);
    std::fprintf(file.get(), "timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id\n");
    for (const auto& original : trajectory_) {
      const auto p = map_correction_.apply(original);
      std::fprintf(file.get(), "%llu,%.9f,%.9f,%.9f,%.12f,%.12f,%.12f,%.12f,%llu\n",
                   static_cast<unsigned long long>(p.timestamp.nanoseconds), p.x_m, p.y_m, p.z_m,
                   p.qx, p.qy, p.qz, p.qw, static_cast<unsigned long long>(p.segment_id));
    }
    file.close();
  }
  void preview_ply(const std::filesystem::path& path, bool full = false) const {
    require_finished();
    std::lock_guard lock(state_mutex_);
    if (!preview_archive_)
      throw std::logic_error("Provisional RGB persistence was not enabled for this session");
    // Prune against the complete internal canvas only. Pruning a filtered
    // snapshot would delete valid historical colors outside output coverage.
    preview_archive_->prune(canvas_);
    const auto* coverage = output_view_.enabled() ? &output_view_ : nullptr;
    size_t count = full ? output_view_.size(canvas_) : preview_archive_->size();
    if (semantic_ || (!full && coverage)) {
      count = 0;
      preview_archive_->for_each(canvas_, full, [&](const MapPoint& p) {
        if (!semantic_ || !semantic_->excluded(p)) ++count;
      }, coverage);
    }
    preview_archive_->checkpoint();
    NewFile file(path);
    std::fprintf(file.get(),
        "ply\nformat ascii 1.0\n"
        "comment ATLAS provisional RGB; experimental camera colors, not verified\n"
        "comment coordinate_frame=slam_local_m\ncomment georeferenced=false\n"
        "comment spatial_calibration_verified=false\ncomment clock_alignment_verified=false\n"
        "comment geometry_subset=%s\n"
        "comment historical colors may outlive preview permission; no intensity fallback\n"
        "comment color_evidence_for_mapping=false\n"
        "element vertex %zu\nproperty double x\nproperty double y\nproperty double z\n"
        "property uchar reflectivity\nproperty uchar red\nproperty uchar green\n"
        "property uchar blue\nproperty uchar has_color\nend_header\n",
        full ? "all stable vertices; has_color=0 means no accepted camera RGB"
             : "only stable vertices with accepted provisional RGB", count);
    preview_archive_->for_each(canvas_, full, [&](const MapPoint& original) {
      if (semantic_ && semantic_->excluded(original)) return;
      const auto point = map_correction_.apply(original);
      std::fprintf(file.get(), "%.9f %.9f %.9f %u %u %u %u %u\n",
          point.x_m, point.y_m, point.z_m, static_cast<unsigned>(point.reflectivity),
          static_cast<unsigned>(point.rgb[0]), static_cast<unsigned>(point.rgb[1]),
          static_cast<unsigned>(point.rgb[2]),static_cast<unsigned>(point.has_color));
    }, coverage);
    file.close();
  }
  VoxelSlamConfig config() const { return config_; }
  bool camera(sensors::CameraRgbFrame frame) {
    {
      std::lock_guard lock(queue_mutex_);
      if (stopping_ || finished_) return false;
    }
    if (continuous_sync_) continuous_sync_->camera(frame.timestamp_ns,frame.motion_samples);
    const bool strict_accepted = colorizer_.submit(frame);
    const bool preview_accepted = preview_colorizer_.submit(std::move(frame));
    return strict_accepted || preview_accepted;
  }

 private:
  void accept_structural_revisit(const PoseEstimate& latest) {
    if (!stats_.live_loop_enabled) return;
    auto event = references_.take_revisit();
    if (!event) return;
    const auto& observed = event->observed_pose;
    const auto& match = event->match;
    const auto report = [&](const std::string& message) {
      references_.report_revisit(observed.timestamp.nanoseconds, message);
    };
    if (observed.segment_id != latest.segment_id || observed.timestamp.source != latest.timestamp.source ||
        observed.timestamp.nanoseconds > latest.timestamp.nanoseconds) {
      report("Revisita descartada: cambió el segmento o el reloj de seguimiento");
      return;
    }
    const auto target = map_correction_.revisit_target(match, observed);
    const auto current = map_correction_.at(observed.timestamp.nanoseconds);
    const double displacement = (target * position(observed) - current * position(observed)).norm();
    const double angle = Rotation(target.linear()).angularDistance(Rotation(current.linear()));
    // An already aligned reference supplies evidence without a map revision.
    if (displacement < .01 && angle < .005) {
      report("Referencia alineada dentro de la tolerancia; no requiere corrección");
      return;
    }
    if (displacement > .5 || angle > .15) {
      report("Corrección rechazada: excede 0,5 m o 0,15 rad respecto al mapa actual");
      return;
    }
    if (!map_correction_.add(match.anchor_timestamp_ns, observed.timestamp.nanoseconds,
                             map_correction_.at(match.anchor_timestamp_ns).inverse() * target,
                             position(observed), trajectory_)) {
      report("Corrección rechazada: intervalo o transformación incompatibles con el mapa");
      return;
    }
    ++stats_.live_loop_closures;
    if (match.observability_rank < 3) ++stats_.live_loop_partial_closures;
    stats_.live_loop_last_reference_id = match.reference_id;
    stats_.live_loop_last_reference_rank = match.observability_rank;
    stats_.live_loop_last_displacement_m = displacement;
    stats_.live_loop_last_rotation_rad = angle;
    report("Deriva corregida con la referencia " + std::to_string(match.reference_id) +
           " (" + std::to_string(match.observability_rank) + "/3)");
  }
  bool can_enqueue(size_t bytes) {
    if (stopping_) { rejected_input_.fetch_add(1); return false; }
    if (overflow_.load()) {++overflow_rejected_;rejected_input_.fetch_add(1);return false;}
    if (bytes > config_.max_queue_bytes || queued_bytes_ > config_.max_queue_bytes - bytes) {
      overflow_.store(true);++overflow_rejected_; rejected_input_.fetch_add(1); wake_.notify_one(); return false;
    }
    return true;
  }
  void require_finished() const {
    std::lock_guard lock(queue_mutex_);
    if (!finished_) throw std::logic_error("Stop producers and finish SLAM before exporting");
  }
  void run() noexcept {
    for (;;) {
      std::optional<QueuedEvent> event;
      {
        std::unique_lock lock(queue_mutex_);
        wake_.wait(lock, [this] { return stopping_ || !queue_.empty() || overflow_.load(); });
        if(overflow_.load() && config_.automatic_recovery_enabled) {
          const auto discarded=queue_.size()+overflow_rejected_;
          rejected_input_.fetch_add(queue_.size());
          queue_.clear();queued_bytes_=0;in_flight_bytes_=0;overflow_rejected_=0;overflow_.store(false);
          busy_=true;
          lock.unlock();
          try {
            std::lock_guard state(state_mutex_);
            if(!begin_recovery("Input queue overflow; interrupted SLAM events discarded",discarded,true))
              fail("Input queue overflow before a stable map was available");
          } catch(const std::exception& error) {
            std::lock_guard state(state_mutex_);fail(std::string("Recovery initialization failed: ")+error.what());
          } catch(...) {
            std::lock_guard state(state_mutex_);fail("Recovery initialization failed");
          }
          lock.lock();busy_=false;if(queue_.empty())idle_.notify_all();
          if(stopping_ && queue_.empty())break;
          continue;
        }
        if (queue_.empty() && stopping_) break;
        if (queue_.empty() && overflow_.load()) {
          lock.unlock();
          { std::lock_guard state(state_mutex_); fail("Input queue overflow; restart with a slower stream/replay"); }
          lock.lock();
          wake_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
          if (queue_.empty() && stopping_) break;
        }
        if (queue_.empty()) continue;
        event = std::move(queue_.front()); queue_.pop_front(); busy_ = true;
        in_flight_bytes_ = event->bytes;
      }
      try {
        std::lock_guard lock(state_mutex_);
        if (overflow_.load() && !config_.automatic_recovery_enabled) fail("Input queue overflow; incomplete sensor stream");
        if (!stats_.fatal_error) {
          if(overflow_.load() && config_.automatic_recovery_enabled) {
            std::lock_guard queue_lock(queue_mutex_);++overflow_rejected_;rejected_input_.fetch_add(1);
          } else {
            std::visit([this](const auto& value) { consume(value); }, event->value);
            drain(false);
          }
        }
      } catch (const std::exception& error) {
        std::lock_guard lock(state_mutex_); fail(error.what());
      } catch (...) {
        std::lock_guard lock(state_mutex_); fail("Unknown SLAM worker failure");
      }
      {
        std::lock_guard lock(queue_mutex_);
        queued_bytes_ -= event->bytes; in_flight_bytes_ = 0; busy_ = false;
        if (queue_.empty()) idle_.notify_all();
      }
    }
    try {
      std::lock_guard lock(state_mutex_);
      if (overflow_.load()) fail("Input queue overflow; incomplete sensor stream");
      if (!stats_.fatal_error) {
        seal(true);
        drain(true);
      }
    } catch (const std::exception& error) {
      std::lock_guard lock(state_mutex_); fail(error.what());
    } catch (...) {
      std::lock_guard lock(state_mutex_); fail("SLAM finalization failed");
    }
    {
      std::lock_guard lock(queue_mutex_);
      finished_ = true; busy_ = false; idle_.notify_all();
    }
  }
  void fail(std::string message) {
    references_.invalidate();
    motion_.reset();
    preview_colorizer_.invalidate(); preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0;
    pending_registration_retry_=false;
    stats_.recovery_last_reason=message;
    stats_.fatal_error = true;stats_.recovery_active=false; stats_.state = TrackingState::Lost; stats_.message = std::move(message);
  }
  bool begin_recovery(const std::string& reason,uint64_t discarded=0,bool interrupted=false) {
    if(!config_.automatic_recovery_enabled || !pose_ || !canvas_.voxel_count() || stats_.fatal_error)return false;
    references_.pause(latest_measurement_ns_);
    if(!stats_.recovery_active) {
      motion_.reset();
      change_filter_.reset();
      // Tracking may keep accepting marginal poses while temporal mapping is
      // frozen. Search around the last pose supported by mapping-quality
      // geometry, rather than following those weak poses away from the map.
      // Only the search origin changes: the gap and continuous IMU orientation
      // still start at the most recent accepted measurement.
      recovery_origin_=pose_;
      if(last_reliable_pose_ && last_reliable_pose_->timestamp.source==pose_->timestamp.source &&
          last_reliable_pose_->timestamp.nanoseconds<=pose_->timestamp.nanoseconds &&
          last_reliable_pose_->segment_id==pose_->segment_id) {
        const Vector separation=position(*last_reliable_pose_)-position(*pose_);
        // An old reliable pose may belong to another floor or a distant part
        // of the walk. Its quality does not make it a current local origin.
        if(separation.allFinite() && separation.head<2>().norm()<=3.0 && std::abs(separation.z())<=1.0)
          recovery_origin_=last_reliable_pose_;
      }
      recovery_origin_->timestamp=pose_->timestamp;
      recovery_origin_->segment_id=pose_->segment_id;
      recovery_matcher_=std::make_unique<RecoveryMatcher>(canvas_,*recovery_origin_,config_);
      historical_recovery_matchers_.clear();active_recovery_history_.reset();
      last_history_attempt_ns_=0;history_matchers_prepared_=false;history_bank_budget_exceeded_=false;
      stats_.recovery_active=true;stats_.recovery_confirmation_scans=0;
      recovery_candidate_.reset();last_recovery_attempt_ns_=0;
      recovery_imu_pose_=config_.use_imu?pose_:std::nullopt;
      recovery_started_ns_=latest_measurement_ns_;
      // A short registration retry already opened this gap. Escalate it to
      // stable-map recovery without creating a second overlapping interval.
      if (!pending_registration_retry_)
        tracking_gaps_.push_back({pose_->timestamp.nanoseconds,0,0,reason});
      pending_registration_retry_=false;
    }
    if(!tracking_gaps_.empty())tracking_gaps_.back().discarded_events+=discarded;
    if(interrupted) {
      assembling_={};pending_.clear();imu_.discard_history_preserving_calibration();
      recovery_imu_pose_.reset();
      recovery_started_ns_=latest_measurement_ns_;
      recovery_candidate_.reset();stats_.recovery_confirmation_scans=0;
      active_recovery_history_.reset();
    }
    velocity_=Vector::Zero();
    preview_scans_.clear();preview_backlog_points_=0;
    stats_.state=TrackingState::Lost;stats_.recovery_last_reason=reason;
    stats_.message="RECOVERING: "+reason+"; return near the last mapped area and hold still";
    return true;
  }
  void reject_scan(std::string message) {
    references_.pause(latest_measurement_ns_);
    motion_.reset();
    ++stats_.scans_rejected;
    if(stats_.recovery_active){stats_.recovery_confirmation_scans=0;recovery_candidate_.reset();}
    if (pose_ && tracking_failure_cause_.empty()) tracking_failure_cause_ = message;
    if(begin_recovery(message))return;
    stats_.state = pose_ ? TrackingState::Lost : TrackingState::Initializing;
    stats_.message = std::move(message);
  }
  bool identity(uint32_t id, timesync::ClockSource clock) {
    if (clock == timesync::ClockSource::Unknown) {
      ++stats_.rejected_events; stats_.message = "Unknown sensor clock rejected"; return false;
    }
    if (!sensor_id_) { sensor_id_ = id; clock_ = clock;sync_sensor_identity_.store(id); }
    if (*sensor_id_ != id) {
      ++stats_.rejected_events; stats_.message = "Different sensor_id rejected"; return false;
    }
    if (clock_ != clock) {
      ++stats_.rejected_events; fail("Sensor clock changed; reset SLAM before continuing"); return false;
    }
    return true;
  }
  void consume(const imu::ImuSample& sample) {
    if (!config_.use_imu) return;
    if (!identity(sample.sensor_id, sample.timestamp.source)) return;
    if (!imu_.add(sample)) { ++stats_.rejected_events; return; }
    latest_measurement_ns_ = std::max(latest_measurement_ns_, sample.timestamp.nanoseconds);
    ++stats_.imu_samples;
    if (!pose_) {
      stats_.state = TrackingState::Initializing;
      stats_.message = imu_.ready() ? "IMU initialized; waiting for a usable scan"
                                   : "Keep sensor still for gyro bias and gravity initialization";
    }
  }
  void consume(const sensors::LidarFrame& frame) {
    if (!identity(frame.sensor_id, frame.timestamp.source)) return;
    const uint64_t begin = frame.timestamp.nanoseconds;
    if (last_lidar_time_ && begin < *last_lidar_time_ &&
        *last_lidar_time_ - begin > config_.max_scan_duration_ns) {
      ++stats_.rejected_events;
      fail("Sensor timestamp moved backwards; reset SLAM after a device restart");
      return;
    }
    if ((last_lidar_time_ && begin <= *last_lidar_time_) ||
        frame.duration_ns > config_.max_scan_duration_ns ||
        begin > UINT64_MAX - frame.duration_ns) { ++stats_.rejected_events; return; }
    for (const auto& p : frame.points)
      if (p.offset_ns > frame.duration_ns) { ++stats_.rejected_events; return; }
    last_lidar_time_ = begin;
    const uint64_t end = begin + frame.duration_ns;
    latest_measurement_ns_ = std::max(latest_measurement_ns_, end);
    if (!assembling_.points.empty() && end - assembling_.begin > config_.max_scan_duration_ns) seal();
    if (assembling_.points.empty()) assembling_.begin = begin;
    assembling_.end = std::max(assembling_.end, end);
    const double min2 = config_.minimum_range_m * config_.minimum_range_m;
    const double max2 = config_.maximum_range_m * config_.maximum_range_m;
    const size_t previous_size = assembling_.points.size();
    for (const auto& p : frame.points) {
      const double d2 = static_cast<double>(p.x_m) * p.x_m + static_cast<double>(p.y_m) * p.y_m +
                        static_cast<double>(p.z_m) * p.z_m;
      if (!std::isfinite(d2) || d2 < min2 || d2 > max2) continue;
      if (assembling_.points.size() == config_.maximum_scan_points) {
        fail("Scan point budget exceeded; reduce scan duration or increase maximum_scan_points");
        assembling_ = {}; return;
      }
      assembling_.points.push_back({p, begin + p.offset_ns});
    }
    if (!frame.points.empty() && assembling_.points.size() == previous_size) {
      ++stats_.rejected_events;
      stats_.message = "LiDAR packet contains no valid points within configured range";
    }
    if (end - assembling_.begin >= config_.scan_duration_ns) seal();
  }
  void seal(bool final = false) {
    if (assembling_.points.empty()) { assembling_ = {}; return; }
    if (pending_.size() == config_.max_pending_scans) {
      ++stats_.scans_processed;
      reject_scan("Scan queue full while waiting for IMU coverage");
      pending_.pop_front();
    }
    assembling_.incomplete_at_eof = final && assembling_.end >= assembling_.begin &&
        assembling_.end - assembling_.begin < config_.scan_duration_ns;
    pending_.push_back(std::move(assembling_)); assembling_ = {};
  }
  bool discardable_final_fragment(const Scan& scan) const {
    if (!scan.incomplete_at_eof || !pose_) return false;
    if (stats_.state == TrackingState::Lost) return true;
    const uint64_t last_pose = pose_->timestamp.nanoseconds;
    if (stats_.state != TrackingState::Tracking || scan.end <= last_pose ||
        static_cast<double>(scan.end - last_pose) * 1e-9 > config_.maximum_prediction_interval_s)
      return false;
    // Do not call a fragment benign if a real IMU/history gap preceded it.
    // Short missing end coverage is handled separately below.
    return !config_.use_imu || imu_.path(std::min(scan.begin, last_pose), scan.end).has_value();
  }
  bool short_final_imu_tail(const Scan& scan) const {
    if (!config_.use_imu || !imu_.ready() || !pose_) return false;
    const uint64_t last_imu = imu_.latest_time();
    const uint64_t last_pose = pose_->timestamp.nanoseconds;
    if (last_imu >= scan.end || scan.end - last_imu > config_.maximum_imu_gap_ns ||
        scan.end <= last_pose ||
        static_cast<double>(scan.end - last_pose) * 1e-9 > config_.maximum_prediction_interval_s)
      return false;
    // EOF may fall just before a scan boundary, leaving both that scan and a
    // short successor pending. Only missing end coverage is benign: verify the
    // available prefix, including the interval since the last accepted pose,
    // so an internal gap or missing history cannot be hidden by finalization.
    return imu_.path(std::min(scan.begin, last_pose), last_imu).has_value();
  }
  void drain(bool final) {
    while (!pending_.empty()) {
      const auto& scan = pending_.front();
      if (!final && config_.camera_fusion.clock_alignment_verified &&
          (latest_measurement_ns_ < scan.end ||
           latest_measurement_ns_ - scan.end < config_.camera_fusion.maximum_wait_ns)) return;
      if (config_.use_imu && imu_.ready() && imu_.latest_time() < scan.end && !final) return;
      if (final && discardable_final_fragment(scan)) {
        // EOF can contain enough raw points but too few distinct voxels for
        // registration. It never became a complete scan: discard it without
        // changing the last complete pose or erasing an earlier tracking loss.
        ++stats_.scans_processed; ++stats_.scans_rejected;
        if (stats_.state != TrackingState::Lost)
          stats_.message = "Final scan discarded: incomplete scan; last complete pose retained";
        pending_.pop_front();
        continue;
      }
      if (final && short_final_imu_tail(scan)) {
        ++stats_.scans_processed; ++stats_.scans_rejected;
        if (stats_.state != TrackingState::Lost)
          stats_.message = "Final scan discarded: IMU ends before scan; last complete pose retained";
        pending_.pop_front();
        continue;
      }
      process(scan); pending_.pop_front();
      if (stats_.fatal_error) { pending_.clear(); return; }
    }
  }
  std::vector<sensors::LidarPoint> deskew(const Scan& scan, const PoseEstimate& prediction,
                                       const std::vector<ImuTracker::Knot>& path,
                                       const MotionTrajectory::Model& motion,
                                       std::vector<uint8_t>& output_visible) const {
    std::vector<sensors::LidarPoint> result;
    result.reserve(scan.points.size());
    if (output_view_.enabled()) output_visible.reserve(scan.points.size());
    std::unordered_set<VoxelKey, VoxelKeyHash> cells;
    cells.reserve(scan.points.size());
    const Rotation end_inverse = path.empty() ? Rotation::Identity() : path.back().rotation.conjugate();
    const auto local_motion = motion.in_frame(rotation(prediction).conjugate());
    for (const auto& timed : scan.points) {
      if (!config_.view_mask.keeps(timed.point.x_m, timed.point.y_m, timed.point.z_m)) continue;
      Vector point(timed.point.x_m, timed.point.y_m, timed.point.z_m);
      if (!path.empty()) point = end_inverse * ImuTracker::at(path, timed.time) * point;
      point += local_motion.translation_offset(timed.time);
      const Vector index = (point / config_.input_voxel_size_m).array().floor().matrix();
      if ((index.array() < INT32_MIN).any() || (index.array() > INT32_MAX).any()) continue;
      const VoxelKey key{static_cast<int32_t>(index.x()), static_cast<int32_t>(index.y()),
                         static_cast<int32_t>(index.z())};
      if (!cells.insert(key).second) continue;
      auto p = timed.point;
      p.x_m = static_cast<float>(point.x()); p.y_m = static_cast<float>(point.y());
      p.z_m = static_cast<float>(point.z());
      // Preserve acquisition time relative to the assembled scan for free-space rays.
      p.offset_ns = static_cast<uint32_t>(timed.time - scan.begin);
      result.push_back(p);
      if (output_view_.enabled()) output_visible.push_back(config_.output_view_mask.keeps(
          timed.point.x_m, timed.point.y_m, timed.point.z_m));
    }
    return result;
  }
  std::vector<MapPoint> world_points(const std::vector<sensors::LidarPoint>& points,
                                    const PoseEstimate& pose) const {
    std::vector<MapPoint> result; result.reserve(points.size());
    const auto r = rotation(pose); const auto t = position(pose);
    for (const auto& p : points) {
      const Vector w = r * Vector(p.x_m, p.y_m, p.z_m) + t;
      result.push_back({.x_m = w.x(), .y_m = w.y(), .z_m = w.z(), .reflectivity = p.reflectivity,
                        .rgb = p.rgb, .has_color = p.has_color, .color_timestamp_ns = p.color_timestamp_ns,
                        .observation_timestamp_ns = pose.timestamp.nanoseconds});
    }
    return result;
  }
  bool fits(const SparseVoxelMap& map, const std::vector<MapPoint>& points, size_t limit,
            size_t bytes = SIZE_MAX) const {
    MapGrowthBudget budget(map, limit, bytes);
    const bool check_growth = !budget.fits_worst_case(points.size());
    for (const auto& p : points) {
      if (map.config().bounds && !map.config().bounds->contains(p)) continue;
      const auto key = map.voxel_key_for(p);
      if (!key) return false;
      if (check_growth) budget.include(*key);
    }
    return budget.fits();
  }
  void insert(SparseVoxelMap& map, const std::vector<MapPoint>& points) {
    for (const auto& p : points) (void)map.insert(p);
    (void)map.take_changes();
  }
  std::optional<RegistrationResult> corroborate_weak_map_fit(const RegistrationResult& map_fit,
      const PoseEstimate& predicted, std::span<const sensors::LidarPoint> points,
      std::span<const uint8_t> eligible) {
    const auto& limits = config_.temporal_canvas;
    if (!config_.automatic_recovery_enabled || !limits.enabled || !map_fit.accepted ||
        map_fit.rmse_m <= limits.maximum_pose_rmse_m || map_fit.rmse_m > 1.5 * limits.maximum_pose_rmse_m ||
        map_fit.condition_number > limits.maximum_pose_condition_number || recent_scans_.empty())
      return std::nullopt;
    {
      std::lock_guard lock(queue_mutex_);
      if (queued_bytes_ - in_flight_bytes_ > config_.max_queue_bytes / 4) return std::nullopt;
    }
    // Independently register against recent measured returns at trusted poses.
    // After a gap the frozen-map recovery matcher must restore the segment first.
    SparseVoxelMap local(config_.matching_map);
    for (const auto& scan : recent_scans_) {
      if (scan.pose.timestamp.source != predicted.timestamp.source || scan.pose.segment_id != predicted.segment_id ||
          scan.pose.timestamp.nanoseconds >= predicted.timestamp.nanoseconds ||
          predicted.timestamp.nanoseconds - scan.pose.timestamp.nanoseconds > 350'000'000) continue;
      if (!fits(local, scan.points, std::min<size_t>(8000, config_.max_matching_blocks))) return std::nullopt;
      insert(local, scan.points);
    }
    if (local.voxel_count() < config_.minimum_scan_points) return std::nullopt;
    ++stats_.recent_scan_checks;
    auto recent_fit = balanced_registration_.align(points, predicted, local, eligible);
    if (!recent_fit.accepted || recent_fit.rmse_m > limits.maximum_pose_rmse_m ||
        recent_fit.condition_number > limits.maximum_pose_condition_number ||
        recent_fit.correspondences < 0.5 * recent_fit.query_count ||
        (position(recent_fit.pose) - position(map_fit.pose)).norm() > .03 ||
        rotation(recent_fit.pose).angularDistance(rotation(map_fit.pose)) > .012) return std::nullopt;
    return recent_fit;
  }
  void process(const Scan& scan) {
    if (references_.failed()) { fail(references_.fatal_reason()); return; }
    ++stats_.scans_processed;
    const bool recovering=stats_.recovery_active;
    if(recovering && scan.begin<recovery_started_ns_) {
      ++stats_.scans_rejected;stats_.message="RECOVERING: discarding scan assembled before tracking loss";return;
    }
    if (scan.points.size() < config_.minimum_scan_points) { reject_scan("Insufficient scan points"); return; }
    if (config_.use_imu && !imu_.ready()) {
      reject_scan("Keep sensor still: waiting for IMU initialization"); return;
    }
    if (config_.use_imu && scan.begin < imu_.initialized_at()) {
      reject_scan("Scan precedes stationary IMU initialization"); return;
    }
    if (scan.end < scan.begin || scan.end - scan.begin > config_.max_scan_duration_ns) {
      reject_scan("Invalid scan duration"); return;
    }
    std::vector<ImuTracker::Knot> path;
    if (config_.use_imu) {
      auto covered = imu_.path(scan.begin, scan.end);
      if (!covered) { reject_scan("Missing IMU coverage or excessive IMU gap"); return; }
      path = std::move(*covered);
    }
    PoseEstimate predicted;
    predicted.timestamp = {scan.end, clock_};
    predicted.state = TrackingState::Tracking;
    predicted.segment_id=pose_?pose_->segment_id:0;
    if (pose_) {
      if (scan.end <= pose_->timestamp.nanoseconds) { reject_scan("Non-increasing scan time"); return; }
      const double dt = static_cast<double>(scan.end - pose_->timestamp.nanoseconds) * 1e-9;
      const double prediction_limit = pending_registration_retry_
          ? std::min(0.30, config_.maximum_prediction_interval_s) : config_.maximum_prediction_interval_s;
      if (!recovering && dt > prediction_limit) {
        std::string message = "Tracking gap too large; reset SLAM to start a new local map";
        if (!tracking_failure_cause_.empty()) message += "; first rejection: " + tracking_failure_cause_;
        reject_scan(std::move(message));
        // All future timestamps are even farther from the last pose. Only an
        // active recovery can accept another scan after the prediction limit.
        if (!stats_.recovery_active) fail(stats_.message);
        return;
      }
      Rotation r = rotation(*pose_);
      if (recovering && recovery_imu_pose_) {
        // Propagate only attitude, using every covered IMU interval during
        // recovery. The frozen map/position still require geometric alignment.
        // A missing interval invalidates the hint instead of inventing rotation.
        const auto between = imu_.path(recovery_imu_pose_->timestamp.nanoseconds, scan.end);
        if (between) {
          r = (rotation(*recovery_imu_pose_) * between->back().rotation).normalized();
          assign(*recovery_imu_pose_, position(*pose_), r);
          recovery_imu_pose_->timestamp = predicted.timestamp;
        } else recovery_imu_pose_.reset();
      } else if (config_.use_imu && !recovering) {
        const auto between = imu_.path(pose_->timestamp.nanoseconds, scan.end);
        if (!between) { reject_scan("Missing IMU between accepted scans"); return; }
        r = (r * between->back().rotation).normalized();
      }
      assign(predicted, position(*pose_) + (recovering?Vector::Zero().eval():Vector(velocity_*dt)), r);
    } else if (config_.use_imu) {
      Rotation r = imu_.initial_rotation();
      if (scan.end >= imu_.initialized_at()) {
        const auto between = imu_.path(imu_.initialized_at(), scan.end);
        if (!between) { reject_scan("Missing initial IMU coverage"); return; }
        r = (r * between->back().rotation).normalized();
      }
      assign(predicted, Vector::Zero(), r);
    }
    const auto scan_motion = motion_.for_scan(scan.begin, predicted.timestamp, velocity_,
        config_.use_imu && !recovering && !pending_registration_retry_ &&
        stats_.last_rmse_m <= config_.temporal_canvas.maximum_pose_rmse_m);
    std::vector<uint8_t> output_visible;
    const auto all_points = deskew(scan, predicted, path, scan_motion, output_visible);
    const bool reliable_prediction = pose_ && !recovering && !pending_registration_retry_ &&
        scan.end > pose_->timestamp.nanoseconds &&
        scan.end - pose_->timestamp.nanoseconds <= 150'000'000 &&
        stats_.last_rmse_m <= config_.temporal_canvas.maximum_pose_rmse_m;
    auto selected = change_filter_.select(all_points, predicted, reliable_prediction);
    auto points = std::move(selected.points);
    std::vector<uint8_t> eligible;
    if (selected.excluded_points) {
      eligible.resize(all_points.size(), 0);
      for (const auto index : selected.kept_indices) eligible[index] = 1;
    }
    stats_.last_change_candidate_points = selected.excluded_points;
    stats_.change_candidate_points += selected.excluded_points;
    if (points.size() < config_.minimum_scan_points) { reject_scan("Insufficient downsampled scan points"); return; }
    const bool seed = !pose_;
    bool recovered=false;
    bool corroborated_by_recent_scans = false;
    if (seed) {
      auto initial = world_points(points, predicted);
      if (!fits(matching_, initial, config_.max_matching_blocks, config_.max_matching_block_storage_bytes)) {
        fail("Initial scan exceeds matching map capacity or coordinate range"); return;
      }
      insert(matching_, initial);
    }
    RegistrationResult aligned;
    if(recovering) {
      bool pressured;
      {std::lock_guard lock(queue_mutex_);pressured=queued_bytes_-in_flight_bytes_>config_.max_queue_bytes/4;}
      // Once geometry supplies a valid hypothesis, confirm it in distinct
      // current scans without a whole second of walking between each check.
      // Unmatched searches remain rate-limited; all three strict matches and
      // the existing pose-consistency limits are still required.
      const uint64_t recovery_interval_ns = recovery_candidate_ && stats_.recovery_confirmation_scans
          ? 250'000'000ULL : 1'000'000'000ULL;
      if(pressured || (last_recovery_attempt_ns_ && scan.end-last_recovery_attempt_ns_<recovery_interval_ns)) {
        ++stats_.scans_rejected;
        stats_.message=pressured?"RECOVERING: draining sensor backlog before local search"
                                :"RECOVERING: waiting for the next independent confirmation scan";
        return;
      }
      last_recovery_attempt_ns_=scan.end;++stats_.recovery_attempts;
      const auto local_candidate=[&](RecoveryMatch& match) {
        if(!match.accepted || !recovery_origin_)return;
        const Vector delta=position(match.registration.pose)-position(*recovery_origin_);
        // Historical references are local alternatives, not a global place
        // recognizer. Repeated rooms on another floor must not authorize a
        // multi-floor jump merely because one old snapshot fits well.
        if(!delta.allFinite() || delta.head<2>().norm()>3.0 || std::abs(delta.z())>1.0 ||
            std::abs(match.registration.pose.z_m-pose_->z_m)>1.0) {
          match.accepted=false;match.reason="historical_alignment_outside_local_area";
        }
      };
      const auto recovery_pressured=[&] {
        std::lock_guard lock(queue_mutex_);
        return queued_bytes_-in_flight_bytes_>config_.max_queue_bytes/4;
      };
      RecoveryMatch candidate;
      auto* matcher = active_recovery_history_
          ? historical_recovery_matchers_[*active_recovery_history_].get() : recovery_matcher_.get();
      if(matcher && matcher->ready())
        candidate=matcher->match(points,predicted.timestamp,recovery_imu_pose_,recovery_candidate_);
      else candidate.reason=matcher?matcher->reason():"no_stable_reference";
      local_candidate(candidate);
      if(!candidate.accepted && !candidate.ambiguous &&
          scan.end >= recovery_started_ns_ && scan.end-recovery_started_ns_>=5'000'000'000ULL &&
          (!last_history_attempt_ns_ || scan.end-last_history_attempt_ns_>=5'000'000'000ULL)) {
        last_history_attempt_ns_=scan.end;
        if(!history_matchers_prepared_) {
          historical_recovery_matchers_=recovery_history_.make_matchers(*recovery_origin_,config_);
          // Independently held structural frames augment local recovery only.
          // Each still needs the same current-scan registration/ambiguity gates.
          auto structural_references=references_.records();
          std::erase_if(structural_references,[&](const auto& reference) {
            return !position(reference.capture_pose).allFinite() ||
                reference.capture_pose.timestamp.source!=pose_->timestamp.source ||
                reference.capture_pose.timestamp.nanoseconds>pose_->timestamp.nanoseconds;
          });
          std::stable_sort(structural_references.begin(),structural_references.end(),[&](const auto& a,const auto& b) {
            return (position(a.capture_pose)-position(*recovery_origin_)).squaredNorm()<
                   (position(b.capture_pose)-position(*recovery_origin_)).squaredNorm();
          });
          size_t structural_matchers=0;
          for(const auto& reference:structural_references) {
            const Vector delta=position(reference.capture_pose)-position(*recovery_origin_);
            if(reference.observability_rank<3 || reference.points.size()<config_.minimum_scan_points ||
               reference.capture_pose.timestamp.source!=pose_->timestamp.source ||
               !delta.allFinite() || delta.head<2>().norm()>4.0 || std::abs(delta.z())>2.0)continue;
            if(structural_matchers==4) {
              // An unexamined eligible reference may contain another valid
              // alignment. A bounded prefix cannot establish uniqueness.
              history_bank_budget_exceeded_=true;break;
            }
            SparseVoxelMap grid(config_.matching_map);
            if(!fits(grid,reference.points,std::min<size_t>(config_.max_matching_blocks,2048)))continue;
            insert(grid,reference.points);
            auto anchor=reference.capture_pose;
            anchor.timestamp=pose_->timestamp;
            anchor.segment_id=pose_->segment_id;
            auto matcher=std::make_unique<RecoveryMatcher>(grid,anchor,config_);
            if(matcher->ready()) {
              historical_recovery_matchers_.push_back(std::move(matcher));++structural_matchers;
            }
          }
          history_matchers_prepared_=true;
        }
        std::optional<RecoveryMatch> historical;
        std::optional<size_t> historical_index;
        bool ambiguous=false,interrupted_search=false;
        for(size_t i=0;i<historical_recovery_matchers_.size();++i) {
          if(history_bank_budget_exceeded_)break;
          if(recovery_pressured()){interrupted_search=true;break;}
          ++stats_.recovery_history_attempts;
          auto match=historical_recovery_matchers_[i]->match(points,predicted.timestamp,recovery_imu_pose_);
          local_candidate(match);
          if(match.ambiguous){ambiguous=true;continue;}
          if(!match.accepted)continue;
          if(historical &&
              ((position(match.registration.pose)-position(historical->registration.pose)).norm()>=.12 ||
               rotation(match.registration.pose).angularDistance(rotation(historical->registration.pose))>=.06))
            ambiguous=true;
          if(!historical || match.registration.rmse_m<historical->registration.rmse_m) {
            historical=std::move(match);historical_index=i;
          }
        }
        // A partial bank search has not excluded alternative alignments. Drain
        // input and retry later; never promote the best-so-far partial result.
        if(history_bank_budget_exceeded_) {
          candidate.accepted=false;candidate.reason="historical_reference_budget_exceeded";
        } else if(interrupted_search || recovery_pressured()) {
          candidate.accepted=false;candidate.reason="historical_search_deferred_for_sensor_backlog";
        } else if(ambiguous) {
          candidate.accepted=false;candidate.ambiguous=true;
          candidate.reason="ambiguous_historical_local_references";
        } else if(historical) {
          candidate=std::move(*historical);
          candidate.reason="unique_historical_local_alignment";
          active_recovery_history_=historical_index;
          // Three confirmations must refer to the same frozen reference.
          recovery_candidate_.reset();stats_.recovery_confirmation_scans=0;
        }
      }
      stats_.recovery_last_reason=candidate.reason;
      stats_.last_rmse_m=candidate.registration.rmse_m;
      stats_.last_correspondences=candidate.registration.correspondences;
      stats_.last_reference_regions=candidate.registration.reference_regions;
      stats_.last_effective_correspondences=candidate.registration.effective_correspondences;
      if(!candidate.accepted){active_recovery_history_.reset();reject_scan(candidate.reason);return;}
      const auto& candidate_pose=candidate.registration.pose;
      const bool consistent=recovery_candidate_ && candidate_pose.timestamp.nanoseconds>recovery_candidate_->timestamp.nanoseconds &&
          candidate_pose.timestamp.nanoseconds-recovery_candidate_->timestamp.nanoseconds<=2'500'000'000ULL &&
          (position(candidate_pose)-position(*recovery_candidate_)).norm()<=.15 &&
          rotation(candidate_pose).angularDistance(rotation(*recovery_candidate_))<=.10;
      stats_.recovery_confirmation_scans=consistent?stats_.recovery_confirmation_scans+1:1;
      recovery_candidate_=candidate_pose;
      if(stats_.recovery_confirmation_scans<3) {
        ++stats_.scans_rejected;stats_.message="RECOVERING: strict stable-map match "+
            std::to_string(stats_.recovery_confirmation_scans)+"/3; hold still";return;
      }
      aligned=std::move(candidate.registration);recovered=true;
    } else {
      aligned = registration_.align(all_points, predicted, matching_, eligible);
      if(config_.automatic_recovery_enabled &&
          (aligned.failure==RegistrationFailure::DidNotConverge ||
           aligned.failure==RegistrationFailure::InsufficientCorrespondences)) {
        bool pressured;
        {std::lock_guard lock(queue_mutex_);pressured=queued_bytes_-in_flight_bytes_>config_.max_queue_bytes/4;}
        if(!pressured) {
          if(aligned.failure==RegistrationFailure::DidNotConverge)
            aligned=retry_registration_.align(all_points,predicted,matching_,eligible);
          if(!aligned.accepted && config_.registration.balance_reference_regions &&
              (aligned.failure==RegistrationFailure::DidNotConverge ||
               aligned.failure==RegistrationFailure::InsufficientCorrespondences)) {
            const auto balanced=balanced_registration_.align(all_points,predicted,matching_,eligible);
            if(balanced.accepted){aligned=balanced;++balanced_registration_accepts_;}
            else if(aligned.failure==RegistrationFailure::DidNotConverge) {
              const auto stable=balanced_registration_.align_stable(all_points,predicted,matching_,eligible);
              if(stable.accepted){aligned=stable;++stable_registration_accepts_;}
            }
          }
        }
      }
    }
    if (!recovering && !pending_registration_retry_) {
      if (auto recent = corroborate_weak_map_fit(aligned, predicted, all_points, eligible)) {
        aligned = *recent;
        corroborated_by_recent_scans = true;
      }
    }
    stats_.last_rmse_m = aligned.rmse_m;
    stats_.last_correspondences = aligned.correspondences;
    stats_.last_reference_regions = aligned.reference_regions;
    stats_.last_effective_correspondences = aligned.effective_correspondences;
    if (!aligned.accepted) {
      // One inconclusive solve must not discard a still-covered motion
      // prediction and immediately require global-looking stable-map overlap.
      // Wait only within the existing short prediction horizon, and only for
      // nonconvergence. Missing IMU, degeneracy, bad residuals and other hard
      // failures still enter strict recovery immediately. Never integrate the
      // rejected estimate or its points/colors.
      const double since_accepted = pose_
          ? static_cast<double>(scan.end - pose_->timestamp.nanoseconds) * 1e-9 : 0;
      if (!recovering && pose_ && config_.automatic_recovery_enabled &&
          aligned.failure == RegistrationFailure::DidNotConverge &&
          aligned.query_count && aligned.correspondences >= config_.registration.minimum_correspondences &&
          double(aligned.correspondences) >= config_.registration.minimum_correspondence_ratio * double(aligned.query_count) &&
          std::isfinite(aligned.rmse_m) && aligned.rmse_m <= config_.registration.max_rmse_m &&
          std::isfinite(aligned.condition_number) && aligned.condition_number > 0 &&
          aligned.condition_number <= config_.registration.max_condition_number &&
          since_accepted < std::min(0.30, config_.maximum_prediction_interval_s)) {
        ++stats_.scans_rejected;
        if (!pending_registration_retry_) {
          tracking_failure_cause_ = registration_failure_message(aligned, config_.registration);
          tracking_gaps_.push_back({pose_->timestamp.nanoseconds,0,0,tracking_failure_cause_});
          pending_registration_retry_=true;
          motion_.reset();
        }
        preview_scans_.clear();preview_backlog_points_=0;
        references_.pause(scan.end);
        stats_.state=TrackingState::Lost;
        stats_.recovery_last_reason="transient_registration_retry";
        stats_.message="Short registration retry: map frozen; waiting for a fresh scan";
        return;
      }
      if (seed) matching_.clear();
      reject_scan(registration_failure_message(aligned, config_.registration));
      return;
    }
    const bool resumed_short_gap = pending_registration_retry_ && !recovered;
    PoseEstimate accepted = aligned.pose;
    accepted.timestamp = {scan.end, clock_};
    accepted.state = TrackingState::Tracking;
    accepted.segment_id=(recovered || resumed_short_gap)?pose_->segment_id+1:predicted.segment_id;
    // The seed tests geometric observability, not independent tracking accuracy.
    if (seed) accepted = predicted;
    Vector new_velocity = Vector::Zero();
    if (pose_ && !recovered) {
      const double dt = static_cast<double>(scan.end - pose_->timestamp.nanoseconds) * 1e-9;
      new_velocity = (position(accepted) - position(*pose_)) / dt;
      if (new_velocity.norm() > config_.maximum_speed_m_s) {
        reject_scan("Estimated speed exceeds configured motion limit"); return;
      }
    }
    stats_.colored_points += colorizer_.colorize(points, accepted.timestamp, scan.begin);
    auto transformed = world_points(points, accepted);
    std::vector<MapPoint> visible_transformed;
    if (output_view_.enabled()) {
      visible_transformed.reserve(transformed.size());
      for (size_t i = 0; i < selected.kept_indices.size(); ++i)
        if (output_visible[selected.kept_indices[i]]) visible_transformed.push_back(transformed[i]);
    }
    const bool new_keyframe = !matching_pose_ ||
        (position(accepted) - position(*matching_pose_)).norm() >= config_.matching_keyframe_translation_m ||
        rotation(accepted).angularDistance(rotation(*matching_pose_)) >= config_.matching_keyframe_rotation_rad;
    // TemporalCanvas budgets only original measured samples actually ready to
    // promote. Counting every unconfirmed endpoint here can stop a healthy map
    // even though none of those candidates will allocate a map block yet.
    if ((!config_.temporal_canvas.enabled &&
         (!fits(canvas_, transformed, config_.max_canvas_blocks, config_.max_canvas_block_storage_bytes) ||
          (new_keyframe && !fits(matching_, transformed, config_.max_matching_blocks, config_.max_matching_block_storage_bytes)))) ||
        trajectory_.size() >= config_.max_trajectory_poses) {
      if (seed) matching_.clear();
      fail("SLAM map or trajectory budget exceeded; save and start a new session"); return;
    }
    bool temporal_paused = false;
    if(recovered)temporal_.reset_after_tracking_gap(canvas_,matching_);
    if(recovered || resumed_short_gap)change_filter_.reset();
    const bool reliable = seed ||
        (aligned.rmse_m <= config_.temporal_canvas.maximum_pose_rmse_m &&
         aligned.condition_number <= config_.temporal_canvas.maximum_pose_condition_number);
    std::vector<RayObservation> rays;
    if (config_.temporal_canvas.enabled || config_.geometric_change_filter_enabled) {
      rays.reserve(all_points.size());
      const Rotation correction = rotation(accepted) * rotation(predicted).conjugate();
      const auto r = rotation(accepted); const auto t = position(accepted);
      size_t kept = 0;
      for (size_t i = 0; i < all_points.size(); ++i) {
        const uint64_t point_time = scan.begin + all_points[i].offset_ns;
        const Vector origin = position(accepted) + correction * scan_motion.translation_offset(point_time);
        const bool admitted = kept < selected.kept_indices.size() && selected.kept_indices[kept] == i;
        MapPoint endpoint;
        if (admitted) endpoint = transformed[kept++];
        else {
          const auto& p = all_points[i];
          const Vector w = r * Vector(p.x_m, p.y_m, p.z_m) + t;
          endpoint = {.x_m=w.x(), .y_m=w.y(), .z_m=w.z()};
        }
        rays.push_back({{.x_m = origin.x(), .y_m = origin.y(), .z_m = origin.z()}, endpoint, admitted});
      }
    }
    // Large corrections expose an uncertain prediction; do not teach free
    // space from it even if the solve ultimately passed the mapping gates.
    change_filter_.observe(scan.end, rays, reliable &&
        (seed || ((position(accepted)-position(predicted)).norm() <= .10 &&
                  rotation(accepted).angularDistance(rotation(predicted)) <= .04)));
    if (config_.temporal_canvas.enabled) {
      temporal_.update(scan.end, rays, reliable, canvas_, matching_);
      temporal_paused = !reliable;
      const auto temporal_stats = temporal_.stats();
      stats_.candidate_voxels = temporal_stats.candidate_cells;
      stats_.provisional_matching_voxels = temporal_stats.provisional_matching_cells;
      stats_.cleared_voxels = temporal_stats.cleared_cells;
      stats_.contradicted_candidate_voxels = temporal_stats.contradicted_candidates;
      stats_.expired_candidate_voxels = temporal_stats.expired_candidates;
      stats_.temporal_skipped_scans = temporal_stats.skipped_scans;
      stats_.temporal_capacity_deferred_candidates = temporal_stats.capacity_deferred_candidates;
      stats_.temporal_capacity_limited_scans = temporal_stats.capacity_limited_scans;
      stats_.temporal_capacity_deferred_last_scan = temporal_stats.capacity_deferred_last_scan;
      stats_.color_conflicts = temporal_stats.color_conflicts;
      (void)matching_.take_changes();
    } else {
      for (const auto& p : transformed) (void)canvas_.insert(p);
      if (new_keyframe && !seed) insert(matching_, transformed);
    }
    output_view_.apply_changes(canvas_, canvas_.take_changes());
    if (reliable && !temporal_paused) output_view_.observe(canvas_, visible_transformed);
    // Experimental RGB is computed only after geometric/temporal decisions.
    // Neither these color samples nor this cache can affect the two maps.
    // Historical colors survive clock/permission loss but never erased geometry.
    {
      // RGB is optional. Keep sensor data and the original fatal-overflow
      // guard intact; do not let presentation catch-up consume their margin.
      std::lock_guard queue_lock(queue_mutex_);
      // The in-flight event still occupies the input memory budget, but it is
      // not waiting backlog. A large valid packet alone must not pause RGB or
      // recovery forever when producers are already keeping up.
      const size_t waiting_bytes = queued_bytes_ - in_flight_bytes_;
      if (waiting_bytes > config_.max_queue_bytes / 4) preview_backpressure_ = true;
      else if (waiting_bytes <= config_.max_queue_bytes / 8) preview_backpressure_ = false;
      stats_.preview_backpressure_active = preview_backpressure_;
    }
    if (preview_backpressure_) {
      if (preview_colorizer_.active()) ++stats_.preview_deferred_scans;
      // Display apply checks the current representative; export always prunes.
      // Historical RGB can therefore wait without coloring removed geometry.
    } else {
    if (preview_archive_) preview_archive_->prune(canvas_);
    preview_colors_.prune(canvas_);
    if (preview_colorizer_.active() && !temporal_paused) {
      // Network images may arrive after their scan. Keep a small presentation
      // backlog instead of waiting for images in the SLAM scheduling path.
      preview_scans_.push_back({accepted, reliable, points, transformed, accepted.timestamp, scan.begin});
      preview_backlog_points_+=points.size();
      const size_t maximum_scans=continuous_sync_?500:3;
      const uint64_t maximum_age=continuous_sync_?45'000'000'000ULL:300'000'000;
      while (preview_scans_.size() > maximum_scans || preview_backlog_points_>1'000'000 ||
             (!preview_scans_.empty() && scan.end > preview_scans_.front().end.nanoseconds &&
              scan.end - preview_scans_.front().end.nanoseconds > maximum_age)) {
        preview_backlog_points_-=preview_scans_.front().points.size();
        ++stats_.preview_backlog_dropped_scans;
        preview_scans_.pop_front();
      }
      std::vector<MapPoint> association_points;
      std::vector<ProjectedCameraColor> association_colors;
      const auto associate=[&](const PreviewScan& recent) {
        std::shared_ptr<const sensors::CameraRgbFrame> image;
        const auto colors = preview_colorizer_.project(recent.points, recent.end, recent.begin,
                                                      semantic_ || photo_sectors_ ? &image : nullptr);
        if (!preview_colorizer_.active()) return;
        if (semantic_ && recent.pose.segment_id == accepted.segment_id && recent.reliable && reliable)
          semantic_->offer(recent.pose, image, recent.world, colors);
        if (photo_sectors_ && recent.pose.segment_id == accepted.segment_id && recent.reliable && reliable)
          photo_sectors_->offer(recent.pose, std::move(image), recent.world, colors);
        for (auto color : colors) {
          if (color.point_index >= recent.world.size()) continue;
          association_points.push_back(recent.world[color.point_index]);
          color.point_index = association_colors.size();
          association_colors.push_back(color);
        }
      };
      const size_t recent_begin=preview_scans_.size()>3?preview_scans_.size()-3:0;
      for(size_t i=recent_begin;i<preview_scans_.size();++i) associate(preview_scans_[i]);
      if(continuous_sync_ && preview_colorizer_.sync_estimate().ready) {
        for(size_t i=0;i<2 && preview_scans_.size()>3;++i) {
          associate(preview_scans_.front());
          preview_backlog_points_-=preview_scans_.front().points.size();preview_scans_.pop_front();
        }
      }
      // One bounded color batch per accepted scan, instead of up to five
      // separate SQLite transactions for the recent/history projections.
      if (!association_colors.empty() && preview_colorizer_.active()) {
        preview_colors_.update(canvas_, association_points, association_colors);
        if (preview_archive_) preview_archive_->update(canvas_, association_points, association_colors);
      }
      if (!preview_colorizer_.active()) { preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0;preview_backlog_points_=0; }
    } else if (!preview_colorizer_.active()) { preview_colors_.clear(); preview_scans_.clear();preview_backlog_points_=0;preview_backlog_points_=0; }
    else preview_colors_.prune(canvas_);
    }
    if (new_keyframe) matching_pose_ = accepted;
    if(config_.automatic_recovery_enabled && new_keyframe && reliable && !recovered)
      recovery_history_.record(canvas_,accepted,config_);
    velocity_ = (seed || recovered) ? Vector::Zero().eval()
                    : ((1.0 - config_.velocity_smoothing) * velocity_ +
                        config_.velocity_smoothing * new_velocity).eval();
    motion_.accepted(scan_motion);
    if (recovered || resumed_short_gap) motion_.reset();
    motion_.observe(accepted, reliable);
    if(reliable && !recovered && !resumed_short_gap) {
      accept_structural_revisit(accepted);
      if (config_.structural_references_enabled) {
        const auto motion = config_.use_imu ? imu_.reference_motion(scan.end) : ReferenceMotionIssue::ImuCoverage;
        references_.submit(output_view_.enabled() ? visible_transformed : transformed, accepted,
                           motion == ReferenceMotionIssue::None, config_.use_imu && imu_.ready(), motion);
      }
    } else if (recovered || resumed_short_gap) {
      references_.resume_local_tracking(accepted);
    } else references_.pause(scan.end);
    pose_ = accepted; trajectory_.push_back(accepted);
    if(reliable)last_reliable_pose_=accepted;
    if (config_.automatic_recovery_enabled && config_.temporal_canvas.enabled && reliable) {
      if (recent_scans_.size() >= 3) recent_scans_.pop_front();
      recent_scans_.push_back({accepted, std::move(transformed)});
    }
    ++stats_.scans_accepted;
    if (corroborated_by_recent_scans) ++stats_.recent_scan_agreements;
    stats_.map_voxels = canvas_.voxel_count(); stats_.map_blocks = canvas_.block_count();
    stats_.map_capacity_percent = static_cast<unsigned>(100.0 * std::max({
        double(canvas_.block_count()) / config_.max_canvas_blocks,
        double(canvas_.block_storage_bytes()) / config_.max_canvas_block_storage_bytes,
        double(matching_.block_count()) / config_.max_matching_blocks,
        double(matching_.block_storage_bytes()) / config_.max_matching_block_storage_bytes}));
    stats_.state = TrackingState::Tracking;
    if(recovered) {
      if(active_recovery_history_)++stats_.recovery_history_successes;
      stats_.recovery_active=false;++stats_.recovery_successes;
      stats_.recovery_last_reason="confirmed_against_stable_map";
      if(!tracking_gaps_.empty())tracking_gaps_.back().resumed_timestamp_ns=scan.end;
      recovery_matcher_.reset();recovery_candidate_.reset();recovery_imu_pose_.reset();recovery_origin_.reset();
      historical_recovery_matchers_.clear();active_recovery_history_.reset();
    }
    if(resumed_short_gap) {
      pending_registration_retry_=false;
      stats_.recovery_last_reason="fresh_scan_registration_restored";
      if(!tracking_gaps_.empty())tracking_gaps_.back().resumed_timestamp_ns=scan.end;
    }
    tracking_failure_cause_.clear();
    stats_.message = seed ? "Local map initialized; initial yaw and position are arbitrary"
                         : "Tracking against voxel map";
    if (corroborated_by_recent_scans) stats_.message = "Tracking confirmed by recent LiDAR scans and the local map";
    if(recovered)stats_.message="Tracking recovered in the same map; trajectory gap preserved";
    if(resumed_short_gap)stats_.message="Tracking resumed after a short registration retry; trajectory gap preserved";
    if (seed && config_.temporal_canvas.enabled)
      stats_.message = "Local reference initialized; canvas awaiting temporal confirmation; origin/yaw arbitrary";
    if (temporal_paused)
      stats_.message = "Pose accepted; temporal map frozen: registration quality below mapping threshold";
  }
  VoxelSlamConfig config_;
  mutable std::mutex state_mutex_, queue_mutex_;
  std::mutex finish_mutex_;
  std::condition_variable wake_, idle_;
  std::deque<QueuedEvent> queue_;
  uint64_t overflow_rejected_ = 0; // queue_mutex_
  size_t queued_bytes_ = 0, peak_queued_bytes_ = 0, in_flight_bytes_ = 0;
  bool stopping_ = false, busy_ = false, finished_ = false;
  std::atomic_bool overflow_{false};
  std::atomic_uint64_t rejected_input_{0};
  std::thread worker_;
  SparseVoxelMap canvas_, matching_;
  DirectionalMapView output_view_;
  VoxelRegistration registration_;
  VoxelRegistration retry_registration_;
  VoxelRegistration balanced_registration_;
  uint64_t balanced_registration_accepts_=0,stable_registration_accepts_=0;
  struct RecentScan { PoseEstimate pose; std::vector<MapPoint> points; };
  std::deque<RecentScan> recent_scans_;
  ImuTracker imu_;
  MotionTrajectory motion_;
  StructuralReferenceService references_;
  LiveMapCorrection map_correction_;
  TemporalCanvas temporal_;
  RegistrationChangeFilter change_filter_;
  CameraColorizer colorizer_;
  std::shared_ptr<ContinuousCameraSync> continuous_sync_;
  CameraPreviewColorizer preview_colorizer_;
  mutable CameraPreviewCache preview_colors_; // state_mutex_; presentation only
  std::unique_ptr<CameraRgbArchive> preview_archive_; // opt-in disk history, never a SLAM map
  std::unique_ptr<SemanticGuide> semantic_;
  std::unique_ptr<LivePhotoSectors> photo_sectors_;
  struct PreviewScan {
    PoseEstimate pose;
    bool reliable;
    std::vector<sensors::LidarPoint> points;
    std::vector<MapPoint> world;
    timesync::SensorTimestamp end;
    uint64_t begin;
  };
  mutable std::deque<PreviewScan> preview_scans_; // <=3 accepted scans, <=300 ms
  mutable size_t preview_backlog_points_ = 0;
  bool preview_backpressure_ = false; // state_mutex_; queue hysteresis 1/4 -> 1/8
  Scan assembling_;
  std::deque<Scan> pending_;
  std::optional<uint32_t> sensor_id_;
  std::atomic_uint64_t sync_sensor_identity_{UINT64_MAX};
  timesync::ClockSource clock_ = timesync::ClockSource::Unknown;
  std::optional<uint64_t> last_lidar_time_;
  std::optional<PoseEstimate> pose_;
  std::optional<PoseEstimate> last_reliable_pose_;
  std::optional<PoseEstimate> matching_pose_;
  std::vector<PoseEstimate> trajectory_;
  std::vector<TrackingGapEvent> tracking_gaps_;
  std::unique_ptr<RecoveryMatcher> recovery_matcher_;
  std::optional<PoseEstimate> recovery_origin_;
  RecoveryReferenceHistory recovery_history_;
  std::vector<std::unique_ptr<RecoveryMatcher>> historical_recovery_matchers_;
  std::optional<size_t> active_recovery_history_;
  bool history_matchers_prepared_=false;
  bool history_bank_budget_exceeded_=false;
  uint64_t last_history_attempt_ns_=0;
  std::optional<PoseEstimate> recovery_candidate_;
  std::optional<PoseEstimate> recovery_imu_pose_;
  bool pending_registration_retry_=false;
  uint64_t recovery_started_ns_=0,last_recovery_attempt_ns_=0;
  Vector velocity_ = Vector::Zero();
  SlamStats stats_;
  uint64_t latest_measurement_ns_ = 0;
  /// Retain the first rejection in an uninterrupted tracking loss. Later gap
  /// guards must not hide the event that actually caused tracking to stop.
  std::string tracking_failure_cause_;
};

VoxelSlamEngine::VoxelSlamEngine(VoxelSlamConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {}
VoxelSlamEngine::~VoxelSlamEngine() = default;
void VoxelSlamEngine::on_lidar_frame(const sensors::LidarFrame& v) { impl_->enqueue(v); }
bool VoxelSlamEngine::submit_camera_image(sensors::CameraRgbFrame frame) { return impl_->camera(std::move(frame)); }
void VoxelSlamEngine::on_imu_sample(const imu::ImuSample& v) { impl_->enqueue(v); }
void VoxelSlamEngine::reset() {
  auto config = impl_->config();
  // Reset can accompany a clock/device epoch change. It must not renew the
  // permission or silently reuse an empirical offset from the previous run.
  config.camera_preview.enabled = false;
  config.camera_preview.persist_colors_for_export = false;
  impl_->finish(); impl_ = std::make_unique<Impl>(config);
}
void VoxelSlamEngine::wait_until_idle() { impl_->wait_until_idle(); }
void VoxelSlamEngine::finish() { impl_->finish(); }
std::optional<PoseEstimate> VoxelSlamEngine::latest_pose() const { return impl_->pose(); }
SlamStats VoxelSlamEngine::stats() const { return impl_->stats(); }
StructuralReferenceStatus VoxelSlamEngine::reference_status() const { return impl_->reference_status(); }
void VoxelSlamEngine::export_references(const std::filesystem::path& path) const { impl_->export_references(path); }
std::vector<MapPoint> VoxelSlamEngine::map_points(size_t max_points) const { return impl_->points(max_points); }
std::vector<MapPoint> VoxelSlamEngine::preview_map_points(size_t max_points) const { return impl_->points(max_points, true); }
std::vector<MapPoint> VoxelSlamEngine::observed_rgb_map_points(size_t max_points) const {
  std::vector<uint32_t> unused;
  return impl_->observed_rgb_points(max_points, nullptr, unused);
}
std::vector<MapPoint> VoxelSlamEngine::observed_rgb_map_points(size_t max_points,
    const StructuralReferenceStatus& reference, std::vector<uint32_t>& wall_indices) const {
  return impl_->observed_rgb_points(max_points, &reference, wall_indices);
}
std::vector<PoseEstimate> VoxelSlamEngine::trajectory() const { return impl_->trajectory(); }
std::vector<TrackingGapEvent> VoxelSlamEngine::tracking_gaps() const { return impl_->gaps(); }
void VoxelSlamEngine::save_map(const std::filesystem::path& path) const { impl_->save(path); }
void VoxelSlamEngine::export_ply(const std::filesystem::path& path) const { impl_->ply(path); }
void VoxelSlamEngine::export_preview_ply(const std::filesystem::path& path) const { impl_->preview_ply(path); }
void VoxelSlamEngine::export_full_rgb_ply(const std::filesystem::path& path) const { impl_->preview_ply(path,true); }
void VoxelSlamEngine::export_trajectory(const std::filesystem::path& path) const { impl_->csv(path); }
void VoxelSlamEngine::export_session_report(const std::filesystem::path& path) const { impl_->session_report(path); }
}  // namespace atlas::slam
