#pragma once
#include <atlas/slam/StructuralReference.hpp>
#include <atlas/geometry/LiveGeometry.hpp>
#include "StructuralRevisitMatcher.hpp"
#include "ReferenceCaptureMotion.hpp"
#include <bitset>
#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <memory>
#include <optional>
#include <thread>
#include <unordered_set>

namespace atlas::slam {
class LiveMapCorrection;
struct ConfirmedRevisit {
  StructuralRevisitMatch match;
  PoseEstimate observed_pose;
};
struct RevisitDiagnostics {
  uint64_t attempts = 0, timestamp_ns = 0;
  std::string reason;
};
struct ReferenceObservation {
  PoseEstimate pose;
  std::vector<MapPoint> points;
  bool imu_stationary = false, gravity_aligned = false;
  ReferenceMotionIssue motion_issue = ReferenceMotionIssue::None;
};
/// Active wall inliers from one accepted structural window, keyed in the
/// uncorrected canvas. A representative must also lie on the corresponding wall.
struct ReferenceWallSupport {
  std::unordered_map<VoxelKey, uint8_t, VoxelKeyHash> cells;
  std::array<std::array<double,4>,2> planes{};
  [[nodiscard]] bool contains(const SparseVoxelMap& canvas, const MapPoint& point) const;
};
/// Pure state machine; tests can supply measured surfaces without a worker.
class StructuralReferenceTracker {
 public:
  explicit StructuralReferenceTracker(std::optional<double> wall_voxel_size = std::nullopt);
  void consume(const ReferenceObservation&, const geometry::GeometrySnapshot&);
  void invalidate(uint64_t timestamp_ns = 0);
  void pause(uint64_t timestamp_ns, ReferenceMotionIssue issue);
  void resume_local_tracking(const PoseEstimate& recovered);
  void mark_verified_revisit(uint32_t reference_id, uint64_t timestamp_ns, uint32_t measured_rank);
  const StructuralReferenceStatus& status() const { return status_; }
  std::shared_ptr<const ReferenceWallSupport> wall_support(const StructuralReferenceStatus& expected) const;
  const std::vector<StructuralReferenceRecord>& records() const { return records_; }
 private:
  StructuralReferenceStatus status_;
  std::vector<StructuralReferenceRecord> records_;
  void clear_candidate();
  std::optional<PoseEstimate> hold_pose_, sector_pose_;
  std::array<double,3> hold_normal_{};
  std::array<double,3> hold_center_{};
  double hold_offset_ = 0;
  uint64_t last_timestamp_ = 0, last_valid_ns_ = 0, held_ns_ = 0;
  bool paused_ = false;
  bool reframe_permitted_ = false;
  uint32_t observations_ = 0;
  struct HeldPlane {
    std::array<double,3> normal, center;
    double offset_m = 0;
    bool matches(const geometry::Surface& surface) const;
  };
  struct SecondaryFace {
    std::array<HeldPlane,3> planes{};
    std::unordered_set<VoxelKey,VoxelKeyHash> common_cells;
    size_t largest_footprint = 0;
    std::vector<MapPoint> points;
    uint64_t first_ns = 0, last_ns = 0;
    uint32_t views = 0;
    bool matches(const geometry::Surface& surface) const;
  };
  std::optional<SecondaryFace> secondary_face_;
  uint32_t extending_id_ = 0;
  void observe_secondary(const geometry::Surface& surface, const ReferenceObservation& observation);
  void guide(bool floor, bool second, const geometry::Surface* hint, uint64_t time);
  std::vector<HeldPlane> hold_planes_;
  std::vector<MapPoint> hold_points_;
  std::optional<SparseVoxelMap> wall_grid_;
  std::shared_ptr<const ReferenceWallSupport> wall_support_;
  void update_wall_support(const ReferenceObservation&, const geometry::Surface&,
                           const geometry::Surface* secondary, const geometry::Surface* floor);
};
/// Single latest observation queue; analysis cannot block LiDAR ingestion.
class StructuralReferenceService {
 public:
  explicit StructuralReferenceService(bool enabled, bool correct_revisits = false,
                                      std::optional<double> wall_voxel_size = std::nullopt);
  ~StructuralReferenceService();
  void submit(const std::vector<MapPoint>&, const PoseEstimate&, bool stationary, bool gravity,
              ReferenceMotionIssue issue = ReferenceMotionIssue::None);
  void pause(uint64_t timestamp_ns);
  void resume_local_tracking(const PoseEstimate& recovered);
  void invalidate();
  void finish();
  void wait_until_idle();
  StructuralReferenceStatus status(const LiveMapCorrection* correction = nullptr) const;
  std::shared_ptr<const ReferenceWallSupport> wall_support(const StructuralReferenceStatus& expected) const;
  std::vector<StructuralReferenceRecord> records() const;
  void save(const std::filesystem::path&, const LiveMapCorrection* correction = nullptr) const;
  std::optional<ConfirmedRevisit> take_revisit();
  RevisitDiagnostics diagnostics() const;
  void report_revisit(uint64_t timestamp_ns, std::string reason);
  bool failed() const { return failed_.load(); }
  std::string fatal_reason() const;
 private:
  void run();
  void stop_with_error(std::string message);
  void verify_window(std::optional<StructuralRevisitMatch>, const PoseEstimate&);
  bool enabled_ = false, stopping_ = false;
  bool processing_window_ = false;
  bool correct_revisits_ = false;
  bool collect_wall_support_ = false;
  // IDs are allocated consecutively, up to the tracker's 64 saved references.
  std::bitset<65> departed_;
  std::optional<ConfirmedRevisit> previous_match_, confirmed_revisit_;
  RevisitDiagnostics diagnostics_;
  std::atomic_bool failed_ = false;
  std::string fatal_message_;
  uint64_t last_submit_ = 0, epoch_ = 0;
  uint64_t window_begin_ = 0;
  size_t window_frames_ = 0;
  std::optional<ReferenceObservation> accumulating_;
  std::optional<PoseEstimate> window_pose_;
  std::optional<PoseEstimate> last_input_pose_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<ReferenceObservation> pending_;
  StructuralReferenceTracker tracker_;
  std::thread worker_;
};
} // namespace atlas::slam
