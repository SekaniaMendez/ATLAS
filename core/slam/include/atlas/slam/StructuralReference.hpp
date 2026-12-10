#pragma once
#include <atlas/slam/ISlamEngine.hpp>
#include <atlas/slam/SparseVoxelMap.hpp>
#include <array>
#include <optional>
#include <string>
#include <vector>

namespace atlas::slam {
enum class ReferenceStage : uint32_t { Searching, Candidate, Holding, Confirmed, Revisit, Suspended };
enum class ReferenceGuidance : uint32_t { None, SecondWall, Floor, FloorAndWall };
struct StructuralReferenceStatus {
  uint64_t timestamp_ns = 0;
  ReferenceStage stage = ReferenceStage::Searching;
  uint32_t reference_id = 0, reference_count = 0, observability_rank = 0;
  float held_seconds = 0, required_seconds = 8;
  /// Historical wire field. Geometry-based captures leave this at zero.
  float wall_probability = 0;
  std::array<double, 3> origin{};
  std::array<double, 9> axes{1,0,0,0,1,0,0,0,1};
  std::string message = "Apoya el conjunto frente a una pared o esquina y espera seguimiento activo";
  ReferenceGuidance guidance = ReferenceGuidance::None;
  uint32_t secondary_views = 0;
  /// Center of an observed patch in local map coordinates, at its observation time.
  std::optional<std::array<double,3>> guidance_target;
  uint64_t guidance_target_timestamp_ns = 0;
};
/// Measured patch at support_updated_timestamp_ns, expressed in the support
/// map frame. floor identifies a lower horizontal candidate, not a surveyed floor.
struct StructuralReferencePlane {
  std::array<double,3> normal{}, center{};
  double offset_m = 0;
  uint32_t support_cells = 0;
  bool floor = false;
  uint32_t independent_observations = 0;
};
struct StructuralReferenceRecord {
  uint32_t id = 0, observability_rank = 0;
  PoseEstimate capture_pose;
  uint64_t last_seen_timestamp_ns = 0;
  uint64_t support_updated_timestamp_ns = 0;
  std::array<double, 3> origin{}, wall_normal{};
  std::array<double, 9> axes{};
  double wall_offset_m = 0;
  uint32_t independent_observations = 0;
  /// Only stable-plane samples in the map frame. Never a manufactured rectangle.
  std::vector<MapPoint> points;
  std::vector<StructuralReferencePlane> planes;
};
} // namespace atlas::slam
