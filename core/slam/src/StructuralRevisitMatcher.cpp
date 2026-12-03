#include "StructuralRevisitMatcher.hpp"
#include "PartialRevisitRegistration.hpp"
#include "VoxelRegistration.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace atlas::slam {
namespace {

using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;

Vector position(const PoseEstimate& pose) { return {pose.x_m, pose.y_m, pose.z_m}; }
Rotation rotation(const PoseEstimate& pose) { return {pose.qw, pose.qx, pose.qy, pose.qz}; }

VoxelRegistrationConfig revisit_config() {
  VoxelRegistrationConfig config;
  config.max_query_points = 900;
  config.minimum_correspondences = 50;
  config.minimum_correspondence_ratio = .55;
  config.max_rmse_m = .035;
  config.max_condition_number = 1500;
  config.minimum_information_eigenvalue = .0004;
  config.max_translation_correction_m = .50;
  config.max_rotation_correction_rad = .15;
  config.max_plane_residual_m = .28;
  return config;
}

struct MatchCloud {
  SparseVoxelMap map{SparseVoxelMapConfig{.voxel_size_m = .18, .max_samples_per_voxel = 4}};
  std::vector<sensors::LidarPoint> queries;
  std::vector<sensors::LidarPoint> held_out;
};
enum class CloudSupport { Ready, Insufficient, OverBudget };

// Express BOTH clouds in the current sensor's estimated axes. Registration
// consequently estimates a small local transform even far from the map origin.
// Split the new observation by spatial cell: reverse validation must see fresh
// measured surface support unavailable to the forward fit.
CloudSupport prepare_cloud(std::span<const MapPoint> points, const PoseEstimate& pose,
                           bool split_observation, bool measure_planes, MatchCloud& cloud) {
  const SparseVoxelMap sampling_grid(SparseVoxelMapConfig{.voxel_size_m = .08});
  std::unordered_set<VoxelKey, VoxelKeyHash> seen;
  const Vector center = position(pose);
  const Rotation inverse = rotation(pose).normalized().conjugate();
  for (const auto& world : points) {
    const Vector local = inverse * (Vector(world.x_m, world.y_m, world.z_m) - center);
    const MapPoint sample{local.x(), local.y(), local.z()};
    const auto key = sampling_grid.voxel_key_for(sample);
    if (!key || !seen.insert(*key).second) continue;
    const bool held_out = split_observation && (VoxelKeyHash{}(*key) % 2 == 0);
    if (!held_out || measure_planes) {
      auto& partition = held_out ? cloud.held_out : cloud.queries;
      partition.push_back({float(local.x()), float(local.y()), float(local.z())});
    }
    if (!split_observation || held_out) {
      cloud.map.insert(sample);
      // A reference normally occupies a few dozen blocks. An extensive or
      // corrupted window cannot consume an unbounded second map on the worker.
      if (cloud.map.block_count() > 768) return CloudSupport::OverBudget;
    }
  }
  if (measure_planes)
    return cloud.queries.size() >= 18 && cloud.map.voxel_count() >= 6 &&
           (!split_observation || cloud.held_out.size() >= 18) ? CloudSupport::Ready : CloudSupport::Insufficient;
  return cloud.queries.size() >= 50 && cloud.map.voxel_count() >= 50
      ? CloudSupport::Ready : CloudSupport::Insufficient;
}

uint64_t support_time(const StructuralReferenceRecord& ref) {
  // A partial frame promoted to rank three retains its original virtual origin;
  // its measured registration support is replaced at the later observation.
  return ref.support_updated_timestamp_ns ? ref.support_updated_timestamp_ns : ref.capture_pose.timestamp.nanoseconds;
}

bool eligible(const StructuralReferenceRecord& ref, const PoseEstimate& pose) {
  const auto& anchor = ref.capture_pose;
  const Vector delta = position(anchor) - position(pose);
  return ref.id != 0 && ref.observability_rank >= 1 && ref.observability_rank <= 3 && anchor.timestamp.nanoseconds != 0 &&
         support_time(ref) >= anchor.timestamp.nanoseconds && support_time(ref) < pose.timestamp.nanoseconds &&
         anchor.timestamp.source == pose.timestamp.source && anchor.segment_id == pose.segment_id &&
         delta.head<2>().norm() <= 4.0 && std::abs(delta.z()) < 1.25;
}

const char* failure_message(RegistrationFailure failure) {
  switch (failure) {
    case RegistrationFailure::DegenerateGeometry:
      return "la geometría no determina una posición y orientación únicas";
    case RegistrationFailure::InsufficientCorrespondences:
      return "solape o correspondencias insuficientes con la referencia";
    case RegistrationFailure::ExcessiveResidual:
      return "el error entre superficies supera 3,5 cm RMS";
    case RegistrationFailure::ExcessiveCorrection:
      return "la corrección excede el límite local de distancia o ángulo";
    case RegistrationFailure::DidNotConverge:
      return "el ajuste entre superficies no convergió";
    case RegistrationFailure::EmptyMap:
    case RegistrationFailure::InsufficientPoints:
      return "faltan muestras geométricas independientes";
    case RegistrationFailure::InvalidInput:
    case RegistrationFailure::NumericalFailure:
      return "la geometría no permite una solución numérica válida";
    case RegistrationFailure::None:
      return "no se confirmó la coincidencia";
  }
  return "no se confirmó la coincidencia";
}

}  // namespace

std::optional<StructuralRevisitMatch> match_structural_revisit(
    std::span<const StructuralReferenceRecord> references, std::span<const MapPoint> world_points,
    const PoseEstimate& observed_pose, std::string* reason) {
  const auto reject = [&](const char* message) {
    if (reason) *reason = message;
    return std::nullopt;
  };
  if (observed_pose.state != TrackingState::Tracking || !position(observed_pose).allFinite() ||
      !std::isfinite(rotation(observed_pose).squaredNorm()) ||
      std::abs(rotation(observed_pose).squaredNorm() - 1.) > 1e-3)
    return reject("Pose de seguimiento inválida");
  const auto candidates = std::count_if(references.begin(), references.end(),
      [&](const auto& ref) { return eligible(ref, observed_pose); });
  // Reject an over-budget search in full; taking a prefix could hide an alias.
  if (candidates == 0) return reject("Falta una referencia medida cercana y anterior en el mismo segmento y reloj");
  if (candidates > 4) return reject("Más de cuatro referencias posibles superan el límite de búsqueda local");
  const bool has_measured_planes = std::any_of(references.begin(), references.end(), [&](const auto& ref) {
    return !ref.planes.empty() && eligible(ref, observed_pose);
  });
  MatchCloud observed;
  const auto observation_support = prepare_cloud(world_points, observed_pose, true, has_measured_planes, observed);
  if (observation_support == CloudSupport::OverBudget) return reject("La observación excede el tamaño del mapa local de verificación");
  if (observation_support == CloudSupport::Insufficient) return reject("La observación no contiene suficientes muestras espaciales distintas");
  const VoxelRegistration registration(revisit_config());
  std::optional<StructuralRevisitMatch> result;
  // If all candidates fail, report the one that reached the furthest check.
  unsigned diagnostic_stage = 0;
  if (reason) *reason = "La referencia guardada carece de soporte espacial suficiente";
  for (const auto& reference : references) {
    if (!eligible(reference, observed_pose)) continue;
    const bool measured = !reference.planes.empty();
    if (!measured && (reference.observability_rank != 3 ||
        observed.queries.size() < 50 || observed.map.voxel_count() < 50))
      continue;
    MatchCloud saved;
    const auto support = prepare_cloud(reference.points, observed_pose, false, measured, saved);
    if (support == CloudSupport::OverBudget)
      return reject("Una referencia excede el tamaño local de verificación y deja una coincidencia sin evaluar");
    if (support == CloudSupport::Insufficient) continue;
    if (measured) {
      std::string plane_reason;
      bool ambiguous = false;
      const auto match = align_measured_planes(reference, observed_pose, saved.queries, observed.queries,
                                               observed.held_out, plane_reason, ambiguous);
      if (ambiguous) {
        if (reason) *reason = plane_reason;
        return std::nullopt;
      }
      if (!match) {
        if (reason && diagnostic_stage < 2) *reason = plane_reason;
        diagnostic_stage = std::max(diagnostic_stage, 1U);
        continue;
      }
      if (result) return reject("Revisita ambigua entre dos referencias cercanas");
      result = match;
      continue;
    }
    const auto forward = registration.align(observed.queries, {}, saved.map);
    if (!forward.accepted) {
      if (reason && diagnostic_stage < 1)
        *reason = std::string("Al ajustar la observación, ") + failure_message(forward.failure);
      diagnostic_stage = std::max(diagnostic_stage, 1U);
      continue;
    }
    // Start from the original prediction, independently in the other direction.
    // Both fits must have full geometric rank and explain at least 55% of their
    // respective cloud. A wall-only query cannot establish a rigid closure.
    const auto reverse = registration.align(saved.queries, {}, observed.map);
    if (!reverse.accepted) {
      if (reason && diagnostic_stage < 2)
        *reason = std::string("Al validar la coincidencia inversa, ") + failure_message(reverse.failure);
      diagnostic_stage = std::max(diagnostic_stage, 2U);
      continue;
    }
    const auto cycle_rotation = rotation(reverse.pose) * rotation(forward.pose);
    const Vector cycle_translation = rotation(reverse.pose) * position(forward.pose) + position(reverse.pose);
    if (cycle_rotation.angularDistance(Rotation::Identity()) > .022 || cycle_translation.norm() > .035) {
      diagnostic_stage = 3;
      if (reason) *reason = "Los ajustes de ida y vuelta discrepan en posición u orientación";
      continue;
    }
    // Two plausible identities carry distinct capture times and cannot supply
    // a unique historical pose constraint, even if their local fits agree.
    if (result) return reject("Revisita ambigua entre dos referencias cercanas");
    const Rotation observed_rotation = rotation(observed_pose).normalized();
    const Rotation corrected_rotation = (observed_rotation * rotation(forward.pose)).normalized();
    const Vector corrected_position = position(observed_pose) + observed_rotation * position(forward.pose);
    auto corrected = observed_pose;
    corrected.x_m = corrected_position.x();
    corrected.y_m = corrected_position.y();
    corrected.z_m = corrected_position.z();
    corrected.qw = corrected_rotation.w();
    corrected.qx = corrected_rotation.x();
    corrected.qy = corrected_rotation.y();
    corrected.qz = corrected_rotation.z();
    result = StructuralRevisitMatch{reference.id, support_time(reference), corrected,
                                    std::max(forward.rmse_m, reverse.rmse_m)};
  }
  if (result && reason) *reason = result->observability_rank < 3
      ? "Coincidencia parcial verificada en las direcciones observables"
      : "Coincidencia geométrica recíproca y única";
  return result;
}

}  // namespace atlas::slam
