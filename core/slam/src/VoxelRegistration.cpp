#include "VoxelRegistration.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <array>
#include <map>
#include <vector>

namespace atlas::slam {
namespace {

using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

struct Transform {
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
};

struct Neighbor {
  double squared_distance;
  Eigen::Vector3d point;
};

struct Plane {
  Eigen::Vector3d center;
  Eigen::Vector3d normal;
};

struct Linearization {
  Matrix6 information = Matrix6::Zero();
  Vector6 gradient = Vector6::Zero();
  size_t count = 0;
  double squared_error = 0.0;
  double total_weight = 0.0;
  size_t regions = 0;
};

bool positive_finite(double value) { return std::isfinite(value) && value > 0.0; }

bool valid_config(const VoxelRegistrationConfig& c) {
  return (c.search_backend == RegistrationSearchBackend::VoxelHash ||
          c.search_backend == RegistrationSearchBackend::IncrementalKdTree) &&
      c.max_iterations > 0 && c.max_iterations <= 100 &&
      c.max_query_points >= c.minimum_correspondences && c.max_query_points <= 1000000 &&
      c.minimum_correspondences >= 6 &&
      c.minimum_plane_neighbors >= 3 && c.nearest_neighbors >= c.minimum_plane_neighbors &&
      c.nearest_neighbors <= 512 &&
      c.neighbor_radius_voxels > 0 && c.neighbor_radius_voxels <= 8 &&
      positive_finite(c.max_correspondence_distance_m) &&
      positive_finite(c.max_plane_residual_m) &&
      positive_finite(c.max_planarity_ratio) && c.max_planarity_ratio < 1.0 &&
      positive_finite(c.minimum_plane_spread_m) &&
      positive_finite(c.huber_delta_m) &&
      positive_finite(c.convergence_translation_m) &&
      positive_finite(c.convergence_rotation_rad) &&
      positive_finite(c.max_translation_correction_m) &&
      positive_finite(c.max_rotation_correction_rad) &&
      c.max_rotation_correction_rad <= 3.14159265358979323846 &&
      positive_finite(c.max_rmse_m) &&
      positive_finite(c.minimum_correspondence_ratio) && c.minimum_correspondence_ratio <= 1.0 &&
      positive_finite(c.max_condition_number) && c.max_condition_number >= 1.0 &&
      positive_finite(c.minimum_information_eigenvalue) &&
      positive_finite(c.reference_region_size_m) && c.maximum_region_correspondences > 0 &&
      std::isfinite(c.max_correspondence_distance_m * c.max_correspondence_distance_m) &&
      std::isfinite(c.minimum_plane_spread_m * c.minimum_plane_spread_m);
}

std::optional<Transform> transform_of(const PoseEstimate& pose) {
  Transform transform{Eigen::Quaterniond(pose.qw, pose.qx, pose.qy, pose.qz),
                      Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m)};
  if (!transform.translation.allFinite() || !transform.rotation.coeffs().allFinite() ||
      !positive_finite(transform.rotation.squaredNorm())) return std::nullopt;
  transform.rotation.normalize();
  return transform;
}

PoseEstimate pose_of(const Transform& transform, const PoseEstimate& reference) {
  auto pose = reference;
  pose.x_m = transform.translation.x();
  pose.y_m = transform.translation.y();
  pose.z_m = transform.translation.z();
  pose.qx = transform.rotation.x();
  pose.qy = transform.rotation.y();
  pose.qz = transform.rotation.z();
  pose.qw = transform.rotation.w();
  return pose;
}

std::optional<Plane> fit_plane(std::span<const Neighbor> neighbors,
                               const VoxelRegistrationConfig& config) {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (const auto& neighbor : neighbors) center += neighbor.point;
  center /= static_cast<double>(neighbors.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& neighbor : neighbors) {
    const Eigen::Vector3d difference = neighbor.point - center;
    covariance.noalias() += difference * difference.transpose();
  }
  covariance /= static_cast<double>(neighbors.size());
  if (!covariance.allFinite()) return std::nullopt;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
  const double minimum_spread_squared =
      config.minimum_plane_spread_m * config.minimum_plane_spread_m;
  if (eigen.info() != Eigen::Success ||
      eigen.eigenvalues()[1] < minimum_spread_squared ||
      eigen.eigenvalues()[0] > config.max_planarity_ratio * eigen.eigenvalues()[1])
    return std::nullopt;
  const Eigen::Vector3d normal = eigen.eigenvectors().col(0);
  for (const auto& neighbor : neighbors)
    if (std::abs(normal.dot(neighbor.point - center)) > config.max_plane_residual_m)
      return std::nullopt;
  return Plane{center, normal};
}

Linearization linearize(const std::vector<Eigen::Vector3d>& points,
                        const Transform& transform, const SparseVoxelMap& map,
                        const VoxelRegistrationConfig& config, double lever_arm,
                        bool adaptive_neighborhoods,
                        std::vector<std::optional<Plane>>* fixed_planes = nullptr,
                        bool populate_planes = false) {
  Linearization result;
  const double max_distance_squared =
      config.max_correspondence_distance_m * config.max_correspondence_distance_m;
  std::vector<Neighbor> neighbors;
  using Region = std::array<int64_t, 4>;
  struct Correspondence { Vector6 jacobian; double residual, robust_weight; Region region; };
  std::vector<Correspondence> correspondences;
  correspondences.reserve(points.size());
  std::map<Region, size_t> regions;
  std::map<Region, size_t> populations;
  const auto region_of = [&](const Eigen::Vector3d& point) -> std::optional<Region> {
    const Eigen::Vector3d cell = (point / config.reference_region_size_m).array().floor();
    if ((cell.array().abs() > static_cast<double>(INT32_MAX)).any()) return std::nullopt;
    return Region{static_cast<int64_t>(cell.x()), static_cast<int64_t>(cell.y()),
                  static_cast<int64_t>(cell.z()), 0};
  };
  // Fixed scan-space populations: neither changing PCA normals nor the current
  // candidate pose can move a query between weight bins inside the solve.
  if (config.balance_reference_regions)
    for (const auto& point : points) if (auto region = region_of(point)) ++populations[*region];
  for (size_t query_index = 0; query_index < points.size(); ++query_index) {
    const auto& point = points[query_index];
    // A left rotation increment is applied around the sensor origin, not around
    // the project origin, so distant map coordinates cannot spoil conditioning.
    const Eigen::Vector3d rotated = transform.rotation * point;
    const Eigen::Vector3d world = rotated + transform.translation;
    std::optional<Plane> plane;
    if (fixed_planes && !populate_planes) plane = (*fixed_planes)[query_index];
    else {
    const auto key = map.voxel_key_for({world.x(), world.y(), world.z()});
    if (!key) continue;
    neighbors.clear();
    const auto cells = config.search_backend == RegistrationSearchBackend::IncrementalKdTree
        ? map.kd_neighbors(*key, config.neighbor_radius_voxels)
        : map.neighbors(*key, config.neighbor_radius_voxels);
    for (const auto& cell : cells) {
      std::optional<Neighbor> representative;
      for (const auto& sample : cell.voxel->samples) {
        const Eigen::Vector3d candidate(sample.x_m, sample.y_m, sample.z_m);
        const double distance = (candidate - world).squaredNorm();
        if (std::isfinite(distance) && distance <= max_distance_squared &&
            (!representative || distance < representative->squared_distance))
          representative = Neighbor{distance, candidate};
      }
      // A repeatedly observed point can occupy every slot in a voxel's ring.
      // Counting those duplicates as k independent neighbors collapses the fit
      // onto a point/line. One measured representative per cell keeps spatial
      // support without averaging incompatible surfaces across a cell.
      if (representative) neighbors.push_back(*representative);
    }
    if (neighbors.size() < config.minimum_plane_neighbors) continue;
    const auto count = std::min(config.nearest_neighbors, neighbors.size());
    if (neighbors.size() > count) {
      std::nth_element(neighbors.begin(), neighbors.begin() + static_cast<std::ptrdiff_t>(count),
                       neighbors.end(), [](const Neighbor& a, const Neighbor& b) {
                         return a.squared_distance < b.squared_distance;
                       });
    }
    plane = fit_plane(std::span(neighbors).first(count), config);
    const auto adaptive_minimum = std::max<size_t>(6, config.minimum_plane_neighbors);
    if (adaptive_neighborhoods && !plane && count > adaptive_minimum) {
      // At door frames a broad neighborhood can straddle two valid surfaces.
      // Shrink only a geometrically invalid fit (12 -> 8 -> 6 by default),
      // retaining independent cells, planar spread and every quality limit.
      std::sort(neighbors.begin(), neighbors.begin() + static_cast<std::ptrdiff_t>(count),
                [](const Neighbor& a, const Neighbor& b) {
                  return a.squared_distance < b.squared_distance;
                });
      auto fit_count = count;
      while (!plane && fit_count > adaptive_minimum) {
        fit_count = std::max(adaptive_minimum, fit_count * 2 / 3);
        plane = fit_plane(std::span(neighbors).first(fit_count), config);
      }
    }
    if (fixed_planes) (*fixed_planes)[query_index] = plane;
    }
    if (!plane) continue;
    const auto& normal = plane->normal;
    // Select the surface from map geometry, never by trying smaller subsets
    // until the current query's residual happens to pass.
    const double residual = normal.dot(world - plane->center);
    if (!std::isfinite(residual) ||
        std::abs(residual) > config.max_plane_residual_m) continue;
    const double weight = std::abs(residual) <= config.huber_delta_m
        ? 1.0 : config.huber_delta_m / std::abs(residual);
    Vector6 jacobian;
    jacobian.head<3>() = rotated.cross(normal) / lever_arm;
    jacobian.tail<3>() = normal;
    const auto region_value = region_of(point);
    if (!region_value) continue;
    const auto& region = *region_value;
    ++regions[region];
    correspondences.push_back({jacobian, residual, weight, region});
    result.squared_error += residual * residual;
    ++result.count;
  }
  for (const auto& match : correspondences) {
    const double balance = config.balance_reference_regions
        ? std::min(1.0, double(config.maximum_region_correspondences) / double(populations.at(match.region)))
        : 1.0;
    const double weight = balance * match.robust_weight;
    result.information.noalias() += weight * match.jacobian * match.jacobian.transpose();
    result.gradient.noalias() += weight * match.jacobian * match.residual;
    result.total_weight += weight;
  }
  result.regions = regions.size();
  return result;
}

bool inspect(const Linearization& linearization, size_t query_count,
             const VoxelRegistrationConfig& config, RegistrationResult& result,
             Eigen::SelfAdjointEigenSolver<Matrix6>& eigen) {
  result.correspondences = linearization.count;
  result.reference_regions = linearization.regions;
  result.effective_correspondences = linearization.total_weight;
  result.rmse_m = linearization.count
      ? std::sqrt(linearization.squared_error / static_cast<double>(linearization.count)) : 0.0;
  if (linearization.count < config.minimum_correspondences ||
      static_cast<double>(linearization.count) <
          static_cast<double>(query_count) * config.minimum_correspondence_ratio) {
    result.failure = RegistrationFailure::InsufficientCorrespondences;
    return false;
  }
  if (!linearization.information.allFinite() || !linearization.gradient.allFinite() ||
      !positive_finite(linearization.total_weight)) {
    result.failure = RegistrationFailure::NumericalFailure;
    return false;
  }
  const double normalization = config.balance_reference_regions
      ? linearization.total_weight : double(linearization.count);
  eigen.compute(linearization.information / normalization);
  if (eigen.info() != Eigen::Success) {
    result.failure = RegistrationFailure::NumericalFailure;
    return false;
  }
  const double smallest = eigen.eigenvalues()[0];
  const double largest = eigen.eigenvalues()[5];
  result.condition_number = smallest > 0.0 ? largest / smallest
                                          : std::numeric_limits<double>::infinity();
  result.degenerate = smallest < config.minimum_information_eigenvalue ||
      !std::isfinite(result.condition_number) || result.condition_number > config.max_condition_number;
  if (result.degenerate) result.failure = RegistrationFailure::DegenerateGeometry;
  return !result.degenerate;
}

}  // namespace

VoxelRegistration::VoxelRegistration(VoxelRegistrationConfig config) : config_(config) {
  if (!valid_config(config_)) throw std::invalid_argument("Invalid voxel registration configuration");
}

RegistrationResult VoxelRegistration::align(std::span<const sensors::LidarPoint> points,
                                           const PoseEstimate& initial,
                                           const SparseVoxelMap& map,
                                           std::span<const uint8_t> eligible) const {
  const auto result = align_once(points, initial, map, false, eligible);
  if (result.failure == RegistrationFailure::InsufficientCorrespondences) {
    // Preserve healthy broad-neighborhood estimates. If mixed surfaces removed
    // too much support, retry from the ORIGINAL prediction and unchanged map.
    // Keep one neighborhood policy throughout the retry and final validation.
    // Degeneracy, excessive corrections/residuals and nonconvergence are not
    // reasons to try this alternative association.
    const auto adaptive = align_once(points, initial, map, true, eligible);
    if (adaptive.accepted) return adaptive;
  }
  return result;
}

RegistrationResult VoxelRegistration::align_stable(std::span<const sensors::LidarPoint> points,
    const PoseEstimate& initial, const SparseVoxelMap& map, std::span<const uint8_t> eligible) const {
  return align_once(points, initial, map, true, eligible, true);
}

RegistrationResult VoxelRegistration::align_once(std::span<const sensors::LidarPoint> points,
                                                const PoseEstimate& initial,
                                                const SparseVoxelMap& map,
                                                bool adaptive_neighborhoods,
                                                std::span<const uint8_t> eligible,
                                                bool fixed_associations) const {
  RegistrationResult result;
  result.pose = initial;
  const auto predicted = transform_of(initial);
  if (!predicted || (!eligible.empty() && eligible.size() != points.size())) {
    result.failure = RegistrationFailure::InvalidInput;
    return result;
  }
  if (map.voxel_count() == 0) {
    result.failure = RegistrationFailure::EmptyMap;
    return result;
  }
  if (points.size() < config_.minimum_correspondences) {
    result.failure = RegistrationFailure::InsufficientPoints;
    return result;
  }

  std::vector<Eigen::Vector3d> queries;
  const auto desired = std::min(points.size(), config_.max_query_points);
  queries.reserve(desired);
  double squared_range_sum = 0.0;
  for (size_t i = 0; i < desired; ++i) {
    // Spread a bounded sample over the entire scan, including temporal coverage.
    const auto index = static_cast<size_t>(
        (static_cast<long double>(i) * static_cast<long double>(points.size())) / desired);
    // Excluding one dynamic return must not resample every remaining query.
    // Keep the original scan's bounded indices, then apply its evidence mask.
    if (!eligible.empty() && !eligible[index]) continue;
    const auto& point = points[index];
    const Eigen::Vector3d value(point.x_m, point.y_m, point.z_m);
    if (!value.allFinite()) continue;
    squared_range_sum += value.squaredNorm();
    queries.push_back(value);
  }
  result.query_count = queries.size();
  if (queries.size() < config_.minimum_correspondences) {
    result.failure = RegistrationFailure::InsufficientPoints;
    return result;
  }
  const double lever_arm = std::max(1.0, std::sqrt(squared_range_sum / queries.size()));
  if (!std::isfinite(lever_arm)) {
    result.failure = RegistrationFailure::NumericalFailure;
    return result;
  }

  auto candidate = *predicted;
  std::vector<std::optional<Plane>> fixed_planes(fixed_associations ? queries.size() : 0);
  bool converged = false;
  for (size_t iteration = 0; iteration < config_.max_iterations; ++iteration) {
    result.iterations = iteration + 1;
    const auto system = linearize(queries, candidate, map, config_, lever_arm,
                                  adaptive_neighborhoods,
                                  fixed_associations ? &fixed_planes : nullptr, iteration == 0);
    Eigen::SelfAdjointEigenSolver<Matrix6> eigen;
    if (!inspect(system, queries.size(), config_, result, eigen)) return result;
    // The rank test above is performed without a prior or damping term. An IMU
    // prediction must not turn an unobservable plane into six measured axes.
    const double normalization = config_.balance_reference_regions
        ? system.total_weight : double(system.count);
    const Vector6 mean_gradient = system.gradient / normalization;
    const Vector6 step = -eigen.eigenvectors() *
        (eigen.eigenvectors().transpose() * mean_gradient).cwiseQuotient(eigen.eigenvalues());
    if (!step.allFinite()) {
      result.failure = RegistrationFailure::NumericalFailure;
      return result;
    }
    const Eigen::Vector3d angular_step = step.head<3>() / lever_arm;
    const Eigen::Vector3d translation_step = step.tail<3>();
    const double angle = angular_step.norm();
    result.last_rotation_step_rad = angle;
    result.last_translation_step_m = translation_step.norm();
    if (angle > config_.max_rotation_correction_rad ||
        result.last_translation_step_m > config_.max_translation_correction_m) {
      result.failure = RegistrationFailure::ExcessiveCorrection;
      return result;
    }
    if (angle > 0.0) {
      candidate.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(angle, angular_step / angle)) *
          candidate.rotation;
      candidate.rotation.normalize();
    }
    candidate.translation += translation_step;
    if (!candidate.translation.allFinite()) {
      result.failure = RegistrationFailure::NumericalFailure;
      return result;
    }
    if ((candidate.translation - predicted->translation).norm() > config_.max_translation_correction_m ||
        candidate.rotation.angularDistance(predicted->rotation) > config_.max_rotation_correction_rad) {
      result.failure = RegistrationFailure::ExcessiveCorrection;
      return result;
    }
    if (result.last_translation_step_m <= config_.convergence_translation_m &&
        angle <= config_.convergence_rotation_rad) {
      converged = true;
      break;
    }
  }
  if (!converged) {
    result.failure = RegistrationFailure::DidNotConverge;
    return result;
  }
  // Validate at the resulting pose, with freshly associated neighbors.
  const auto final_system = linearize(queries, candidate, map, config_, lever_arm,
                                      adaptive_neighborhoods);
  Eigen::SelfAdjointEigenSolver<Matrix6> final_eigen;
  if (!inspect(final_system, queries.size(), config_, result, final_eigen)) return result;
  if (!std::isfinite(result.rmse_m) || result.rmse_m > config_.max_rmse_m) {
    result.failure = RegistrationFailure::ExcessiveResidual;
    return result;
  }
  result.pose = pose_of(candidate, initial);
  result.accepted = true;
  return result;
}

}  // namespace atlas::slam
