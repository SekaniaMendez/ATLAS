#include "RegistrationChangeFilter.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace atlas::slam {
namespace {
using Vector = Eigen::Vector3d;
Vector xyz(const MapPoint& point) { return {point.x_m, point.y_m, point.z_m}; }
bool positive(double value) { return std::isfinite(value) && value > 0.0; }

// A query must lie inside the measured segment's longitudinal span. Merely
// being in the voxel, or near a segment endpoint beyond that span, is not proof.
double squared_ray_distance(const Vector& point, const Vector& begin, const Vector& end) {
  const Vector delta = end - begin;
  const double length2 = delta.squaredNorm();
  if (!(length2 > 1e-12)) return std::numeric_limits<double>::infinity();
  const double fraction = delta.dot(point - begin) / length2;
  if (fraction < 0.0 || fraction > 1.0) return std::numeric_limits<double>::infinity();
  return (point - begin - fraction * delta).squaredNorm();
}

template <typename Visit>
void trace(const RayObservation& ray, const SparseVoxelMap& grid,
           const RegistrationChangeFilterConfig& config, Visit visit) {
  const Vector origin = xyz(ray.origin), endpoint = xyz(ray.point);
  if (!origin.allFinite() || !endpoint.allFinite()) return;
  const Vector delta = endpoint - origin;
  const double length = delta.norm();
  if (!positive(length) || length > config.maximum_ray_length_m) return;
  const double stop = length - config.surface_margin_m;
  if (stop <= config.origin_margin_m) return;
  const Vector direction = delta / length;
  const Vector start = origin + config.origin_margin_m * direction;
  const auto start_key = grid.voxel_key_for({start.x(), start.y(), start.z()});
  if (!start_key) return;
  std::array<int64_t, 3> cell{start_key->x, start_key->y, start_key->z};
  Vector next, step_distance;
  std::array<int, 3> step;
  const double size = config.cell_size_m;
  for (size_t axis = 0; axis < 3; ++axis) {
    step[axis] = direction[axis] > 0 ? 1 : -1;
    if (std::abs(direction[axis]) < 1e-12) {
      next[axis] = step_distance[axis] = std::numeric_limits<double>::infinity();
    } else {
      next[axis] = ((cell[axis] + (step[axis] > 0 ? 1 : 0)) * size - origin[axis]) /
                   direction[axis];
      step_distance[axis] = size / std::abs(direction[axis]);
    }
  }
  double distance = config.origin_margin_m;
  for (size_t n = 0; n < config.maximum_steps_per_ray && distance < stop; ++n) {
    const double boundary = next.minCoeff();
    const double end = std::min(boundary, stop);
    if (end > distance + 1e-9) {
      const VoxelKey key{static_cast<int32_t>(cell[0]), static_cast<int32_t>(cell[1]),
                         static_cast<int32_t>(cell[2])};
      visit(key, origin + distance * direction, origin + end * direction);
    }
    distance = boundary;
    // Crossing an edge/corner does not traverse the adjacent side cells.
    for (size_t axis = 0; axis < 3; ++axis) {
      if (next[axis] > boundary + 1e-12) continue;
      cell[axis] += step[axis];
      if (cell[axis] < INT32_MIN || cell[axis] > INT32_MAX) return;
      next[axis] += step_distance[axis];
    }
  }
}
}  // namespace

RegistrationChangeFilter::RegistrationChangeFilter(RegistrationChangeFilterConfig config)
    : config_(config), grid_({.voxel_size_m = config.cell_size_m, .max_samples_per_voxel = 1}) {
  if (!positive(config.cell_size_m) || !positive(config.ray_tolerance_m) ||
      config.ray_tolerance_m > config.cell_size_m * 0.5 ||
      !positive(config.surface_margin_m) || config.surface_margin_m < config.cell_size_m ||
      !positive(config.origin_margin_m) || !positive(config.maximum_ray_length_m) ||
      config.maximum_ray_length_m <= config.surface_margin_m + config.origin_margin_m ||
      !config.evidence_lifetime_ns || !config.maximum_cells ||
      !config.maximum_rays_per_scan || !config.maximum_steps_per_ray)
    throw std::invalid_argument("Invalid registration change filter configuration");
}

void RegistrationChangeFilter::reset() {
  cells_.clear();
  recency_.clear();
  last_update_ns_ = 0;
  has_update_ = false;
  ray_phase_ = 0;
}

RegistrationChangeFilterStats RegistrationChangeFilter::stats() const {
  auto result = stats_;
  result.evidence_cells = cells_.size();
  return result;
}

void RegistrationChangeFilter::observe(uint64_t timestamp, std::span<const RayObservation> rays,
                                      bool reliable_pose) {
  if (!config_.enabled) return;
  if (!reliable_pose) { ++stats_.skipped_scans; return; }
  if (has_update_ && timestamp <= last_update_ns_)
    throw std::invalid_argument("Registration change evidence needs increasing accepted timestamps");
  while (!recency_.empty()) {
    const auto oldest = cells_.find(recency_.front());
    if (timestamp - oldest->second.last_seen_ns <= config_.evidence_lifetime_ns) break;
    cells_.erase(oldest);
    recency_.pop_front();
  }
  const size_t count = std::min(rays.size(), config_.maximum_rays_per_scan);
  for (size_t i = 0; i < count; ++i) {
    const size_t index = (static_cast<size_t>(static_cast<long double>(i) * rays.size() / count) +
                          ray_phase_) % rays.size();
    trace(rays[index], grid_, config_, [&](const VoxelKey& key, const Vector& begin, const Vector& end) {
      auto it = cells_.find(key);
      if (it == cells_.end()) {
        if (cells_.size() >= config_.maximum_cells) {
          ++stats_.capacity_skipped_cells;
          return; // Reaching the budget reduces evidence, never stops capture.
        }
        it = cells_.emplace(key, Cell{}).first;
        try { recency_.push_back(key); }
        catch (...) { cells_.erase(it); throw; }
        it->second.recency = std::prev(recency_.end());
      }
      auto& cell = it->second;
      const Vector center = xyz(grid_.voxel_center(key));
      const Vector local_begin = begin - center, local_end = end - center;
      size_t slot = cell.next;
      if (cell.last_seen_ns == timestamp && cell.passes[(cell.next + 3) % 4].valid) {
        slot = (cell.next + 3) % 4;
        const auto& existing = cell.passes[slot];
        const Vector old_begin(existing.begin[0], existing.begin[1], existing.begin[2]);
        const Vector old_end(existing.end[0], existing.end[1], existing.end[2]);
        // Keep the most central ray from this scan. Dense packet samples must
        // never masquerade as confirmations from distinct accepted scans.
        if (squared_ray_distance(Vector::Zero(), old_begin, old_end) <=
            squared_ray_distance(Vector::Zero(), local_begin, local_end)) return;
      } else {
        cell.next = (cell.next + 1) % cell.passes.size();
      }
      auto& pass = cell.passes[slot];
      for (size_t axis = 0; axis < 3; ++axis) {
        pass.begin[axis] = static_cast<float>(local_begin[axis]);
        pass.end[axis] = static_cast<float>(local_end[axis]);
      }
      pass.timestamp_ns = timestamp;
      pass.valid = true;
      if (cell.last_seen_ns != timestamp)
        recency_.splice(recency_.end(), recency_, cell.recency);
      cell.last_seen_ns = timestamp;
    });
  }
  if (!rays.empty()) ray_phase_ = (ray_phase_ + 1) % rays.size();
  last_update_ns_ = timestamp;
  has_update_ = true;
  ++stats_.reliable_scans;
}

RegistrationChangeSelection RegistrationChangeFilter::select(
    std::span<const sensors::LidarPoint> points, const PoseEstimate& predicted,
    bool reliable_prediction) const {
  RegistrationChangeSelection result;
  result.points.reserve(points.size());
  result.kept_indices.reserve(points.size());
  Eigen::Quaterniond rotation(predicted.qw, predicted.qx, predicted.qy, predicted.qz);
  const Vector translation(predicted.x_m, predicted.y_m, predicted.z_m);
  const bool usable = config_.enabled && reliable_prediction && has_update_ &&
      predicted.timestamp.nanoseconds > last_update_ns_ &&
      predicted.timestamp.nanoseconds - last_update_ns_ <= config_.evidence_lifetime_ns &&
      translation.allFinite() && rotation.coeffs().allFinite() &&
      rotation.squaredNorm() > 1e-12;
  if (usable) rotation.normalize();
  const double tolerance2 = config_.ray_tolerance_m * config_.ray_tolerance_m;
  for (size_t index = 0; index < points.size(); ++index) {
    const auto& point = points[index];
    bool changed = false;
    if (usable) {
      const Vector world = rotation * Vector(point.x_m, point.y_m, point.z_m) + translation;
      if (const auto key = grid_.voxel_key_for({world.x(), world.y(), world.z()})) {
        if (const auto cell = cells_.find(*key); cell != cells_.end()) {
          const Vector local = world - xyz(grid_.voxel_center(*key));
          size_t independent_passes = 0;
          for (const auto& pass : cell->second.passes) {
            if (!pass.valid || predicted.timestamp.nanoseconds <= pass.timestamp_ns ||
                predicted.timestamp.nanoseconds - pass.timestamp_ns > config_.evidence_lifetime_ns)
              continue;
            const Vector begin(pass.begin[0], pass.begin[1], pass.begin[2]);
            const Vector end(pass.end[0], pass.end[1], pass.end[2]);
            if (squared_ray_distance(local, begin, end) <= tolerance2 && ++independent_passes >= 2) {
              changed = true;
              break;
            }
          }
        }
      }
    }
    if (changed) ++result.excluded_points;
    else {
      result.points.push_back(point);
      result.kept_indices.push_back(index);
    }
  }
  return result;
}

}  // namespace atlas::slam
