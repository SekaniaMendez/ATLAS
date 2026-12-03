#include "TemporalCanvas.hpp"
#include "MapGrowthBudget.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace atlas::slam {
namespace {
using Keys = std::unordered_set<VoxelKey, VoxelKeyHash>;
using Vec = std::array<double, 3>;
Vec xyz(const MapPoint& p) { return {p.x_m, p.y_m, p.z_m}; }
bool positive(double x) { return std::isfinite(x) && x > 0; }

// Chromaticity ignores uniform exposure changes. Dark/neutral colors provide
// no useful hue evidence; shadows alone must not block geometric confirmation.
bool usable_color(const MapPoint& p) {
  const auto [lo, hi] = std::minmax_element(p.rgb.begin(), p.rgb.end());
  return p.has_color && p.color_timestamp_ns && *hi >= 40 && *hi < 250 &&
         double(*hi - *lo) / *hi >= 0.20;
}
double color_difference(const MapPoint& a, const MapPoint& b) {
  const double sa = a.rgb[0] + a.rgb[1] + a.rgb[2];
  const double sb = b.rgb[0] + b.rgb[1] + b.rgb[2];
  double d = 0;
  for (size_t i = 0; i < 3; ++i) d += std::pow(a.rgb[i] / sa - b.rgb[i] / sb, 2);
  return std::sqrt(d);
}

template <typename Visit>
void matching_cells(const VoxelKey& key, const SparseVoxelMap& canvas,
                    const SparseVoxelMap& matching, Visit visit) {
  const auto bounds = canvas.voxel_bounds(key);
  const auto first = matching.voxel_key_for({.x_m = bounds.min_x_m, .y_m = bounds.min_y_m,
                                            .z_m = bounds.min_z_m});
  const auto last = matching.voxel_key_for({.x_m = std::nextafter(bounds.max_x_m, bounds.min_x_m),
      .y_m = std::nextafter(bounds.max_y_m, bounds.min_y_m),
      .z_m = std::nextafter(bounds.max_z_m, bounds.min_z_m)});
  if (!first || !last) return;
  for (int64_t z = first->z; z <= last->z; ++z)
    for (int64_t y = first->y; y <= last->y; ++y)
      for (int64_t x = first->x; x <= last->x; ++x)
        visit(VoxelKey{static_cast<int32_t>(x), static_cast<int32_t>(y), static_cast<int32_t>(z)});
}

// Bounded voxel traversal, including negative coordinates. No space behind a
// return is visited. Hitting the work budget yields less evidence, never a clear.
template <typename Visit>
void trace(const RayObservation& ray, const SparseVoxelMap& grid,
           const TemporalCanvasConfig& config, Visit visit) {
  const auto origin = xyz(ray.origin), end = xyz(ray.point);
  Vec direction;
  double length2 = 0;
  for (size_t axis = 0; axis < 3; ++axis) {
    direction[axis] = end[axis] - origin[axis];
    length2 += direction[axis] * direction[axis];
  }
  const double length = std::sqrt(length2);
  if (!positive(length) || length > config.maximum_ray_length_m) return;
  const double stop = length - config.surface_margin_m;
  if (stop <= config.origin_margin_m) return;
  for (auto& value : direction) value /= length;
  MapPoint start{.x_m = origin[0] + direction[0] * config.origin_margin_m,
                 .y_m = origin[1] + direction[1] * config.origin_margin_m,
                 .z_m = origin[2] + direction[2] * config.origin_margin_m};
  const auto start_key = grid.voxel_key_for(start);
  if (!start_key) return;
  std::array<int64_t, 3> cell{start_key->x, start_key->y, start_key->z};
  Vec next, delta;
  std::array<int, 3> step;
  const double size = grid.config().voxel_size_m;
  for (size_t a = 0; a < 3; ++a) {
    step[a] = direction[a] > 0 ? 1 : -1;
    if (std::abs(direction[a]) < 1e-12) {
      next[a] = delta[a] = std::numeric_limits<double>::infinity();
    } else {
      const double boundary = (cell[a] + (step[a] > 0 ? 1 : 0)) * size;
      next[a] = (boundary - origin[a]) / direction[a];
      delta[a] = size / std::abs(direction[a]);
    }
  }
  double distance = config.origin_margin_m;
  for (size_t n = 0; n < config.maximum_steps_per_ray && distance < stop; ++n) {
    const double boundary = *std::min_element(next.begin(), next.end());
    if (boundary > distance + 1e-12)
      visit(VoxelKey{static_cast<int32_t>(cell[0]), static_cast<int32_t>(cell[1]),
                     static_cast<int32_t>(cell[2])}, origin, direction, stop);
    distance = boundary;
    // Crossing an edge/corner must not visit zero-length side cells: touching a
    // boundary is not evidence that the neighboring cell is free.
    for (size_t axis = 0; axis < 3; ++axis) {
      if (next[axis] > boundary + 1e-12) continue;
      cell[axis] += step[axis];
      if (cell[axis] < INT32_MIN || cell[axis] > INT32_MAX) return;
      next[axis] += delta[axis];
    }
  }
}
}  // namespace

TemporalCanvas::TemporalCanvas(TemporalCanvasConfig config, size_t canvas_block_limit,
                                size_t matching_block_limit, size_t canvas_byte_limit,
                                size_t matching_byte_limit)
    : config_(config), canvas_block_limit_(canvas_block_limit), matching_block_limit_(matching_block_limit),
      canvas_byte_limit_(canvas_byte_limit), matching_byte_limit_(matching_byte_limit) {
  if (config.confirmation_scans < 2 || config.clearing_scans < 2 ||
      !config.evidence_window_ns || !config.candidate_lifetime_ns || !config.maximum_cells ||
      !config.maximum_rays_per_scan || !config.maximum_steps_per_ray ||
      !positive(config.maximum_ray_length_m) || !positive(config.ray_tolerance_m) ||
      !positive(config.surface_margin_m) || !positive(config.origin_margin_m) ||
      config.maximum_ray_length_m <= config.surface_margin_m + config.origin_margin_m ||
      !positive(config.maximum_pose_rmse_m) || !positive(config.maximum_pose_condition_number) ||
      !canvas_block_limit || !matching_block_limit || !canvas_byte_limit || !matching_byte_limit ||
      !positive(config.color_difference_threshold) || config.color_confirmation_images < 2)
    throw std::invalid_argument("Invalid temporal canvas configuration");
}

void TemporalCanvas::remove_support(const VoxelKey& key, SparseVoxelMap& canvas, SparseVoxelMap& matching) {
  (void)canvas.erase(key);
  // Grids have different resolutions. Remove only samples supported by this fine
  // canvas cell, preserving background samples sharing the coarse matching cell.
  // The cell may straddle matching boundaries when resolutions are not multiples.
  matching_cells(key, canvas, matching, [&](const VoxelKey& match_key) {
    (void)matching.erase_samples(match_key, [&](const MapPoint& p) { return canvas.voxel_key_for(p) == key; });
  });
}

void TemporalCanvas::forget_evidence_block(const VoxelKey& key) {
  const auto block = SparseVoxelMap::address_for(key).block;
  const auto it = evidence_blocks_.find(block);
  if (it == evidence_blocks_.end() || !it->second)
    throw std::logic_error("Temporal evidence block index inconsistent");
  if (--it->second == 0) evidence_blocks_.erase(it);
}

void TemporalCanvas::forget_candidate(Cell& cell) {
  if (cell.candidate_index == SIZE_MAX) return;
  const auto index = cell.candidate_index;
  if (index >= candidates_.size() || &candidates_[index]->second != &cell)
    throw std::logic_error("Temporal candidate index inconsistent");
  candidates_[index] = candidates_.back();
  candidates_[index]->second.candidate_index = index;
  candidates_.pop_back();
  cell.candidate_index = SIZE_MAX;
}

void TemporalCanvas::reset_after_tracking_gap(SparseVoxelMap& canvas, SparseVoxelMap& matching) {
  size_t stable = 0;
  for (auto it = cells_.begin(); it != cells_.end();) {
    auto& cell = it->second;
    if (!cell.stable) {
      // A provisional seed may share its coarse voxel with stable support.
      // Remove only samples belonging to this fine cell, never that whole voxel.
      remove_support(it->first, canvas, matching);
      forget_evidence_block(it->first);
      forget_candidate(cell);
      it = cells_.erase(it);
      continue;
    }
    cell.first_seen_ns = cell.last_seen_ns = cell.first_free_ns = 0;
    cell.observations = cell.contradictions = 0;
    cell.reference_only = false;
    cell.color_hold = false;
    cell.consistent_colors = 0;
    cell.last_color_ns = 0;
    ++stable;
    ++it;
  }
  stats_.stable_cells = stable;
  stats_.candidate_cells = 0;
  stats_.provisional_matching_cells = 0;
  stats_.capacity_deferred_last_scan = 0;
  // Keep last_update_ns_/has_update_: recovery is not a new sensor clock epoch.
}

bool TemporalCanvas::observe_cell(Cell& cell, const MapPoint& point, uint64_t timestamp, bool inserted) const {
  bool conflict = false;
  if (inserted || cell.reference_only) {
    cell.point = point; cell.first_seen_ns = timestamp;
    cell.reference_only = false;
    cell.color_hold = false; cell.consistent_colors = 0; cell.last_color_ns = 0;
  }
  if (!cell.stable && cell.observations &&
      timestamp - cell.first_seen_ns > config_.evidence_window_ns) {
    cell.observations = 0; cell.first_seen_ns = timestamp; cell.point = point;
    cell.color_hold = false; cell.consistent_colors = 0; cell.last_color_ns = 0;
  }
  if (!cell.stable && usable_color(point) && point.color_timestamp_ns > cell.last_color_ns) {
    if (usable_color(cell.point) &&
        color_difference(cell.point, point) > config_.color_difference_threshold) {
      cell.observations = 0; cell.first_seen_ns = timestamp; cell.point = point;
      cell.color_hold = true; cell.consistent_colors = 1;
      conflict = true;
    } else {
      if (!cell.point.has_color) {
        // Keep a measured RGB/XYZ pair rather than painting an older return.
        cell.point = point; cell.observations = 0; cell.first_seen_ns = timestamp;
      }
      if (cell.consistent_colors < config_.color_confirmation_images) ++cell.consistent_colors;
    }
    cell.last_color_ns = point.color_timestamp_ns;
  }
  cell.last_seen_ns = timestamp;
  cell.contradictions = 0;
  if (cell.observations < config_.confirmation_scans) ++cell.observations;
  return conflict;
}

bool TemporalCanvas::ready_to_promote(const Cell& cell) const {
  return !cell.stable && cell.observations >= config_.confirmation_scans &&
      (!cell.color_hold || cell.consistent_colors >= config_.color_confirmation_images);
}

void TemporalCanvas::update(uint64_t timestamp, std::span<const RayObservation> observations,
                            bool reliable_pose, SparseVoxelMap& canvas, SparseVoxelMap& matching) {
  stats_.capacity_deferred_last_scan = 0;
  if (!reliable_pose) { ++stats_.skipped_scans; return; }
  if (has_update_ && timestamp <= last_update_ns_)
    throw std::invalid_argument("Temporal canvas requires increasing scan timestamps");
  if (canvas.config().voxel_size_m > matching.config().voxel_size_m)
    throw std::invalid_argument("Temporal canvas resolution must not exceed matching voxel size");
  // All measured endpoints protect visibility, even when their admission may
  // later be deferred by the candidate budget. Expire old evidence first.
  const auto admitted_key = [&](const RayObservation& ray) -> std::optional<VoxelKey> {
    if (!ray.admit_endpoint || !canvas.voxel_key_for(ray.origin) ||
        (canvas.config().bounds && !canvas.config().bounds->contains(ray.point))) return std::nullopt;
    return canvas.voxel_key_for(ray.point);
  };
  Keys observed;
  observed.reserve(observations.size());
  for (const auto& ray : observations)
    if (const auto key = admitted_key(ray)) observed.insert(*key);
  MapGrowthBudget canvas_budget(canvas, canvas_block_limit_, canvas_byte_limit_);
  MapGrowthBudget matching_budget(matching, matching_block_limit_, matching_byte_limit_);
  if (!canvas_budget.fits_worst_case(observed.size()) || !matching_budget.fits_worst_case(observed.size())) {
    // Near a limit, charge only promotions this scan will actually make, at
    // their retained sample position. Respect duplicate returns and color holds.
    Keys pending = observed;
    for (const auto& ray : observations) {
      const auto key = admitted_key(ray);
      if (!key || !pending.erase(*key)) continue;
      const auto it = cells_.find(*key);
      if (it == cells_.end() || it->second.stable) continue;
      Cell projected = it->second;
      observe_cell(projected, ray.point, timestamp, false);
      if (!ready_to_promote(projected)) continue;
      canvas_budget.include(*key);
      if (!matching.config().bounds || matching.config().bounds->contains(projected.point)) {
        if (const auto match_key = matching.voxel_key_for(projected.point)) matching_budget.include(*match_key);
      }
    }
    if (!canvas_budget.fits()) throw std::length_error(canvas_budget.failure("Temporal canvas"));
    if (!matching_budget.fits()) throw std::length_error(matching_budget.failure("Matching"));
  }

  Keys free;
  const size_t rays = std::min(observations.size(), config_.maximum_rays_per_scan);
  free.reserve(std::min(cells_.size(), rays));
  for (size_t i = 0; i < rays; ++i) {
    // Rotate the bounded selection so a stationary scan pattern does not leave
    // the same cells permanently untested between selected rays.
    const auto index = (static_cast<size_t>(static_cast<long double>(i) * observations.size() / rays) +
                        ray_phase_) % observations.size();
    BlockKey last_block{};
    bool block_cached = false, block_has_evidence = false;
    trace(observations[index], canvas, config_, [&](const VoxelKey& key, const Vec& origin,
                                                   const Vec& direction, double stop) {
      // DDA still visits exactly the same fine cells. Most traversed blocks
      // are empty: one coarse lookup per crossing avoids eight fine-cell hash
      // misses along an axis without skipping any measured visibility test.
      const auto block = SparseVoxelMap::address_for(key).block;
      if (!block_cached || block != last_block) {
        last_block = block;
        block_cached = true;
        block_has_evidence = evidence_blocks_.contains(block);
      }
      if (!block_has_evidence) return;
      const auto found = cells_.find(key);
      if (found == cells_.end() || observed.contains(key) || free.contains(key)) return;
      const auto point = xyz(found->second.point);
      double along = 0, norm2 = 0;
      for (size_t a = 0; a < 3; ++a) {
        const double d = point[a] - origin[a];
        along += d * direction[a]; norm2 += d * d;
      }
      if (along > config_.origin_margin_m && along < stop &&
          std::max(0.0, norm2 - along * along) <= config_.ray_tolerance_m * config_.ray_tolerance_m)
        free.insert(key);
    });
  }

  size_t stable_count = stats_.stable_cells;
  size_t reference_count = stats_.provisional_matching_cells;
  size_t unconfirmed_count = stats_.candidate_cells + reference_count;
  // Only the cells traversed by a qualifying ray can reach the contradiction
  // threshold. Delete them directly, without visiting every stable map cell.
  // The full free set was collected before any evidence/geometry mutation.
  for (const auto& key : free) {
    const auto it = cells_.find(key);
    auto& cell = it->second;
    if (!cell.contradictions || timestamp - cell.first_free_ns > config_.evidence_window_ns) {
      cell.contradictions = 0; cell.first_free_ns = timestamp;
    }
    ++cell.contradictions;
    if (cell.contradictions < config_.clearing_scans) continue;
    remove_support(key, canvas, matching);
    if (cell.stable) { ++stats_.cleared_cells; --stable_count; }
    else {
      ++stats_.contradicted_candidates;
      --unconfirmed_count;
      reference_count -= cell.reference_only;
    }
    forget_evidence_block(key);
    forget_candidate(cell);
    cells_.erase(it);
  }
  for (size_t index = 0; index < candidates_.size();) {
    auto& entry = *candidates_[index];
    auto& cell = entry.second;
    const bool expired = !cell.reference_only &&
                         timestamp - cell.last_seen_ns > config_.candidate_lifetime_ns &&
                         !observed.contains(entry.first);
    if (expired) {
      bool has_reference = false;
      matching_cells(entry.first, canvas, matching, [&](const VoxelKey& key) {
        if (const auto* voxel = matching.find(key))
          for (const auto& p : voxel->samples)
            has_reference = has_reference || canvas.voxel_key_for(p) == entry.first;
      });
      if (has_reference) {
        // Absence is not free-space evidence. Keep provisional seed support and
        // its visibility history, but never export it as confirmed canvas geometry.
        cell.reference_only = true;
        cell.observations = 0;
        ++stats_.expired_candidates;
        ++reference_count;
        ++index;
        continue;
      }
      remove_support(entry.first, canvas, matching);
      ++stats_.expired_candidates;
      --unconfirmed_count;
      forget_evidence_block(entry.first);
      const auto key = entry.first;
      forget_candidate(cell); // swapped entry at this index is still unvisited
      cells_.erase(key);
    } else ++index;
  }
  for (const auto& ray : observations) {
    const auto key = admitted_key(ray);
    if (!key || !observed.erase(*key)) continue;
    auto it = cells_.find(*key);
    const bool inserted = it == cells_.end();
    if (inserted) {
      // Stable support has its own map budget. Only refuse new evidence when
      // the temporary pool is full; existing candidates can still confirm.
      if (unconfirmed_count >= config_.maximum_cells) {
        ++stats_.capacity_deferred_last_scan;
        continue;
      }
      const auto block = SparseVoxelMap::address_for(*key).block;
      const auto [block_it, block_inserted] = evidence_blocks_.try_emplace(block, 0);
      try {
        it = cells_.try_emplace(*key).first;
        candidates_.push_back(&*it);
      } catch (...) {
        // Preserve index consistency if allocation fails. The normal fatal
        // policy still reports the failure; there is no partial admission.
        if (it != cells_.end()) cells_.erase(it);
        if (block_inserted) evidence_blocks_.erase(block_it);
        throw;
      }
      it->second.candidate_index = candidates_.size() - 1;
      ++block_it->second;
      ++unconfirmed_count;
    }
    auto& cell = it->second;
    if (cell.reference_only) --reference_count;
    if (observe_cell(cell, ray.point, timestamp, inserted)) ++stats_.color_conflicts;
    if (ready_to_promote(cell)) {
      (void)canvas.insert(cell.point);
      (void)matching.insert(cell.point);
      cell.stable = true;
      forget_candidate(cell);
      --unconfirmed_count;
      ++stable_count;
      ++stats_.promoted_cells;
    }
    // Stable geometry is not overwritten by a new foreground return in the same cell.
  }
  stats_.stable_cells = stable_count;
  stats_.provisional_matching_cells = reference_count;
  stats_.candidate_cells = unconfirmed_count - reference_count;
  stats_.capacity_deferred_candidates += stats_.capacity_deferred_last_scan;
  stats_.capacity_limited_scans += stats_.capacity_deferred_last_scan != 0;
  last_update_ns_ = timestamp; has_update_ = true;
  ray_phase_ = observations.empty() ? 0 : (ray_phase_ + 1) % observations.size();
}

}  // namespace atlas::slam
