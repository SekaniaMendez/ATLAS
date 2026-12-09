#pragma once

#include <atlas/slam/StructuralReference.hpp>
#include "StructuralRevisitMatcher.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <span>
#include <utility>
#include <vector>

namespace atlas::slam {

/// Maps local odometry into the displayed/exported map at each scan time.
/// A matcher supplies raw revisit -> raw reference. A new correction leaves
/// the reference and every preceding accepted closure fixed, and persists for
/// subsequent scans until another independent closure is accepted.
class LiveMapCorrection {
 public:
  [[nodiscard]] bool empty() const { return intervals_.empty(); }

  /// Target map-from-odometry transform at the revisit. Earlier closures may
  /// already have corrected motion that this particular anchor cannot measure.
  [[nodiscard]] Eigen::Isometry3d revisit_target(const StructuralRevisitMatch& match,
                                                  const PoseEstimate& observation) const {
    const auto anchor = at(match.anchor_timestamp_ns);
    const auto observed = motion_pose(observation);
    const auto fitted = motion_pose(match.corrected_pose);
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.linear() = anchor.linear() * (fitted.rotation * observed.rotation.conjugate()).toRotationMatrix();
    Eigen::Vector3d target_position = anchor * fitted.position;
    if (match.observability_rank < 3) {
      const auto current = at(observation.timestamp.nanoseconds);
      const Eigen::Map<const Eigen::Matrix3d> projector(match.translation_projector.data());
      const Eigen::Vector3d current_position = current * observed.position;
      const Eigen::Vector3d delta_in_anchor = anchor.linear().transpose() * (target_position - current_position);
      target_position = current_position + anchor.linear() * projector * delta_in_anchor;
      if (match.observability_rank == 1) {
        const Eigen::Vector3d normal = anchor.linear() * Eigen::Map<const Eigen::Vector3d>(match.plane_normal.data());
        const Eigen::Vector3d normal_now = current.linear() * target.linear().transpose() * normal;
        // The shortest arc aligns the measured normal while preserving the
        // unobservable twist in the current map, including prior corrections.
        target.linear() = Eigen::Quaterniond::FromTwoVectors(normal_now, normal).toRotationMatrix() * current.linear();
      }
    }
    target.translation() = target_position - target.linear() * observed.position;
    return target;
  }

  // Caller checks that both timestamps belong to the same clock and tracking
  // segment. A revisit of an older reference may target an already corrected
  // location, so compose with its map transform, not the latest map transform.
  bool add(uint64_t anchor_ns, uint64_t revisit_ns,
           const Eigen::Isometry3d& raw_revisit_to_raw_anchor,
           const Eigen::Vector3d& raw_revisit_position,
           std::span<const PoseEstimate> trajectory = {}) {
    if (!anchor_ns || revisit_ns <= anchor_ns ||
        (!empty() && revisit_ns <= intervals_.back().end_ns) ||
        !raw_revisit_position.allFinite() || !raw_revisit_to_raw_anchor.matrix().allFinite() ||
        !raw_revisit_to_raw_anchor.linear().isUnitary(1e-8) ||
        raw_revisit_to_raw_anchor.linear().determinant() <= 0 ||
        !raw_revisit_to_raw_anchor.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1), 1e-10))
      return false;

    const uint64_t begin = empty() ? anchor_ns : std::max(anchor_ns, intervals_.back().end_ns);
    const Eigen::Isometry3d from = at(begin);
    const Eigen::Isometry3d to = at(anchor_ns) * raw_revisit_to_raw_anchor;
    const Eigen::Vector3d start_position = from * raw_revisit_position;
    const Eigen::Vector3d end_position = to * raw_revisit_position;
    if (!to.matrix().allFinite() || !start_position.allFinite() || !end_position.allFinite() ||
        (from.matrix() - to.matrix()).cwiseAbs().maxCoeff() <= 1e-12) return false;
    Interval interval{begin, revisit_ns, to, Eigen::Quaterniond(from.linear()),
                      Eigen::Quaterniond(to.linear()), raw_revisit_position, start_position, end_position, {}};
    if (!trajectory.empty() && !measure_progress(interval, trajectory)) return false;
    intervals_.push_back(std::move(interval));
    return true;
  }

  [[nodiscard]] Eigen::Isometry3d at(uint64_t timestamp_ns) const {
    if (empty() || timestamp_ns <= intervals_.front().begin_ns) return Eigen::Isometry3d::Identity();
    if (timestamp_ns >= intervals_.back().end_ns) return intervals_.back().end_transform;
    const auto interval = std::lower_bound(intervals_.begin(), intervals_.end(), timestamp_ns,
        [](const Interval& item, uint64_t time) { return item.end_ns < time; });
    if (timestamp_ns == interval->end_ns) return interval->end_transform;
    if (timestamp_ns <= interval->begin_ns) return std::prev(interval)->end_transform;

    const double fraction = interval->fraction(timestamp_ns);
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = interval->start_rotation.slerp(fraction, interval->end_rotation).toRotationMatrix();
    // Interpolate the sensor position at the revisit. Interpolating the matrix
    // translation directly would swing the map around an arbitrary world origin.
    const Eigen::Vector3d pivot = interval->pivot_start + fraction * (interval->pivot_end - interval->pivot_start);
    transform.translation() = pivot - transform.linear() * interval->pivot;
    return transform;
  }

  [[nodiscard]] MapPoint apply(MapPoint point) const {
    if (empty() || point.observation_timestamp_ns <= intervals_.front().begin_ns) return point;
    apply_point(at(point.observation_timestamp_ns), point);
    return point;
  }

  [[nodiscard]] PoseEstimate apply(PoseEstimate pose) const {
    if (empty() || pose.timestamp.nanoseconds <= intervals_.front().begin_ns) return pose;
    const Eigen::Isometry3d transform = at(pose.timestamp.nanoseconds);
    const Eigen::Vector3d p = transform * Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m);
    const Eigen::Quaterniond q = (Eigen::Quaterniond(transform.linear()) *
                                  Eigen::Quaterniond(pose.qw, pose.qx, pose.qy, pose.qz)).normalized();
    pose.x_m = p.x(); pose.y_m = p.y(); pose.z_m = p.z();
    pose.qx = q.x(); pose.qy = q.y(); pose.qz = q.z(); pose.qw = q.w();
    return pose;
  }

  /// A saved/revisited marker uses its original capture time. A provisional
  /// marker uses the observation time. Status timestamps still describe events.
  [[nodiscard]] StructuralReferenceStatus apply(StructuralReferenceStatus status, uint64_t anchor_ns) const {
    if (!empty() && anchor_ns > intervals_.front().begin_ns)
      apply_frame(at(anchor_ns), status.origin, status.axes);
    if (!empty() && status.guidance_target && status.guidance_target_timestamp_ns > intervals_.front().begin_ns) {
      Eigen::Map<Eigen::Vector3d> target(status.guidance_target->data());
      target = (at(status.guidance_target_timestamp_ns) * target).eval();
    }
    return status;
  }

  [[nodiscard]] StructuralReferenceRecord apply(StructuralReferenceRecord record) const {
    if (empty()) return record;
    const auto capture_ns = record.capture_pose.timestamp.nanoseconds;
    const Eigen::Isometry3d transform = at(capture_ns);
    apply_frame(transform, record.origin, record.axes);
    Eigen::Map<Eigen::Vector3d> normal(record.wall_normal.data());
    normal = (transform.linear() * normal).eval();
    record.wall_offset_m -= normal.dot(transform.translation());
    record.capture_pose = apply(record.capture_pose);
    const auto support_transform = at(record.support_updated_timestamp_ns ? record.support_updated_timestamp_ns : capture_ns);
    for (auto& plane : record.planes) {
      Eigen::Map<Eigen::Vector3d> center(plane.center.data()), n(plane.normal.data());
      center = (support_transform * center).eval();
      n = (support_transform.linear() * n).eval();
      plane.offset_m -= n.dot(support_transform.translation());
    }
    for (auto& point : record.points) {
      // Older/synthetic references may omit individual sample timestamps.
      if (point.observation_timestamp_ns) point = apply(point);
      else apply_point(support_transform, point);
    }
    return record;
  }

 private:
  struct Progress {
    uint64_t time_ns;
    double distance;
  };
  struct Interval {
    uint64_t begin_ns, end_ns;
    Eigen::Isometry3d end_transform;
    Eigen::Quaterniond start_rotation, end_rotation;
    Eigen::Vector3d pivot, pivot_start, pivot_end;
    // Intervals do not overlap. Each accepted scan contributes at most one
    // interior entry over the whole session; no traversal of history at draw time.
    std::vector<Progress> progress;
    double fraction(uint64_t time) const {
      if (progress.empty()) return double(time - begin_ns) / double(end_ns - begin_ns);
      const auto next = std::lower_bound(progress.begin(), progress.end(), time,
          [](const Progress& p, uint64_t stamp) { return p.time_ns < stamp; });
      if (next == progress.begin()) return 0.;
      if (next == progress.end()) return 1.;
      const auto& previous = *std::prev(next);
      const double part = double(time - previous.time_ns) / double(next->time_ns - previous.time_ns);
      return (previous.distance + part * (next->distance - previous.distance)) / progress.back().distance;
    }
  };
  struct MotionPose { Eigen::Vector3d position; Eigen::Quaterniond rotation; };
  static MotionPose motion_pose(const PoseEstimate& p) {
    return {{p.x_m, p.y_m, p.z_m}, Eigen::Quaterniond(p.qw, p.qx, p.qy, p.qz).normalized()};
  }
  // Angular travel is measured on a nominal 0.5 m lever arm. Accumulate from
  // the last resolved pose so a stationary hand oscillating a few millimetres
  // does not outweigh a real walk just because it waited longer.
  static bool measure_progress(Interval& interval, std::span<const PoseEstimate> trajectory) {
    const auto before = [](const PoseEstimate& p, uint64_t t) { return p.timestamp.nanoseconds < t; };
    const auto first = std::lower_bound(trajectory.begin(), trajectory.end(), interval.begin_ns, before);
    if (first == trajectory.end() || interval.begin_ns < trajectory.front().timestamp.nanoseconds) return false;
    const auto last = std::lower_bound(first, trajectory.end(), interval.end_ns, before);
    const auto same_segment = [&](const PoseEstimate& p) {
      return p.segment_id == first->segment_id && p.timestamp.source == first->timestamp.source;
    };
    if (first->timestamp.nanoseconds != interval.begin_ns && !same_segment(*std::prev(first))) return false;
    if (last != trajectory.end() && !same_segment(*last)) return false;
    const auto at_stamp = [&](auto upper, uint64_t time) -> MotionPose {
      if (upper == trajectory.end()) return motion_pose(trajectory.back());
      if (upper->timestamp.nanoseconds == time) return motion_pose(*upper);
      const auto& lower = *std::prev(upper);
      const double f = double(time - lower.timestamp.nanoseconds) /
                       double(upper->timestamp.nanoseconds - lower.timestamp.nanoseconds);
      const auto left = motion_pose(lower), right = motion_pose(*upper);
      return {left.position + f * (right.position - left.position), left.rotation.slerp(f, right.rotation)};
    };
    MotionPose resolved = at_stamp(first, interval.begin_ns);
    if (!resolved.position.allFinite() || !resolved.rotation.coeffs().allFinite() ||
        resolved.rotation.squaredNorm() < .99) return false;
    interval.progress.push_back({interval.begin_ns, 0.});
    const auto add_pose = [&](uint64_t time, const MotionPose& sample) {
      if (time <= interval.progress.back().time_ns || !sample.rotation.coeffs().allFinite() ||
          sample.rotation.squaredNorm() < .99) return false;
      const double motion = (sample.position - resolved.position).norm() +
                            .5 * sample.rotation.angularDistance(resolved.rotation);
      if (!std::isfinite(motion)) return false;
      double distance = interval.progress.back().distance;
      if (motion >= .02) {
        distance += motion;
        resolved = sample;
      } else if (interval.progress.size() > 1 && interval.progress[interval.progress.size()-2].distance == distance) {
        // Keep the beginning and end of a pause, however many scans it spans.
        interval.progress.back().time_ns = time;
        return true;
      }
      interval.progress.push_back({time, distance});
      return true;
    };
    for (auto it = first; it != last; ++it) {
      if (it->timestamp.nanoseconds == interval.begin_ns) continue;
      if (!same_segment(*it) || !add_pose(it->timestamp.nanoseconds, motion_pose(*it))) return false;
    }
    auto end = at_stamp(last, interval.end_ns);
    // An observed scan may still be waiting to enter the trajectory.
    end.position = interval.pivot;
    return add_pose(interval.end_ns, end) && interval.progress.back().distance > 0;
  }
  static void apply_point(const Eigen::Isometry3d& transform, MapPoint& point) {
    const Eigen::Vector3d p = transform * Eigen::Vector3d(point.x_m, point.y_m, point.z_m);
    point.x_m = p.x(); point.y_m = p.y(); point.z_m = p.z();
  }
  static void apply_frame(const Eigen::Isometry3d& transform, std::array<double,3>& origin,
                          std::array<double,9>& axes) {
    Eigen::Map<Eigen::Vector3d> p(origin.data());
    Eigen::Map<Eigen::Matrix<double,3,3,Eigen::ColMajor>> basis(axes.data());
    p = (transform * p).eval();
    basis = (transform.linear() * basis).eval();
  }
  std::vector<Interval> intervals_;
};

}  // namespace atlas::slam
