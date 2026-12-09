#include "StructuralRevisitMatcher.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace atlas::slam;
using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

PoseEstimate sensor_pose(const Vector& center, const Rotation& q, uint64_t time) {
  PoseEstimate pose;
  pose.timestamp = {time, atlas::timesync::ClockSource::Unsynchronized};
  pose.segment_id = 2;
  pose.state = TrackingState::Tracking;
  pose.x_m = center.x(); pose.y_m = center.y(); pose.z_m = center.z();
  pose.qx = q.x(); pose.qy = q.y(); pose.qz = q.z(); pose.qw = q.w();
  return pose;
}

MapPoint point(const Vector& p) { return {p.x(), p.y(), p.z()}; }

void verify_full() {
  const Vector physical_center(105., -80., 13.);
  const Rotation physical_rotation(Eigen::AngleAxisd(.64, Vector::UnitZ()));
  const Vector bias(.14, -.07, .06);
  const Rotation angular_bias(Eigen::AngleAxisd(.05, Vector(1., -1., 2.).normalized()));
  const auto observed_pose = sensor_pose(physical_center + bias, angular_bias * physical_rotation, 60'000'000'000);
  StructuralReferenceRecord reference;
  reference.id = 7; reference.observability_rank = 3;
  reference.capture_pose = sensor_pose(physical_center + Vector(.52, -.30, 0.), Rotation::Identity(), 9'000'000'000);
  std::vector<MapPoint> observations, one_wall;
  for (int i = 0; i < 35; ++i) for (int j = 0; j < 30; ++j) {
    const double u = -2 + i * .11, v = -1 + j * .1;
    const Vector patch[] = {{-2., u, v}, {u, 2., v}, {u, -2. + j * .13, -1.}};
    for (int plane = 0; plane < 3; ++plane) {
      reference.points.push_back(point(physical_center + patch[plane]));
      // Two different LiDAR samplings of the same three surfaces.
      Vector jitter(.015, -.016, .014);
      jitter[plane] = 0.;
      const auto measured = point(physical_center + bias + angular_bias * (patch[plane] + jitter));
      observations.push_back(measured);
      if (plane == 0) one_wall.push_back(measured);
    }
  }
  std::vector<StructuralReferenceRecord> records{reference};
  const auto match = match_structural_revisit(records, observations, observed_pose);
  require(match.has_value(), "previously visited corner rejected");
  require(match->reference_id == reference.id && match->anchor_timestamp_ns == reference.capture_pose.timestamp.nanoseconds,
          "wrong historical anchor");
  const auto& corrected = match->corrected_pose;
  const Vector xyz(corrected.x_m, corrected.y_m, corrected.z_m);
  const Rotation corrected_rotation(corrected.qw, corrected.qx, corrected.qy, corrected.qz);
  require((xyz - physical_center).norm() < .012 && corrected_rotation.angularDistance(physical_rotation) < .008,
          "did not recover the revisit pose about the current sensor");
  require(corrected.timestamp.nanoseconds == observed_pose.timestamp.nanoseconds &&
          corrected.segment_id == observed_pose.segment_id, "lost the original measurement epoch");
  require(!match_structural_revisit(records, one_wall, observed_pose), "single wall authorized a full pose");

  auto sparse_overlap = observations;
  for (size_t i = 0; i < sparse_overlap.size() * 3 / 4; ++i) sparse_overlap[i].x_m += 8.;
  require(!match_structural_revisit(records, sparse_overlap, observed_pose), "weak overlap accepted");

  records.front().support_updated_timestamp_ns = reference.capture_pose.timestamp.nanoseconds + 5'000'000'000;
  const auto upgraded = match_structural_revisit(records, observations, observed_pose);
  require(upgraded && upgraded->anchor_timestamp_ns == records.front().support_updated_timestamp_ns,
          "upgrade used the old partial frame's time instead of its measured support");
  records.front().support_updated_timestamp_ns = observed_pose.timestamp.nanoseconds;
  require(!match_structural_revisit(records, observations, observed_pose), "revisited its own support window");
  records.front() = reference;
  records.front().observability_rank = 2;
  require(!match_structural_revisit(records, observations, observed_pose), "partial reference accepted");
  records = {reference, reference};
  records.back().id = 8;
  for (auto& p : records.back().points) p.x_m += .12;
  std::string reason;
  require(!match_structural_revisit(records, observations, observed_pose, &reason) &&
          reason.find("ambigua") != std::string::npos, "ambiguous nearby corners not reported");

  records = {reference};
  records.front().capture_pose.segment_id++;
  require(!match_structural_revisit(records, observations, observed_pose), "cross-segment closure accepted");
  records.front() = reference;
  records.front().capture_pose.timestamp.source = atlas::timesync::ClockSource::Gps;
  require(!match_structural_revisit(records, observations, observed_pose), "cross-clock closure accepted");
  records.front() = reference;
  records.front().capture_pose.z_m += 3.;
  require(!match_structural_revisit(records, observations, observed_pose), "another floor supplied a closure");
}

void verify_partial(unsigned rank, bool floor, bool only_free_motion) {
  const Vector center(37., -58., 9.);
  const Vector wall(.8, .6, 0.);
  const Vector second = floor ? Vector::UnitZ() : Vector(std::cos(1.87), std::sin(1.87), 0.);
  const Vector free = wall.cross(second).normalized();
  const Rotation rotation(Eigen::AngleAxisd(.73, Vector::UnitY()));
  Vector bias = .17 * free;
  if (!only_free_motion) bias += .105 * wall + .08 * second;
  const Rotation angular_bias(Eigen::AngleAxisd(only_free_motion ? (rank == 1 ? .065 : 0.) : .055,
                                                only_free_motion ? wall : Vector(1., -2., 2.).normalized()));
  const auto prior = sensor_pose(center + bias, angular_bias * rotation, 70'000'000'000);
  StructuralReferenceRecord ref;
  ref.id = 3;
  ref.observability_rank = rank;
  ref.capture_pose = sensor_pose(center + .3 * free, rotation, 8'000'000'000);
  ref.support_updated_timestamp_ns = ref.capture_pose.timestamp.nanoseconds;
  std::vector<MapPoint> observed, first_only;
  for (unsigned k = 0; k < rank; ++k) {
    const Vector n = k == 0 ? wall : second;
    const Vector origin = center + 2. * n;
    const Vector u = n.unitOrthogonal(), v = n.cross(u);
    ref.planes.push_back(
        {{n.x(), n.y(), n.z()}, {origin.x(), origin.y(), origin.z()}, -n.dot(origin), 100, k == 1 && floor});
    for (int i = -17; i <= 17; ++i)
      for (int j = -14; j <= 14; ++j) {
        const Vector p = origin + .082 * i * u + .092 * j * v;
        ref.points.push_back(point(p));
        const auto q = point(center + bias + angular_bias * (p - center + .012 * u - .009 * v));
        observed.push_back(q);
        if (k == 0) first_only.push_back(q);
      }
  }
  std::vector<StructuralReferenceRecord> records{ref};
  std::string reason;
  const auto match = match_structural_revisit(records, observed, prior, &reason);
  if (!match) throw std::runtime_error("partial reference rejected: " + reason);
  require(match->observability_rank == rank && match->reference_id == ref.id,
          "wrong partial identity or rank");
  const Eigen::Map<const Eigen::Matrix3d> P(match->translation_projector.data());
  const auto& pose = match->corrected_pose;
  const Vector pos(pose.x_m, pose.y_m, pose.z_m);
  const Rotation attitude(pose.qw, pose.qx, pose.qy, pose.qz);
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  require(P.isApprox(P.transpose(), 1e-12) && (P * P).isApprox(P, 1e-12) && std::abs(P.trace() - rank) < 1e-9,
          "partial projection is not an orthogonal projector");
  require(((I - P) * (pos - center - bias)).norm() < 1e-10,
          "partial alignment moved an unobservable position");
  require((P * (pos - center)).norm() < .003, "partial normal displacement not fixed");
  if (rank == 1) {
    const Rotation delta = attitude * Rotation(prior.qw, prior.qx, prior.qy, prior.qz).conjugate();
    require(std::abs(delta.vec().dot(wall)) < 1e-8 &&
                (attitude * rotation.conjugate() * wall - wall).norm() < .002,
            "one face changed its own twist or did not fix tilt");
    require(std::abs(Eigen::Map<const Vector>(match->plane_normal.data()).dot(wall)) > .99999,
            "wrong free rotation axis");
  } else {
    require(attitude.angularDistance(rotation) < .002, "two independent normals did not fix attitude");
    require((P * free).norm() < 1e-10, "wrong unobservable intersection for oblique planes");
    require(!match_structural_revisit(records, first_only, prior),
            "missing second plane supplied a 2/3 constraint");
  }
  if (only_free_motion) {
    require((pos - center - bias).norm() < .0001 && attitude.angularDistance(angular_bias * rotation) < .0001,
            "a pure unobservable drift generated a correction");
  }
  auto distant = observed;
  for (auto& p : distant) {
    p.x_m += 8. * free.x();
    p.y_m += 8. * free.y();
    p.z_m += 8. * free.z();
  }
  require(!match_structural_revisit(records, distant, prior),
          "disjoint coplanar patches authorized a correction");
  records.push_back(ref);
  records.back().id = 4;
  require(!match_structural_revisit(records, observed, prior, &reason) &&
              reason.find("ambigua") != std::string::npos,
          "similar partial references did not veto identity");
  if (rank == 1) {
    records.resize(1);
    for (auto point : first_only) {
      point.x_m += .16 * wall.x();
      point.y_m += .16 * wall.y();
      point.z_m += .16 * wall.z();
      observed.push_back(point);
    }
    require(!match_structural_revisit(records, observed, prior, &reason) &&
                reason.find("ambigua") != std::string::npos,
            "two nearby layers arbitrarily selected a wall");
  }
}
void verify_narrow_pillar_face() {
  StructuralReferenceRecord ref;
  ref.id = 1;
  ref.observability_rank = 1;
  ref.capture_pose = sensor_pose(Vector::Zero(), Rotation::Identity(), 1'000'000'000);
  ref.planes.push_back({{1, 0, 0}, {2, 0, .45}, -2, 12, false});
  std::vector<MapPoint> seen;
  for (int i = 0; i <= 14; ++i)
    for (int j = 0; j <= 50; ++j) {
      ref.points.push_back({2., -.14 + .02 * i, .02 * j});
      seen.push_back({2.08, -.14 + .02 * i, .02 * j});
    }
  const auto prior = sensor_pose(Vector(.08, 0., 0.), Rotation::Identity(), 25'000'000'000);
  std::string reason;
  const auto match = match_structural_revisit(std::span(&ref, 1), seen, prior, &reason);
  if (!match || std::abs(match->corrected_pose.x_m) > .001)
    throw std::runtime_error("narrow well-sampled pillar face rejected: " + reason);
}

void measured_three_plane_reference() {
  const Vector center(13., -20., 2.), offset(.10, .12, .08);
  const Rotation rotation(Eigen::AngleAxisd(.045, Vector(1., 2., -1.).normalized()));
  const auto prior = sensor_pose(center + offset, rotation, 25'000'000'000);
  StructuralReferenceRecord record;
  record.id = 4;
  record.observability_rank = 3;
  record.wall_normal = {1., 0., 0.};
  record.capture_pose = sensor_pose(center, Rotation::Identity(), 1'000'000'000);
  std::vector<MapPoint> primary, floor, secondary, scene;
  const auto add_patch = [&](Vector normal, Vector origin, std::vector<MapPoint>& observed, bool ground) {
    record.planes.push_back({{normal.x(), normal.y(), normal.z()},
                             {origin.x(), origin.y(), origin.z()},
                             -normal.dot(origin),
                             80,
                             ground});
    const Vector u = normal.unitOrthogonal(), v = normal.cross(u);
    for (int i = -12; i <= 12; ++i)
      for (int j = -10; j <= 10; ++j) {
        const Vector p = origin + .085 * i * u + .09 * j * v;
        record.points.push_back(point(p));
        observed.push_back(point(center + offset + rotation * (p - center)));
      }
  };
  const auto match = [&](std::span<const MapPoint> points) {
    return match_structural_revisit(std::span(&record, 1), points, prior);
  };
  // Arbitrary stored ordering, oblique secondary normal, and unrelated scene
  // points outnumber the reference. All checks are local to the measured faces.
  add_patch({.3, std::sqrt(.91), 0.}, center + Vector(-2, 4, 1), secondary, false);
  add_patch(Vector::UnitZ(), center + Vector(0, 0, -2), floor, true);
  add_patch(Vector::UnitX(), center + Vector(4, 0, 1), primary, false);
  scene = primary;
  scene.insert(scene.end(), floor.begin(), floor.end());
  for (int i = 0; i < 75; ++i)
    for (int j = 0; j < 60; ++j) scene.push_back(point(center + Vector(-8., i * .09, j * .09)));
  const auto partial = match(scene);
  require(partial && partial->observability_rank == 2,
          "missing supplementary face discarded valid floor + wall");
  const Vector p(partial->corrected_pose.x_m, partial->corrected_pose.y_m, partial->corrected_pose.z_m);
  require(std::abs(p.y() - center.y() - offset.y()) < 1e-8 &&
              std::hypot(p.x() - center.x(), p.z() - center.z()) < .002,
          "missing face authorized tangential correction");
  auto missing_primary = floor;
  missing_primary.insert(missing_primary.end(), secondary.begin(), secondary.end());
  require(!match(missing_primary), "a missing primary face produced a partial identity");
  auto conflicting = scene;
  for (const auto& sample : secondary)
    conflicting.push_back(point(Vector(sample.x_m, sample.y_m, sample.z_m) + Vector(0, .6, 0)));
  require(!match(conflicting), "an incompatible supplementary face was treated as absent");
  auto tiny_overlap = scene;
  tiny_overlap.insert(tiny_overlap.end(), secondary.begin(), secondary.begin() + 105);
  require(!match(tiny_overlap), "insufficient overlap on a visible face downgraded a rejected fit");
  scene.insert(scene.end(), secondary.begin(), secondary.end());
  const auto full = match(scene);
  require(full && full->observability_rank == 3, "three measured faces did not authorize a full revisit");
  const auto& result = full->corrected_pose;
  require(
      (Vector(result.x_m, result.y_m, result.z_m) - center).norm() < .003 &&
          Rotation(result.qw, result.qx, result.qy, result.qz).angularDistance(Rotation::Identity()) < .002,
      "a full measured revisit failed to correct all observable components");
  for (const auto& sample : secondary)
    scene.push_back(point(Vector(sample.x_m, sample.y_m, sample.z_m) + Vector(0, .16, 0)));
  require(!match(scene), "two layers on the supplementary surface authorized an adjustment");
}

}  // namespace

int main() {
  verify_full();
  verify_narrow_pillar_face();
  measured_three_plane_reference();
  verify_partial(1, false, false);
  verify_partial(1, false, true);
  verify_partial(2, true, false);
  verify_partial(2, false, false);
  verify_partial(2, true, true);
  std::cout << "Structural revisits: measured drift, overlap, rank, identity and time gates passed\n";
}
