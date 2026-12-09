#include "PartialRevisitRegistration.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <random>
#include <unordered_set>

namespace atlas::slam {
namespace {
using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;
using Cells = std::unordered_set<VoxelKey, VoxelKeyHash>;
using Points = std::vector<Vector>;
constexpr double max_angle = .15;
constexpr double inlier_distance = .035;
constexpr double min_fraction = .55;
constexpr size_t min_plane_points = 18;

Vector xyz(const sensors::LidarPoint& p) { return {p.x_m, p.y_m, p.z_m}; }

struct Plane {
  Vector normal, center;
  double distance(const Vector& p) const { return normal.dot(p - center); }
};

// Footprint in the two coordinates *within* a saved plane. Its edges verify
// that the surfaces overlap; they never supply a tangential pose correction.
struct Patch {
  Plane plane;
  Vector u, v;
  Cells cells;
  explicit Patch(Plane p) : plane(p), u(p.normal.unitOrthogonal()), v(p.normal.cross(u)) {}
  VoxelKey cell(const Vector& point) const {
    const Vector relative = point - plane.center;
    return {int32_t(std::floor(relative.dot(u) / .2)), int32_t(std::floor(relative.dot(v) / .2)), 0};
  }
  static bool nearby(const Cells& occupied, VoxelKey c) {
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        if (occupied.contains({c.x + x, c.y + y, 0})) return true;
    return false;
  }
};

size_t count_inliers(const Plane& plane, const Points& points) {
  return std::count_if(points.begin(), points.end(),
                       [&](const Vector& p) { return std::abs(plane.distance(p)) <= inlier_distance; });
}

std::optional<Plane> dominant_plane(const Points& points, const Vector& expected_normal) {
  if (points.size() < min_plane_points) return std::nullopt;
  std::minstd_rand generator(2173);
  std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
  size_t best = 0;
  std::optional<Plane> result;
  for (unsigned sample = 0; sample < 96; ++sample) {
    const Vector& a = points[pick(generator)];
    const Vector& b = points[pick(generator)];
    const Vector& c = points[pick(generator)];
    const Vector cross = (b - a).cross(c - a);
    if (cross.squaredNorm() < .0001) continue;
    Vector normal = cross.normalized();
    if (normal.dot(expected_normal) < 0.) normal = -normal;
    if (normal.dot(expected_normal) < std::cos(max_angle + .015)) continue;
    const Plane hypothesis{normal, a};
    const size_t n = count_inliers(hypothesis, points);
    if (n > best) {
      best = n;
      result = hypothesis;
    }
    if (best == points.size()) break;
  }
  if (best < min_plane_points) return std::nullopt;
  return result;
}

struct SurfaceFit {
  Plane plane;
  Points inliers;
};

void bound_sample(Points& candidates) {
  if (candidates.size() <= 640) return;
  Points sample;
  sample.reserve(640);
  for (size_t i = 0; i < 640; ++i) sample.push_back(candidates[i * candidates.size() / 640]);
  candidates = std::move(sample);
}

std::optional<SurfaceFit> observe(const Patch& patch, std::span<const sensors::LidarPoint> queries,
                                  std::string& reason, bool& ambiguous, bool may_be_absent,
                                  bool& undersampled) {
  Points candidates, outside;
  for (const auto& q : queries) {
    const Vector p = xyz(q);
    const double distance = std::abs(patch.plane.distance(p));
    if (p.cwiseAbs().maxCoeff() > 100. || distance > (may_be_absent ? .9 : .45) ||
        !Patch::nearby(patch.cells, patch.cell(p)))
      continue;
    (distance <= .45 ? candidates : outside).push_back(p);
  }
  // Bound the plane hypothesis work independent of instantaneous LiDAR density.
  bound_sample(candidates);
  undersampled = candidates.size() < min_plane_points;
  if (undersampled && outside.size() >= min_plane_points) {
    bound_sample(outside);
    const auto displaced = dominant_plane(outside, patch.plane.normal);
    if (displaced && count_inliers(*displaced, outside) >= min_fraction * outside.size()) {
      undersampled = false;
      reason = "Otra cara ocupa la misma huella fuera del margen de corrección";
      return std::nullopt;
    }
  }
  const auto hypothesis = dominant_plane(candidates, patch.plane.normal);
  if (!hypothesis) {
    reason = "Falta soporte plano dentro de la huella de una cara guardada";
    return std::nullopt;
  }
  SurfaceFit fit{*hypothesis, {}};
  Points remaining;
  Vector center = Vector::Zero();
  for (const auto& p : candidates) {
    if (std::abs(hypothesis->distance(p)) <= inlier_distance) {
      fit.inliers.push_back(p);
      center += p;
    } else if (std::abs(hypothesis->distance(p)) > .055)
      remaining.push_back(p);
  }
  // Nearby parallel faces can have nearly identical footprints. A second
  // coherent layer must veto the fit instead of selecting the denser layer.
  if (remaining.size() >= .25 * candidates.size()) {
    const auto second = dominant_plane(remaining, patch.plane.normal);
    if (second && count_inliers(*second, remaining) >= .25 * candidates.size()) {
      ambiguous = true;
      reason = "Coincidencia parcial ambigua entre dos superficies del mismo sector";
      return std::nullopt;
    }
  }
  if (fit.inliers.size() < min_fraction * candidates.size()) {
    reason = "Las muestras del sector no tienen una cara dominante";
    return std::nullopt;
  }
  center /= fit.inliers.size();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& p : fit.inliers) covariance.noalias() += (p - center) * (p - center).transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance / fit.inliers.size());
  if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < .045 * .045 ||
      eig.eigenvalues()[0] > .12 * eig.eigenvalues()[1]) {
    reason = "La superficie reobservada no tiene suficiente extensión en dos direcciones";
    return std::nullopt;
  }
  Vector normal = eig.eigenvectors().col(0);
  if (normal.dot(patch.plane.normal) < 0) normal = -normal;
  if (normal.dot(patch.plane.normal) < std::cos(max_angle)) {
    reason = "La inclinación de la cara excede el límite local";
    return std::nullopt;
  }
  fit.plane = {normal, center};
  return fit;
}

// Two nonparallel oriented normals fix attitude. Their bisectors give equal
// angular weight to each measured face, including non-orthogonal pairs.
Eigen::Matrix3d normal_basis(const Vector& a, const Vector& b) {
  Eigen::Matrix3d basis;
  basis.col(0) = (a + b).normalized();
  basis.col(1) = (a - b).normalized();
  basis.col(2) = basis.col(0).cross(basis.col(1));
  return basis;
}

std::optional<Eigen::Isometry3d> align_planes(std::span<const Plane> source, std::span<const Plane> target) {
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  if (source.size() == 1) {
    result.linear() = Rotation::FromTwoVectors(source[0].normal, target[0].normal).toRotationMatrix();
    result.translation() =
        target[0].normal * target[0].normal.dot(target[0].center - result.linear() * source[0].center);
  } else if (source.size() == 2) {
    const auto& a = target[0].normal;
    const auto& b = target[1].normal;
    const double dot = a.dot(b);
    if (std::abs(dot) > .88 || std::abs(source[0].normal.dot(source[1].normal)) > .88) return std::nullopt;
    result.linear() = normal_basis(a, b) * normal_basis(source[0].normal, source[1].normal).transpose();
    const double d0 = a.dot(target[0].center - result.linear() * source[0].center);
    const double d1 = b.dot(target[1].center - result.linear() * source[1].center);
    // Minimum-norm solution of n_i.dot(t)=d_i. The free line a.cross(b)
    // never contributes, even for oblique (nearly parallel) wall pairs.
    result.translation() = (a * (d0 - dot * d1) + b * (d1 - dot * d0)) / (1. - dot * dot);
  } else {
    // Oriented plane normals constrain attitude independently of their positions.
    // Solve the orthogonal Procrustes problem, then all three signed offsets.
    Eigen::Matrix3d from, to;
    for (int i = 0; i < 3; ++i) {
      from.col(i) = source[i].normal;
      to.col(i) = target[i].normal;
    }
    const Eigen::JacobiSVD<Eigen::Matrix3d> orientation(to * from.transpose(),
                                                        Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (orientation.singularValues().minCoeff() < .15) return std::nullopt;
    result.linear() = orientation.matrixU() * orientation.matrixV().transpose();
    if (result.linear().determinant() < 0.) return std::nullopt;
    Vector offsets;
    for (int i = 0; i < 3; ++i) {
      if (to.col(i).dot(result.linear() * from.col(i)) < std::cos(.035)) return std::nullopt;
      offsets[i] = to.col(i).dot(target[i].center - result.linear() * source[i].center);
    }
    result.translation() = to.transpose().colPivHouseholderQr().solve(offsets);
  }
  if (result.translation().norm() > .5 ||
      Rotation(result.linear()).angularDistance(Rotation::Identity()) > max_angle)
    return std::nullopt;
  return result;
}

std::optional<double> validate(const Patch& patch, const SurfaceFit& fit,
                               const Eigen::Isometry3d& transform) {
  Cells seen;
  double squared_error = 0.;
  for (const auto& p : fit.inliers) {
    const Vector aligned = transform * p;
    seen.insert(patch.cell(aligned));
    squared_error += std::pow(patch.plane.distance(aligned), 2);
  }
  const auto covered = std::count_if(patch.cells.begin(), patch.cells.end(),
                                     [&](const VoxelKey& cell) { return Patch::nearby(seen, cell); });
  const auto overlapping = std::count_if(
      seen.begin(), seen.end(), [&](const VoxelKey& cell) { return Patch::nearby(patch.cells, cell); });
  if (covered < min_fraction * patch.cells.size() || overlapping < min_fraction * seen.size())
    return std::nullopt;
  const double rmse = std::sqrt(squared_error / fit.inliers.size());
  if (rmse > inlier_distance) return std::nullopt;
  return rmse;
}
}  // namespace

std::optional<StructuralRevisitMatch> align_measured_planes(const StructuralReferenceRecord& reference,
                                                            const PoseEstimate& observed_pose,
                                                            std::span<const sensors::LidarPoint> saved,
                                                            std::span<const sensors::LidarPoint> observation,
                                                            std::span<const sensors::LidarPoint> validation,
                                                            std::string& reason, bool& ambiguous) {
  const auto reject = [&](const char* message) -> std::optional<StructuralRevisitMatch> {
    reason = message;
    return std::nullopt;
  };
  const auto saved_rank = reference.observability_rank;
  if (saved_rank < 1 || saved_rank > 3 || reference.planes.size() != saved_rank)
    return reject("Faltan las caras medidas de la referencia");
  const Vector center(observed_pose.x_m, observed_pose.y_m, observed_pose.z_m);
  const Rotation rotation =
      Rotation(observed_pose.qw, observed_pose.qx, observed_pose.qy, observed_pose.qz).normalized();
  std::vector<Patch> patches;
  std::vector<Plane> target, train, held_out;
  std::vector<SurfaceFit> train_fits, validation_fits;
  const Vector primary(reference.wall_normal.data());
  // Only the supplementary face of a known wall+floor reference may be absent.
  // A missing primary, contradictory fit or ambiguous layer rejects that reference.
  const bool wall_and_floor =
      saved_rank == 3 && primary.allFinite() && std::abs(primary.norm() - 1.) < .002 &&
      std::count_if(
          reference.planes.begin(), reference.planes.end(), [](const auto& p) { return p.floor; }) == 1 &&
      std::count_if(
          reference.planes.begin(), reference.planes.end(),
          [&](const auto& p) { return !p.floor && std::abs(primary.dot(Vector(p.normal.data()))) > .998; }) ==
          1;
  for (const auto& plane : reference.planes) {
    const Vector n(plane.normal.data()), c(plane.center.data());
    if (!n.allFinite() || std::abs(n.norm() - 1.) > .002 || !c.allFinite() || (c - center).norm() > 100.)
      return reject("La cara guardada tiene una posición o normal inválida");
    Patch patch({rotation.conjugate() * n.normalized(), rotation.conjugate() * (c - center)});
    for (const auto& q : saved) {
      const Vector p = xyz(q);
      if (p.cwiseAbs().maxCoeff() <= 100. && std::abs(patch.plane.distance(p)) <= .035)
        patch.cells.insert(patch.cell(p));
    }
    if (patch.cells.size() < 6) return reject("Una cara guardada carece de muestras distribuidas");
    const bool may_be_absent = wall_and_floor && !plane.floor && std::abs(primary.dot(n)) < .85;
    bool sparse_training = false, sparse_validation = false;
    auto training = observe(patch, observation, reason, ambiguous, may_be_absent, sparse_training);
    if (!training && (!may_be_absent || !sparse_training)) return std::nullopt;
    auto validation_fit = observe(patch, validation, reason, ambiguous, may_be_absent, sparse_validation);
    if (!training || !validation_fit) {
      if (!ambiguous && may_be_absent && sparse_training && sparse_validation) continue;
      return std::nullopt;
    }
    target.push_back(patch.plane);
    train.push_back(training->plane);
    held_out.push_back(validation_fit->plane);
    patches.push_back(std::move(patch));
    train_fits.push_back(std::move(*training));
    validation_fits.push_back(std::move(*validation_fit));
  }
  const auto rank = static_cast<uint32_t>(target.size());
  const auto forward = align_planes(train, target), reverse = align_planes(target, held_out);
  if (!forward || !reverse)
    return reject("La orientación, distancia o independencia de las caras excede el límite local");
  const auto cycle = *reverse * *forward;
  if (cycle.translation().norm() > .035 ||
      Rotation(cycle.linear()).angularDistance(Rotation::Identity()) > .022)
    return reject("Los ajustes de los planos de ida y vuelta discrepan en posición u orientación");
  double max_rmse = 0.;
  for (size_t i = 0; i < patches.size(); ++i) {
    const auto a = validate(patches[i], train_fits[i], *forward);
    // Evaluate the forward solution on spatial cells that did not contribute to it.
    const auto b = validate(patches[i], validation_fits[i], *forward);
    if (!a || !b)
      return reject("El solape o el error en una cara parcial no pasa la validación independiente");
    max_rmse = std::max({max_rmse, *a, *b});
  }
  StructuralRevisitMatch match;
  match.reference_id = reference.id;
  match.observability_rank = rank;
  match.rmse_m = max_rmse;
  match.anchor_timestamp_ns = reference.support_updated_timestamp_ns
                                  ? reference.support_updated_timestamp_ns
                                  : reference.capture_pose.timestamp.nanoseconds;
  match.corrected_pose = observed_pose;
  const Vector translated = center + rotation * forward->translation();
  const Rotation q = (rotation * Rotation(forward->linear())).normalized();
  match.corrected_pose.x_m = translated.x();
  match.corrected_pose.y_m = translated.y();
  match.corrected_pose.z_m = translated.z();
  match.corrected_pose.qw = q.w();
  match.corrected_pose.qx = q.x();
  match.corrected_pose.qy = q.y();
  match.corrected_pose.qz = q.z();
  const Vector normal = rotation * target[0].normal;
  Eigen::Map<Eigen::Matrix3d> projector(match.translation_projector.data());
  if (rank == 1) {
    projector = normal * normal.transpose();
    Eigen::Map<Vector>(match.plane_normal.data()) = normal;
  } else if (rank == 2) {
    const Vector line = normal.cross(rotation * target[1].normal).normalized();
    projector = Eigen::Matrix3d::Identity() - line * line.transpose();
  }
  return match;
}
}  // namespace atlas::slam
