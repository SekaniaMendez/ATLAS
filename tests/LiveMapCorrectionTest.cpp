#include "LiveMapCorrection.hpp"
#include "ReferenceAimGuidance.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace atlas::slam;
namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

Eigen::Isometry3d around(const Eigen::Vector3d& pivot, double radians, const Eigen::Vector3d& displacement) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  transform.translation() = pivot + displacement - transform.linear() * pivot;
  return transform;
}
void check_position(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected) {
  require((actual - expected).norm() < 1e-8, "unexpected corrected position");
}
PoseEstimate sample(uint64_t time, const Eigen::Vector3d& position, double yaw = 0.) {
  const Eigen::Quaterniond rotation(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return {.timestamp = {time}, .x_m = position.x(), .y_m = position.y(), .z_m = position.z(),
          .qx = rotation.x(), .qy = rotation.y(), .qz = rotation.z(), .qw = rotation.w(),
          .state = TrackingState::Tracking, .segment_id = 1};
}
void long_pause_uses_travelled_motion() {
  constexpr uint64_t second = 1'000'000'000;
  const Eigen::Vector3d pivot(1500, 230, 3), shift(.2, -.1, 0.);
  const Eigen::Vector3d excursion(4., 0., 0.);
  const auto measured = around(pivot, .08, shift);
  std::vector<PoseEstimate> trajectory = {sample(second, pivot), sample(5*second, pivot + excursion)};
  // The operator scans a wall for a minute at 10 Hz, with millimetres of
  // handheld noise, then returns to the reference four metres away.
  for (unsigned i = 1; i <= 600; ++i) {
    const Eigen::Vector3d jitter(0., (i%2 ? -.003 : .003), 0.);
    trajectory.push_back(sample(5*second + i*(second/10), pivot + excursion + jitter));
  }
  trajectory.push_back(sample(69*second, pivot));
  LiveMapCorrection correction;
  require(correction.add(second, 69*second, measured, pivot, trajectory), "travel measurement unavailable");
  require(correction.at(second).matrix().isIdentity() && correction.at(69*second).isApprox(measured),
          "motion weighting changed the endpoints");
  check_position(correction.at(5*second) * pivot, pivot + .5 * shift);
  MapPoint wall{.x_m=pivot.x()+4, .y_m=pivot.y()+2, .z_m=pivot.z(), .observation_timestamp_ns=5*second};
  const auto first = correction.apply(wall);
  for (uint64_t t : {6*second, 42*second+second/9, 65*second}) {
    wall.observation_timestamp_ns = t;
    const auto last = correction.apply(wall);
    check_position({last.x_m,last.y_m,last.z_m},{first.x_m,first.y_m,first.z_m});
    require(correction.at(t).isApprox(correction.at(5*second)), "pause thickened a stationary wall");
  }
  // A turn contributes half a metre per radian in the same metric as walking.
  std::vector<PoseEstimate> turn = {sample(10,pivot), sample(20,pivot,.8),
                                    sample(220,pivot,.8), sample(230,pivot+Eigen::Vector3d(.4,0,0),.8)};
  const auto endpoint = Eigen::Vector3d(pivot + Eigen::Vector3d(.4,0,0));
  LiveMapCorrection rotation;
  require(rotation.add(10,230,around(endpoint,0.,shift),endpoint,turn), "turn was lost");
  check_position(rotation.at(20) * endpoint, endpoint + .5 * shift);
  require(rotation.at(20).isApprox(rotation.at(215)), "turning operator accrued motion while stopped");

  LiveMapCorrection insufficient;
  auto still = std::vector<PoseEstimate>{sample(100,pivot),sample(200,pivot)};
  require(!insufficient.add(100,200,measured,pivot,still) && insufficient.empty(),
          "stationary history fabricated a correction");
  still.back().segment_id = 2;
  require(!insufficient.add(150,190,measured,pivot,still), "interpolation bridged a tracking gap");
  // The anchor lies between scans and the last observed scan is awaiting append.
  const auto x = Eigen::Vector3d::UnitX();
  auto sparse = std::vector<PoseEstimate>{sample(100,pivot), sample(200,pivot+x), sample(300,pivot+2*x)};
  LiveMapCorrection partial;
  require(partial.add(150,350,around(pivot,0.,shift),pivot+2.5*x,sparse), "unappended endpoint lost");
  check_position(partial.at(200) * pivot, pivot + .25*shift);
  check_position(partial.at(300) * pivot, pivot + .75*shift);
}
void anchored_trajectory_and_map() {
  LiveMapCorrection correction;
  const Eigen::Vector3d pivot(1000, -450, 20), shift(.13, -.15, .01);
  const auto measured = around(pivot, .08, shift);
  require(correction.add(100, 300, measured, pivot), "verified revisit was rejected");
  require(correction.at(0).matrix().isIdentity() && correction.at(100).matrix().isIdentity(),
          "closure moved its own reference");
  check_position(correction.at(200) * pivot, pivot + .5 * shift);
  require(correction.at(300).isApprox(measured) && correction.at(400).isApprox(measured),
          "map-to-odometry correction must persist");

  PoseEstimate pose{.timestamp={200}, .x_m=pivot.x(), .y_m=pivot.y(), .z_m=pivot.z(),
                    .state=TrackingState::Tracking, .segment_id=1};
  MapPoint sensor_offset{.x_m=pivot.x()+1, .y_m=pivot.y(), .z_m=pivot.z(), .reflectivity=18,
                         .rgb={0,0,0}, .has_color=true, .color_timestamp_ns=91, .observation_timestamp_ns=200};
  const auto corrected_pose = correction.apply(pose);
  const auto point = correction.apply(sensor_offset);
  const Eigen::Quaterniond q(corrected_pose.qw, corrected_pose.qx, corrected_pose.qy, corrected_pose.qz);
  check_position({point.x_m, point.y_m, point.z_m}, Eigen::Vector3d(corrected_pose.x_m,
                 corrected_pose.y_m, corrected_pose.z_m) + q * Eigen::Vector3d::UnitX());
  require(std::abs(Eigen::AngleAxisd(q).angle() - .04) < 1e-10, "pose did not inherit interpolated rotation");
  require(corrected_pose.segment_id == 1 && corrected_pose.timestamp.nanoseconds == 200 &&
          corrected_pose.state == TrackingState::Tracking, "pose metadata changed");
  require(point.rgb == sensor_offset.rgb && point.reflectivity == 18 && point.has_color &&
          point.color_timestamp_ns == 91 && point.observation_timestamp_ns == 200, "point metadata changed");
  sensor_offset.observation_timestamp_ns = 0;
  require(correction.apply(sensor_offset).x_m == sensor_offset.x_m, "unknown scan must stay in original coordinates");

  StructuralReferenceRecord reference;
  reference.capture_pose = pose;
  reference.origin = {pivot.x(), pivot.y(), pivot.z()};
  reference.axes = {1,0,0,0,1,0,0,0,1};
  reference.wall_normal = {1,0,0};
  reference.wall_offset_m = -pivot.x();
  reference.support_updated_timestamp_ns = 400;
  reference.planes.push_back({{0, 1, 0}, {pivot.x()+.5, pivot.y(), pivot.z()}, -pivot.y(), 22, false});
  reference.points.push_back(sensor_offset);
  const auto corrected_frame = correction.apply(reference);
  const Eigen::Map<const Eigen::Vector3d> normal(corrected_frame.wall_normal.data());
  const Eigen::Map<const Eigen::Vector3d> origin(corrected_frame.origin.data());
  require(std::abs(normal.dot(origin) + corrected_frame.wall_offset_m) < 1e-9, "corrected wall plane misses origin");
  require(Eigen::Map<const Eigen::Matrix3d>(corrected_frame.axes.data()).isApprox(q.toRotationMatrix()),
          "frame basis did not rotate");
  const auto& support_point = corrected_frame.points.front();
  check_position({support_point.x_m, support_point.y_m, support_point.z_m}, measured * (pivot + Eigen::Vector3d::UnitX()));
  const auto& plane = corrected_frame.planes.front();
  const Eigen::Map<const Eigen::Vector3d> plane_center(plane.center.data()), plane_normal(plane.normal.data());
  check_position(plane_center, measured * (pivot + .5 * Eigen::Vector3d::UnitX()));
  check_position(plane_normal, measured.linear() * Eigen::Vector3d::UnitY());
  require(std::abs(plane_normal.dot(plane_center) + plane.offset_m) < 1e-9 && plane.support_cells == 22,
          "promoted reference exported its measured plane in the wrong coordinate frame");
  StructuralReferenceStatus status;
  status.timestamp_ns = 400;
  status.origin = reference.origin;
  status.stage = ReferenceStage::Revisit;
  status.guidance_target = std::array{pivot.x()+1.,pivot.y(),pivot.z()};
  status.guidance_target_timestamp_ns = 400;
  const auto marker = correction.apply(status, 200);
  require(marker.origin == corrected_frame.origin && marker.timestamp_ns == 400,
          "revisit marker must use the saved anchor and preserve event time");
  check_position(Eigen::Map<const Eigen::Vector3d>(marker.guidance_target->data()),
                 measured * (pivot + Eigen::Vector3d::UnitX()));
}

void aim_in_the_sensor_frame() {
  const auto pose = sample(150,{10.,3.,2.});
  const std::array<double,3> patch{8.,5.,2.};
  require(reference_target_instruction(pose,patch,180.,false)=="Gira lentamente a la derecha.", "wrong right side for cable front");
  require(reference_target_instruction(pose,patch,0.,false)=="Gira lentamente a la izquierda.", "logo front ignored");
  const auto turned = sample(160,{10.,3.,2.},-.7853981633974483);
  require(reference_target_instruction(turned,patch,180.,false)=="Mantén el sensor estable en esta dirección.",
          "guide kept requesting a turn after facing the target");
  require(reference_target_instruction(turned,patch,180.,true)=="Mantén la cara a la vista e incluye el piso.",
          "guide requested stillness before framing the missing floor");
  require(reference_target_instruction(turned,{8.,5.,0.},180.,false)=="Inclina lentamente el sensor hacia abajo.",
          "missing downward cue");
  require(reference_target_instruction(turned,{8.,5.,4.},180.,false)=="Inclina lentamente el sensor hacia arriba.",
          "missing upward cue");
  for (double y : {2.99,3.01})
    require(reference_target_instruction(pose,{12.,y,2.},180.,false)=="Gira lentamente media vuelta.",
            "rear target flipped the requested side with small handheld motion");
  StructuralReferenceStatus status;
  status.guidance = ReferenceGuidance::FloorAndWall;
  status.secondary_views = 2;
  status.message = "Captura reanudada";
  add_reference_aim_instruction(status,pose,180.);
  require(status.message.starts_with("Gira lentamente hasta ver una esquina y el piso.\n") &&
          status.message.find("2/3 vistas") != std::string::npos && status.message.ends_with("Captura reanudada") &&
          status.message.find("derecha") == std::string::npos && status.message.find("izquierda") == std::string::npos,
          "unknown wall location manufactured a bearing or omitted the floor");
  status.guidance_target = patch;
  status.message.clear();
  add_reference_aim_instruction(status,pose,180.);
  require(status.message.starts_with("Gira lentamente a la derecha.\n"),
          "measured turn was buried below the reference details");
  status.guidance = ReferenceGuidance::Floor;
  status.message.clear();
  add_reference_aim_instruction(status,pose,180.);
  require(status.message.starts_with("Inclina lentamente el sensor hacia la unión de la pared con el piso.\n"),
          "floor-only guidance incorrectly used a lateral target");
}
void overlapping_and_repeated_revisits() {
  LiveMapCorrection correction;
  const Eigen::Vector3d pivot(10,2,1);
  const auto first = around(pivot,.08,{.14,0,0});
  const auto second = around(pivot,-.02,{.03,.1,0});
  require(correction.add(100,300,first,pivot), "first revisit rejected");
  const auto middle = correction.at(200);
  require(correction.add(200,450,second,pivot), "second revisit rejected");
  require(correction.at(200).isApprox(middle) && correction.at(300).isApprox(first),
          "a later loop changed a previously closed interval");
  const Eigen::Isometry3d final = middle * second;
  require(correction.at(450).isApprox(final), "overlapping closure composed twice or in the wrong frame");
  require(correction.add(600,700,first,pivot), "non-overlapping revisit rejected");
  require(correction.at(515).isApprox(final) && correction.at(600).isApprox(final),
          "drift interpolated across a gap between intervals");
  const Eigen::Isometry3d before_rejection = correction.at(1000);
  require(!correction.add(610,650,second,pivot) && !correction.add(900,800,second,pivot),
          "out-of-order or inverted observation accepted");
  require(!correction.add(700,900,Eigen::Isometry3d::Identity(),pivot), "identity revisit accumulated");
  Eigen::Isometry3d invalid = first;
  invalid.linear()(0,0) = -2;
  require(!correction.add(700,900,invalid,pivot), "non-rigid transform was admitted");
  invalid = first;
  invalid.translation().x() = std::numeric_limits<double>::quiet_NaN();
  require(!correction.add(700,900,invalid,pivot) && correction.at(1000).isApprox(before_rejection),
          "invalid revisit altered corrected output");
}

void partial_revisit_after_earlier_closures() {
  LiveMapCorrection map;
  const Eigen::Vector3d pivot(180., -47., 3.);
  require(map.add(10, 20, around(pivot, .09, {.14, -.11, .04}), pivot), "first closure failed");
  require(map.add(25, 30, around(pivot, .11, {-.08, .05, .06}), pivot), "second closure failed");
  auto observed = sample(45, pivot, .27);
  StructuralRevisitMatch match;
  match.anchor_timestamp_ns = 20;
  match.corrected_pose = sample(45, pivot + Eigen::Vector3d(.05,.31,-.08), .23);
  const Eigen::Isometry3d anchor = map.at(20), current = map.at(45);
  const Eigen::Vector3d fitted = anchor * Eigen::Vector3d(match.corrected_pose.x_m, match.corrected_pose.y_m,
                                                          match.corrected_pose.z_m);
  const auto current_position = current * pivot;
  const Eigen::Vector3d normal = Eigen::Vector3d(.6,.8,0);
  const Eigen::Vector3d along_wall = Eigen::Vector3d::UnitZ().cross(normal);
  Eigen::Map<Eigen::Matrix3d> projector(match.translation_projector.data());
  projector = normal * normal.transpose() + Eigen::Vector3d::UnitZ() * Eigen::Vector3d::UnitZ().transpose();
  match.observability_rank = 2;
  const auto partial = map.revisit_target(match, observed);
  const Eigen::Vector3d tangent = anchor.linear() * along_wall;
  require(std::abs(tangent.dot(fitted - current_position)) > .05, "fixture lacks tangent error");
  require(std::abs(tangent.dot(partial * pivot - current_position)) < 1e-9,
          "partial revisit erased previously corrected motion along the wall");
  check_position(projector * anchor.linear().transpose() * (partial*pivot - fitted), Eigen::Vector3d::Zero());
  // A single tilted plane also leaves twist about its measured normal free.
  const Eigen::Vector3d inclined = Eigen::Vector3d(.3,.4,.8).normalized();
  match.observability_rank = 1;
  Eigen::Map<Eigen::Vector3d>(match.plane_normal.data()) = inclined;
  projector = inclined * inclined.transpose();
  const auto one = map.revisit_target(match, observed);
  const Eigen::Vector3d world_normal = anchor.linear() * inclined;
  const Eigen::Vector3d delta = one*pivot - current_position;
  check_position(delta, world_normal * world_normal.dot(fitted-current_position));
  const Eigen::Matrix3d full_rotation = anchor.linear() *
      Eigen::AngleAxisd(.23-.27,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  check_position(one.linear() * full_rotation.transpose() * world_normal, world_normal);
  const Eigen::AngleAxisd updated(one.linear() * current.linear().transpose());
  require(updated.angle() > .005 && std::abs(updated.axis().dot(world_normal)) < 1e-8,
          "a wall corrected unobservable twist");
}
}

int main() {
  try {
    anchored_trajectory_and_map();
    overlapping_and_repeated_revisits();
    partial_revisit_after_earlier_closures();
    aim_in_the_sensor_frame();
    long_pause_uses_travelled_motion();
    std::cout << "Live map correction preserves anchored geometry, trajectory, reference frames and RGB.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
