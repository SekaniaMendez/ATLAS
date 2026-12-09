#include "StructuralReferenceService.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>

namespace {
using namespace atlas::slam;
using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

std::vector<MapPoint> corner(const Rotation& rotation, const Vector& translation) {
  std::vector<MapPoint> points;
  for (int a = -20; a <= 20; ++a) for (int b = -20; b <= 20; ++b) {
    const double u = a * .06, v = b * .06;
    for (const Vector& local : {Vector(-2, u, v + .3), Vector(u, 2, v + .3), Vector(u, v, -1)}) {
      const Vector p = rotation * local + translation;
      points.push_back({p.x(), p.y(), p.z()});
    }
  }
  return points;
}

std::vector<MapPoint> wall_and_floor(const Vector& shift) {
  auto points=corner(Rotation::Identity(),Vector::Zero());
  std::erase_if(points,[](const auto& p){return p.y_m==2.;});
  for (auto& p:points) {p.x_m+=shift.x();p.y_m+=shift.y();p.z_m+=shift.z();}
  return points;
}

class Walk {
 public:
  StructuralReferenceService service{true, true};
  void window(const std::vector<MapPoint>& points, const Vector& from, const Vector& to,
              const Rotation& q, bool stationary) {
    PoseEstimate pose;
    pose.state = TrackingState::Tracking;
    pose.timestamp.source = atlas::timesync::ClockSource::Unsynchronized;
    pose.qw = q.w(); pose.qx = q.x(); pose.qy = q.y(); pose.qz = q.z();
    // Simulated 10 Hz scans. Waiting at window boundaries makes asynchronous
    // analysis deterministic without sleeping through the physical hold.
    for (int i = 0; i <= 20; ++i) {
      const Vector position = from + (to - from) * (i / 20.);
      pose.x_m = position.x(); pose.y_m = position.y(); pose.z_m = position.z();
      pose.timestamp.nanoseconds = timestamp_;
      timestamp_ += 100'000'000;
      service.submit(points, pose, stationary, true);
    }
    service.wait_until_idle();
  }
 private:
  uint64_t timestamp_ = 1'000'000'000;
};

void verify() {
  Walk walk;
  const Rotation identity = Rotation::Identity();
  const Vector origin = Vector::Zero();
  const auto initial = corner(identity, origin);
  for (int i = 0; i < 5; ++i) walk.window(initial, origin, origin, identity, true);
  const auto records = walk.service.records();
  check(records.size() == 1 && records[0].observability_rank == 3, "no measured reference saved");
  for (int i = 0; i < 2; ++i) walk.window(initial, origin, origin, identity, true);
  check(!walk.service.take_revisit(), "holding still manufactured a return");

  const Rotation drift(Eigen::AngleAxisd(.045, Vector::UnitZ()));
  const Vector bias(.14, -.07, .06), distant(3.8, .1, 0.);
  const auto revisited = corner(drift, bias);
  walk.window(initial, origin, distant, identity, false);
  walk.window(revisited, distant, bias, drift, false);
  check(!walk.service.take_revisit(), "travel supplied a stationary confirmation");
  walk.window(revisited, bias, bias, drift, true);
  check(!walk.service.take_revisit(), "a single observation confirmed its own alignment");
  walk.window(revisited, bias, bias, drift, true);
  const auto event = walk.service.take_revisit();
  check(event && event->match.reference_id == records.front().id, "return to saved corner was missed");
  const auto& p = event->match.corrected_pose;
  check(Vector(p.x_m, p.y_m, p.z_m).norm() < .015 &&
        Rotation(p.qw, p.qx, p.qy, p.qz).angularDistance(identity) < .01,
        "revisit failed to remove the injected drift");
  check((Vector(event->observed_pose.x_m, event->observed_pose.y_m, event->observed_pose.z_m) - bias).norm() < 1e-9 &&
        event->match.anchor_timestamp_ns == records.front().capture_pose.timestamp.nanoseconds,
        "revisit lost the source pose or original anchor");
  for (int i = 0; i < 2; ++i) walk.window(revisited, bias, bias, drift, true);
  check(!walk.service.take_revisit(), "same stationary visit applied a second correction");

  const Rotation slow_drift(Eigen::AngleAxisd(-.04, Vector::UnitZ()));
  const Vector slow_bias(-.09, .12, .06);
  const auto slow_points = corner(slow_drift, slow_bias);
  const auto raw = [&](double x) -> Vector {
    return slow_drift * Vector(x, 0., 0.) + slow_bias;
  };
  walk.window(revisited, bias, distant, drift, false);
  walk.window(slow_points, distant, raw(.8), slow_drift, false);
  check(!walk.service.take_revisit(), "fast return without independent measurements authorized a closure");
  walk.window(slow_points, raw(.8), raw(.5), slow_drift, false);
  check(!walk.service.take_revisit(), "single slow window confirmed itself");
  walk.window(slow_points, raw(.5), raw(.2), slow_drift, false);
  const auto moving_event = walk.service.take_revisit();
  check(moving_event && moving_event->match.reference_id == records.front().id,
        "a slow moving revisit with coherent measured geometry did not confirm");
  const auto& moving_pose = moving_event->match.corrected_pose;
  const auto& moving_observed = moving_event->observed_pose;
  const Vector expected = slow_drift.conjugate() *
      (Vector(moving_observed.x_m, moving_observed.y_m, moving_observed.z_m) - slow_bias);
  check(expected.x() >= .19 && expected.x() <= .51 &&
        (Vector(moving_pose.x_m, moving_pose.y_m, moving_pose.z_m) - expected).norm() < .015 &&
        Rotation(moving_pose.qw, moving_pose.qx, moving_pose.qy, moving_pose.qz).angularDistance(identity) < .01,
        "slow revisit corrected to the wrong time or location");
}

void verify_partial_return() {
  Walk walk;
  const Rotation identity=Rotation::Identity();
  const Vector origin=Vector::Zero(),distant(3.8,0.,0.),bias(.09,.11,-.06);
  const auto initial=wall_and_floor(origin), revisited=wall_and_floor(bias);
  for (int i=0;i<5;++i) walk.window(initial,origin,origin,identity,true);
  const auto refs=walk.service.records();
  check(refs.size()==1 && refs[0].observability_rank==2 && refs[0].planes.size()==2,
        "wall and ground did not form a measured partial reference");
  for (int i=0;i<2;++i) walk.window(revisited,bias,bias,identity,true);
  check(walk.service.diagnostics().attempts==0 && !walk.service.take_revisit(),
        "partial verification started without a departure");
  walk.window(initial,bias,distant,identity,false);
  walk.window(revisited,distant,bias,identity,false);
  walk.window(revisited,bias,bias,identity,true);
  check(!walk.service.take_revisit(),"one partial window authorized an adjustment");
  walk.window(revisited,bias,bias,identity,true);
  const auto event=walk.service.take_revisit();
  if (!event) std::cerr<<"Partial revisit: "<<walk.service.diagnostics().reason<<'\n';
  check(event && event->match.reference_id==refs[0].id && event->match.observability_rank==2,
        "partial return did not produce a verified correction");
  const auto& pose=event->match.corrected_pose;
  check(std::abs(pose.x_m)<.015 && std::abs(pose.z_m)<.015 && std::abs(pose.y_m-bias.y())<1e-8,
        "partial correction drifted along the wall or failed to match its measured normals");
  for (int i=0;i<2;++i) walk.window(revisited,bias,bias,identity,true);
  check(!walk.service.take_revisit(),"same partial visit authorized an extra correction");
}

void complete_from_three_separate_views() {
  Walk walk;
  const Vector origin = Vector::Zero(), distant(3.8,0.,0.), bias(.09,.11,-.06);
  const Rotation attitude = Rotation::Identity();
  const auto base = wall_and_floor(origin);
  const auto all = corner(attitude,origin);
  for (const bool second_wall : {false,true,true,false,true}) {
    walk.window(second_wall ? all : base,origin,origin,attitude,true);
  }
  const auto records = walk.service.records();
  check(records.size()==1 && records[0].observability_rank==3 && records[0].planes.size()==3,
        "three matching secondary views did not complete the five-window reference");
  walk.window(all,origin,distant,attitude,false);
  const auto revisited = corner(attitude,bias);
  walk.window(revisited,distant,bias,attitude,false);
  walk.window(revisited,bias,bias,attitude,true);
  check(!walk.service.take_revisit(),"intermittent anchor bypassed the two-window return check");
  walk.window(revisited,bias,bias,attitude,true);
  const auto event = walk.service.take_revisit();
  check(event && event->match.observability_rank==3,"reconstructed corner did not support a full correction");
  const auto& p = event->match.corrected_pose;
  check(Vector(p.x_m,p.y_m,p.z_m).norm()<.015,
        "measured samples from the intermittent wall did not constrain travel along the primary wall");
  // On the next visit only the persistent pair remains in view. A preceding
  // full match cannot confirm a later partial one or erase tangent odometry.
  walk.window(all,origin,distant,attitude,false);
  walk.window(revisited,distant,bias,attitude,false);
  // Discard the incomplete observation that started while crossing the
  // two-metre boundary. Each scene below then supplies exactly one window.
  walk.service.pause(walk.service.status().timestamp_ns);
  walk.window(revisited,bias,bias,attitude,true);
  const auto only_two = wall_and_floor(bias);
  walk.window(only_two,bias,bias,attitude,true);
  check(!walk.service.take_revisit(),"different ranks were combined across windows");
  walk.window(only_two,bias,bias,attitude,true);
  const auto reduced = walk.service.take_revisit();
  check(reduced && reduced->match.observability_rank==2 &&
        walk.service.records().front().observability_rank==3,
        "missing secondary wall erased the saved corner or prevented a measured partial update");
  const auto& partial = reduced->match.corrected_pose;
  check(std::abs(partial.x_m)<.015 && std::abs(partial.z_m)<.015 && std::abs(partial.y_m-bias.y())<1e-8,
        "unseen secondary wall constrained an unobservable axis");
}
}

int main() {
  verify();
  verify_partial_return();
  complete_from_three_separate_views();
  std::cout << "Structural revisit service: save, departure, two measured windows and drift correction passed\n";
}
