#pragma once

#include <atlas/slam/ISlamEngine.hpp>
#include <atlas/slam/motion_compensation_config.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace atlas::slam {

/// A short, causal kinematic model for deskew only. Every position is anchored
/// by accepted LiDAR registration. Rejections/clock or segment changes discard
/// history; acceleration is never accumulated into the SLAM pose prediction.
class MotionTrajectory {
 public:
  enum class Decision : size_t {
    Disabled, Ineligible, History, Timing, Fit, Acceleration, Speed, Correction,
    Curved, Count
  };
  static constexpr std::array<const char*, static_cast<size_t>(Decision::Count)> names{
      "disabled", "ineligible", "insufficient_history", "time_coverage", "unstable_fit",
      "acceleration_outside_limits", "speed_outside_limits", "correction_too_large", "curved"};
  struct Stats {
    std::array<uint64_t, static_cast<size_t>(Decision::Count)> decisions{};
    uint64_t accepted_curved_scans = 0, history_resets = 0;
    double maximum_acceleration_m_s2 = 0, maximum_correction_bound_m = 0;
    double maximum_selected_fit_residual_m = 0;
  };
  struct Model {
    uint64_t begin_ns = 0, end_ns = 0;
    Eigen::Vector3d velocity_at_end = Eigen::Vector3d::Zero();
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    Decision decision = Decision::History;
    double fit_residual_m = 0, correction_bound_m = 0;
    bool curved() const { return decision == Decision::Curved; }
    Eigen::Vector3d translation_offset(uint64_t time_ns) const {
      if (time_ns < begin_ns || time_ns > end_ns)
        throw std::invalid_argument("Deskew point lies outside its validated scan interval");
      const double dt = -static_cast<double>(end_ns - time_ns) * 1e-9;
      return velocity_at_end * dt + acceleration * (0.5 * dt * dt);
    }
    Model in_frame(const Eigen::Quaterniond& world_to_frame) const {
      Model result = *this;
      result.velocity_at_end = world_to_frame * velocity_at_end;
      result.acceleration = world_to_frame * acceleration;
      return result;
    }
  };

  explicit MotionTrajectory(MotionCompensationConfig config = {}, double maximum_speed_m_s = 3.0)
      : config_(config), maximum_speed_(maximum_speed_m_s) {
    const auto finite_positive = [](double x) { return std::isfinite(x) && x > 0; };
    if (config.history_poses < config.minimum_poses || config.minimum_poses < 4 ||
        config.history_poses > 32 || !finite_positive(config.minimum_history_span_s) ||
        !finite_positive(config.minimum_pose_interval_s) ||
        !finite_positive(config.maximum_pose_interval_s) ||
        config.minimum_pose_interval_s >= config.maximum_pose_interval_s ||
        !finite_positive(config.maximum_prediction_s) || !finite_positive(config.maximum_scan_s) ||
        !finite_positive(config.maximum_fit_residual_m) ||
        !finite_positive(config.maximum_recent_velocity_residual_m_s) ||
        !finite_positive(config.minimum_acceleration_m_s2) ||
        !finite_positive(config.maximum_acceleration_m_s2) ||
        config.minimum_acceleration_m_s2 >= config.maximum_acceleration_m_s2 ||
        !finite_positive(config.maximum_correction_m) || !finite_positive(maximum_speed_))
      throw std::invalid_argument("Invalid bounded motion-compensation configuration");
  }
  void reset() {
    if (!history_.empty()) ++stats_.history_resets;
    history_.clear();
  }
  bool observe(const PoseEstimate& pose, bool reliable) {
    const Eigen::Vector3d position(pose.x_m, pose.y_m, pose.z_m);
    if (!reliable || !position.allFinite() || pose.state != TrackingState::Tracking ||
        pose.timestamp.source == timesync::ClockSource::Unknown) {
      reset(); return false;
    }
    if (!history_.empty()) {
      const auto& last = history_.back();
      if (pose.timestamp.source != last.timestamp.source || pose.segment_id != last.segment_id ||
          pose.timestamp.nanoseconds <= last.timestamp.nanoseconds) {
        reset();
      } else {
        const double dt = double(pose.timestamp.nanoseconds - last.timestamp.nanoseconds) * 1e-9;
        const Eigen::Vector3d previous(last.x_m, last.y_m, last.z_m);
        if (dt < config_.minimum_pose_interval_s || dt > config_.maximum_pose_interval_s ||
            (position - previous).norm() / dt > maximum_speed_) reset();
      }
    }
    history_.push_back(pose);
    while (history_.size() > config_.history_poses) history_.pop_front();
    return true;
  }
  Model for_scan(uint64_t begin_ns, timesync::SensorTimestamp end,
                 const Eigen::Vector3d& fallback_velocity, bool eligible) {
    if (end.nanoseconds < begin_ns || !fallback_velocity.allFinite())
      throw std::invalid_argument("Invalid deskew interval or velocity");
    Model result{.begin_ns = begin_ns, .end_ns = end.nanoseconds,
                 .velocity_at_end = fallback_velocity};
    const auto finish = [&](Decision decision) {
      result.decision = decision;
      ++stats_.decisions[static_cast<size_t>(decision)];
      return result;
    };
    if (!config_.enabled) return finish(Decision::Disabled);
    if (!eligible) return finish(Decision::Ineligible);
    if (history_.size() < config_.minimum_poses) return finish(Decision::History);
    const auto& last = history_.back();
    const double duration = double(end.nanoseconds - begin_ns) * 1e-9;
    if (end.source != last.timestamp.source || end.nanoseconds <= last.timestamp.nanoseconds ||
        begin_ns < last.timestamp.nanoseconds || duration <= 0 || duration > config_.maximum_scan_s ||
        double(end.nanoseconds - last.timestamp.nanoseconds) * 1e-9 > config_.maximum_prediction_s)
      return finish(Decision::Timing);
    const double span = double(last.timestamp.nanoseconds - history_.front().timestamp.nanoseconds) * 1e-9;
    if (span < config_.minimum_history_span_s) return finish(Decision::History);
    // Normalize time to [-1,0] and anchor the fit at the LAST measured position.
    // The two coefficients are velocity*span and acceleration*span²/2.
    Eigen::Matrix2d normal = Eigen::Matrix2d::Zero();
    Eigen::Matrix<double, 2, 3> rhs = Eigen::Matrix<double, 2, 3>::Zero();
    const Eigen::Vector3d origin(last.x_m, last.y_m, last.z_m);
    for (const auto& pose : history_) {
      const double u = -double(last.timestamp.nanoseconds - pose.timestamp.nanoseconds) * 1e-9 / span;
      const Eigen::Vector2d basis(u, u*u);
      normal.noalias() += basis * basis.transpose();
      rhs.noalias() += basis * (Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m) - origin).transpose();
    }
    const Eigen::LDLT<Eigen::Matrix2d> solver(normal);
    if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() <= 1e-8)
      return finish(Decision::Fit);
    const Eigen::Matrix<double, 2, 3> coefficients = solver.solve(rhs);
    if (!coefficients.allFinite()) return finish(Decision::Fit);
    const Eigen::Vector3d velocity = coefficients.row(0).transpose() / span;
    const Eigen::Vector3d acceleration = coefficients.row(1).transpose() * (2.0 / (span*span));
    for (const auto& pose : history_) {
      const double dt = -double(last.timestamp.nanoseconds - pose.timestamp.nanoseconds) * 1e-9;
      const Eigen::Vector3d fitted = origin + velocity*dt + acceleration*(.5*dt*dt);
      result.fit_residual_m = std::max(result.fit_residual_m,
          (fitted - Eigen::Vector3d(pose.x_m, pose.y_m, pose.z_m)).norm());
    }
    if (!std::isfinite(result.fit_residual_m) || result.fit_residual_m > config_.maximum_fit_residual_m)
      return finish(Decision::Fit);
    // Recent interval agreement catches changes that a long-window quadratic
    // can smooth over. It cannot predict a new acceleration before observing it.
    for (size_t i = history_.size() - 2; i < history_.size(); ++i) {
      const auto& a = history_[i-1]; const auto& b = history_[i];
      const double dt = double(b.timestamp.nanoseconds - a.timestamp.nanoseconds)*1e-9;
      const double midpoint = -.5 * (double(last.timestamp.nanoseconds-a.timestamp.nanoseconds) +
                                     double(last.timestamp.nanoseconds-b.timestamp.nanoseconds))*1e-9;
      const Eigen::Vector3d measured(b.x_m-a.x_m, b.y_m-a.y_m, b.z_m-a.z_m);
      if ((measured/dt - (velocity + acceleration*midpoint)).norm() >
          config_.maximum_recent_velocity_residual_m_s) return finish(Decision::Fit);
    }
    const double magnitude = acceleration.norm();
    if (!std::isfinite(magnitude) || magnitude < config_.minimum_acceleration_m_s2 ||
        magnitude > config_.maximum_acceleration_m_s2) return finish(Decision::Acceleration);
    const double horizon = double(end.nanoseconds-last.timestamp.nanoseconds)*1e-9;
    const Eigen::Vector3d end_velocity = velocity + acceleration*horizon;
    if (end_velocity.norm() > maximum_speed_ ||
        (end_velocity - acceleration*duration).norm() > maximum_speed_)
      return finish(Decision::Speed);
    // Triangle inequality bounds the difference for EVERY point in the scan.
    result.correction_bound_m = (end_velocity-fallback_velocity).norm()*duration +
                                .5*magnitude*duration*duration;
    if (!std::isfinite(result.correction_bound_m) || result.correction_bound_m > config_.maximum_correction_m)
      return finish(Decision::Correction);
    result.velocity_at_end = end_velocity; result.acceleration = acceleration;
    stats_.maximum_acceleration_m_s2 = std::max(stats_.maximum_acceleration_m_s2, magnitude);
    stats_.maximum_correction_bound_m = std::max(stats_.maximum_correction_bound_m, result.correction_bound_m);
    stats_.maximum_selected_fit_residual_m = std::max(stats_.maximum_selected_fit_residual_m, result.fit_residual_m);
    return finish(Decision::Curved);
  }
  void accepted(const Model& model) { if (model.curved()) ++stats_.accepted_curved_scans; }
  const Stats& stats() const { return stats_; }
  size_t history_size() const { return history_.size(); }

 private:
  MotionCompensationConfig config_;
  double maximum_speed_;
  std::deque<PoseEstimate> history_;
  Stats stats_;
};

}  // namespace atlas::slam
