#include "tracking_internal.hpp"

namespace planning_control::control::detail {

bool Gate::near(const BicycleState& z) const {
  return PositionError(z, end) <= region && std::abs(Wrap(z.theta - end.theta)) < 0.70;
}

double Gate::longitudinal(const BicycleState& z) const {
  return Sign(gear) * ((z.x - end.x) * std::cos(end.theta) + (z.y - end.y) * std::sin(end.theta));
}

Environment MakeEnvironment(const ObstacleSnapshot& snapshot, const Limits& limits,
                             const TrackingConfig& config) {
  const double margin = config.physical_clearance + config.position_error + config.execution_error +
      2.0 * Radius(limits.vehicle) * std::sin(config.heading_error / 2.0) +
      snapshot.obstacle_error + config.numerical_margin;
  if (!snapshot.observed_region) return {snapshot.scene, margin};
  const auto& box = *snapshot.observed_region;
  auto pieces = snapshot.scene->obstacles();
  pieces.emplace_back(std::vector<obca::HalfSpace>{{{1, 0}, box.xmin}});
  pieces.emplace_back(std::vector<obca::HalfSpace>{{{-1, 0}, -box.xmax}});
  pieces.emplace_back(std::vector<obca::HalfSpace>{{{0, 1}, box.ymin}});
  pieces.emplace_back(std::vector<obca::HalfSpace>{{{0, -1}, -box.ymax}});
  return {std::make_shared<const obca::Scene>(snapshot.scene->bounds(), std::move(pieces)), margin};
}

std::optional<Motion> BrakeToStop(const BicycleState& z, double braking) {
  if (std::abs(z.v) < 1e-9) return std::nullopt;
  return Motion{{-std::copysign(braking, z.v), 0.0}, std::abs(z.v) / braking};
}

bool InParkingRegion(const BicycleState& z, const VehicleParameters& v,
                     const AxisAlignedBox& box, double margin) {
  const double c = std::cos(z.theta), s = std::sin(z.theta);
  for (double x : {-v.rear_overhang, v.front_overhang + v.wheelbase}) {
    for (double y : {-0.5 * v.width, 0.5 * v.width}) {
      const double px = z.x + x * c - y * s, py = z.y + x * s + y * c;
      if (box.minSideFrom(px, py) < margin) return false;
    }
  }
  return true;
}

Certificate VerifyMotion(const Environment& env, const Limits& limits, BicycleState start,
                         const std::vector<Motion>& motion, Clock::time_point deadline,
                         const std::optional<Gate>& gate) {
  Certificate result;
  result.end = start;
  if (!Finite(start) || !std::isfinite(env.required) || Clock::now() >= deadline) return result;
  if (std::abs(start.phi) > limits.vehicle.max_steering + kPhysicalTolerance) return result;
  auto vehicle = limits.vehicle;
  // Ordinary limits are checked by the controller/NLP. A brake must still be
  // certifiable when the feedback speed exceeds the tighter controller cap.
  vehicle.max_acceleration = std::max(vehicle.max_acceleration, limits.braking);
  Trajectory samples;
  double time = 0.0;
  double axle_margin = env.scene->bounds().minSideFrom(start.x, start.y);
  double gate_margin = std::numeric_limits<double>::infinity();
  BicycleState z = start;
  const auto node = [](const BicycleState& p, BicycleInput u, double t) {
    return TrajectoryPoint{p.x, p.y, p.theta, p.v, p.phi, u.a, u.eta, t};
  };
  for (const auto& m : motion) {
    if (!Finite(m.input) || !std::isfinite(m.duration) || m.duration < 0 || m.duration > 30.0)
      return result;
    const int pieces = static_cast<int>(std::ceil(m.duration / 0.02));
    for (int k = 0; k < pieces; ++k) {
      if (Clock::now() >= deadline) return result;
      const double h = m.duration / pieces;
      samples.push_back(node(z, m.input, time));
      const auto next = AdvanceBicycle(z, m.input, h, vehicle.wheelbase);
      if (!Finite(next)) return result;
      const double q = std::max(std::abs(z.v), std::abs(next.v));
      const double curvature = std::max(std::abs(std::tan(z.phi)), std::abs(std::tan(next.phi))) /
          vehicle.wheelbase;
      // In arc length the rear axle's chord error is bounded by kappa*s^2/8.
      // Work in arc length so braking and acceleration do not inflate it.
      const double chord_error = curvature * h * h * q * q / 8.0;
      const double reach = h * q;
      axle_margin = std::min(axle_margin,
          std::min(env.scene->bounds().minSideFrom(z.x, z.y),
                   env.scene->bounds().minSideFrom(next.x, next.y)) - chord_error);
      if (gate && (PositionError(z, gate->end) <= gate->region + reach ||
                   PositionError(next, gate->end) <= gate->region + reach)) {
        gate_margin = std::min(gate_margin, gate->overshoot -
            std::max(gate->longitudinal(z), gate->longitudinal(next)) - chord_error);
      }
      time += h;
      z = next;
    }
  }
  samples.push_back(node(z, {}, time));
  const auto report = obca::VerifyReplay(*env.scene, samples, samples.front(), samples.back(),
      vehicle, limits.reverse > 0.0 ? std::max(limits.reverse, std::abs(start.v)) : vehicle.max_velocity,
      obca::SteeringReplay::IntegratedSteeringRate, env.required, deadline,
      obca::ReplayValidation::StopAtFirstFailure);
  if (report.sweep == obca::SweepStatus::Collision) result.status = report.sweep;
  result.end = z;
  result.clearance = report.minimum_clearance_lower_bound;
  if (!report.witnesses.empty() &&
      report.witnesses.front().obstacle < env.scene->obstacles().size())
    result.obstacle = report.witnesses.front().obstacle;
  const double residual = report.maximum_position_deviation;
  if (!report.success || !report.limits_satisfied || residual > 1e-3 ||
      report.maximum_heading_deviation > 1e-3 || report.maximum_speed_deviation > 1e-6 ||
      axle_margin < residual || gate_margin < residual) return result;
  // Replay stores an interval bound for moving sweeps. For a stationary
  // vehicle report the support certificate after independent replay passed.
  if (!std::isfinite(result.clearance) && !env.scene->obstacles().empty()) {
    for (std::size_t i = 0; i < env.scene->obstacles().size(); ++i) {
      const auto d = obca::SignedDistance(z.pose(), vehicle, env.scene->obstacles()[i]).signed_distance;
      if (d < result.clearance) {
        result.clearance = d;
        result.obstacle = i;
      }
    }
  }
  result.clear = Clock::now() < deadline;
  if (result.clear) result.status = obca::SweepStatus::Clear;
  return result;
}

}  // namespace planning_control::control::detail
