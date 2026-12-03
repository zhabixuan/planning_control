#include "planning_control/tdr_obca/trajectory_optimizer.hpp"

#include "../../src/validation.hpp"
#include "obca_internal.hpp"

namespace planning_control::tdr_obca {
namespace {

bool Matches(const Pose2d& a, const TrajectoryPoint& b) {
  const double heading_difference = std::remainder(a.theta, 2.0 * kPi) -
                                    std::remainder(b.theta, 2.0 * kPi);
  return std::hypot(a.x - b.x, a.y - b.y) <= 1e-6 &&
         std::abs(std::remainder(heading_difference, 2.0 * kPi)) <= 1e-6;
}

}  // namespace

TrajectoryOptimizer::TrajectoryOptimizer(VehicleParameters vehicle, TrajectoryOptimizerConfig config)
    : vehicle_(vehicle), config_(config) {
  detail::ValidateVehicle(vehicle_);
  if (!detail::Positive(config_.time_step) || !std::isfinite(config_.horizon_ratio) ||
      config_.horizon_ratio < 1.2 || config_.horizon_ratio > 1.5 ||
      !detail::Positive(config_.reverse_speed_limit) ||
      !detail::Positive(config_.temporal_jerk_limit) ||
      !detail::Positive(config_.temporal_distance_weight) ||
      !detail::Nonnegative(config_.temporal_acceleration_weight) ||
      !detail::Positive(config_.temporal_jerk_weight) ||
      !detail::Nonnegative(config_.state_weight) ||
      !detail::Nonnegative(config_.state_difference_weight) ||
      !detail::Nonnegative(config_.input_weight) ||
      !detail::Nonnegative(config_.input_difference_weight) ||
      !detail::Positive(config_.terminal_weight) || !detail::Positive(config_.clearance_weight) ||
      !detail::Positive(config_.strict_slack_epsilon) ||
      config_.max_iterations <= 0 || !detail::Positive(config_.tolerance)) {
    throw std::invalid_argument("Invalid TDR-OBCA optimizer configuration");
  }
}

OptimizationResult TrajectoryOptimizer::optimize(const Scene& scene, const PlanResult& guide,
                                                 const TrajectoryPoint& start,
                                                 const TrajectoryPoint& goal,
                                                 PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  OptimizationResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Planning deadline reached";
    return result;
  }
  const auto valid_state = [&](const TrajectoryPoint& p) {
    return detail::FinitePose(p.pose()) && scene.bounds().contains(p.x, p.y) &&
           std::isfinite(p.v) && p.v >= -config_.reverse_speed_limit && p.v <= vehicle_.max_velocity;
  };
  if (!valid_state(start) || !valid_state(goal) ||
      !std::isfinite(start.phi) || !std::isfinite(start.a)) {
    result.message = "Invalid TDR-OBCA start or goal state";
    return result;
  }
  if (scene.overlapsVehicle(start.pose(), vehicle_)) {
    result.message = "The fixed TDR-OBCA initial pose is in collision";
    return result;
  }
  if (!guide.success || guide.path.empty() ||
      !std::all_of(guide.path.begin(), guide.path.end(), detail::FinitePose) ||
      !Matches(guide.path.front(), start) || !Matches(guide.path.back(), goal) ||
      (!guide.directions.empty() &&
       (guide.directions.size() != guide.path.size() ||
        !std::all_of(guide.directions.begin(), guide.directions.end(),
                     [](int gear) { return gear == -1 || gear == 1; })))) {
    result.message = "TDR-OBCA requires a finite coarse path connecting the supplied poses";
    return result;
  }
  const auto warm = detail::BuildWarmStart(guide, start, goal, vehicle_, config_, result.message,
                                          deadline);
  if (warm.empty()) return result;
  return detail::SolveObca(scene, warm, start, goal, vehicle_, config_, deadline);
}

}  // namespace planning_control::tdr_obca
