#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

#include "../../src/validation.hpp"
#include "../../src/geometry.hpp"
#include "obca_internal.hpp"

namespace planning_control::self_h_obca {
namespace {

bool Matches(const Pose2d& a, const TrajectoryPoint& b) {
  const double heading_difference = std::remainder(a.theta, 2.0 * kPi) -
                                    std::remainder(b.theta, 2.0 * kPi);
  return std::hypot(a.x - b.x, a.y - b.y) <= 1e-6 &&
         std::abs(std::remainder(heading_difference, 2.0 * kPi)) <= 1e-6;
}

bool IsPositiveSemidefinite(const Eigen::Matrix2d& weights) {
  return weights.allFinite() && weights(0, 1) == weights(1, 0) &&
         weights(0, 0) >= 0.0 && weights(1, 1) >= 0.0 &&
         std::abs(weights(0, 1)) <= std::sqrt(weights(0, 0)) * std::sqrt(weights(1, 1));
}

}  // namespace

TrajectoryOptimizerConfig TrajectoryOptimizerConfig::Cdc2018(ParkingManeuver maneuver) {
  TrajectoryOptimizerConfig config;
  config.mesh_mode = MeshMode::Paper;
  config.reverse_speed_limit = 1.0;
  config.nominal_step = maneuver == ParkingManeuver::Reverse ? 0.6 : 0.9;
  return config;
}

TrajectoryOptimizerConfig TrajectoryOptimizerConfig::Tcst2021(ParkingManeuver maneuver,
                                                              CollisionFormulation formulation) {
  if (formulation != CollisionFormulation::Distance &&
      formulation != CollisionFormulation::MinimumPenetration)
    throw std::invalid_argument("TCST parking supports distance and minimum penetration");
  auto config = Cdc2018(maneuver);
  config.paper = ParkingPaper::Tcst2021;
  config.collision_formulation = formulation;
  config.input_weights(1, 1) = 0.5;
  return config;
}

TrajectoryOptimizer::TrajectoryOptimizer(VehicleParameters vehicle, TrajectoryOptimizerConfig config)
    : vehicle_(vehicle), config_(config) {
  detail::ValidateVehicle(vehicle_);
  if (!detail::Positive(config_.nominal_step) || !detail::Nonnegative(config_.time_variation) ||
      config_.time_variation >= 1.0 || config_.downsample_stride == 0 ||
      !detail::Positive(config_.warm_start_acceleration) ||
      !detail::Positive(config_.reverse_speed_limit) || !detail::Nonnegative(config_.minimum_clearance) ||
      !detail::Nonnegative(config_.time_weight) || !detail::Nonnegative(config_.penetration_weight) ||
      config_.max_iterations <= 0 || !detail::Positive(10.0 * config_.tolerance) ||
      !detail::Nonnegative(config_.screening_distance) ||
      !detail::Positive(config_.trust_translation) || !detail::Positive(config_.trust_heading) ||
      !detail::Nonnegative(config_.activation_distance) ||
      !detail::Nonnegative(config_.propagation_time) || config_.max_sparse_rounds <= 0 ||
      !detail::Positive(config_.minimum_step) || config_.uniform_subdivisions == 0 ||
      !detail::Nonnegative(config_.refinement_clearance_buffer) ||
      (config_.mesh_mode != MeshMode::Paper &&
       config_.minimum_step > config_.nominal_step / config_.uniform_subdivisions *
                                  (1.0 + config_.time_variation)))
    throw std::invalid_argument("Invalid H-OBCA optimizer configuration");
  if (!IsPositiveSemidefinite(config_.input_weights) ||
      !IsPositiveSemidefinite(config_.input_rate_weights))
    throw std::invalid_argument("H-OBCA weight matrices must be positive semidefinite");
}

OptimizationResult TrajectoryOptimizer::optimize(const Scene& scene, const PlanResult& guide,
                                                 const TrajectoryPoint& start,
                                                 const TrajectoryPoint& goal,
                                                 PlanningClock::time_point deadline) const {
  const auto began = PlanningClock::now();
  deadline = CapPlanningDeadline(deadline);
  OptimizationResult result;
  if (PlanningClock::now() >= deadline) {
    result.failure = OptimizationFailure::Input;
    result.message = "Planning deadline reached";
    return result;
  }
  const auto valid_state = [&](const TrajectoryPoint& p) {
    return detail::FinitePose(p.pose()) && scene.bounds().contains(p.x, p.y) &&
           std::isfinite(p.v) && p.v >= -config_.reverse_speed_limit && p.v <= vehicle_.max_velocity;
  };
  if (!valid_state(start) || !valid_state(goal) ||
      !std::isfinite(start.phi) || !std::isfinite(start.a)) {
    result.failure = OptimizationFailure::Input;
    result.message = "Invalid H-OBCA start or goal state";
    return result;
  }
  if (!guide.success || guide.path.empty() ||
      !std::all_of(guide.path.begin(), guide.path.end(), detail::FinitePose) ||
      !Matches(guide.path.front(), start) || !Matches(guide.path.back(), goal)) {
    result.failure = OptimizationFailure::Input;
    result.message = "H-OBCA requires a finite coarse path connecting the supplied poses";
    return result;
  }
  const bool soft = config_.collision_formulation == CollisionFormulation::MinimumPenetration;
  if (!soft) {
    const detail::ObstacleIndex index(scene);
    const double clearance = std::min(index.clearance(detail::VehicleRectangle(start.pose(), vehicle_)),
                                      index.clearance(detail::VehicleRectangle(goal.pose(), vehicle_)));
    const double required = std::max(10.0 * config_.tolerance, config_.minimum_clearance);
    if (clearance < required - 2.0 * config_.tolerance) {
      result.failure = OptimizationFailure::Input;
      result.message = "A fixed endpoint does not meet the OBCA clearance requirement";
      return result;
    }
  }
  if (!soft && config_.mesh_mode != MeshMode::Paper &&
      config_.warm_start_mode != WarmStartMode::Legacy && guide.path.size() > 1 &&
      !(Matches(start.pose(), goal) && std::all_of(guide.path.begin(), guide.path.end(),
          [&](const Pose2d& pose) { return Matches(pose, start); }))) {
    const bool hard_gears = config_.warm_start_mode == WarmStartMode::GearJerkHard;
    const auto solve = [&](bool retime, PlanningClock::time_point cutoff) {
      auto seed = detail::BuildTemporalSeed(scene, guide, start, goal, vehicle_, config_, cutoff, retime);
      if (seed.knots.empty()) {
        OptimizationResult failed;
        failed.failure = OptimizationFailure::TimeSeed;
        failed.message = "Could not time-parameterize the guide's gear segments";
        return failed;
      }
      if (!hard_gears) seed.gears.clear();
      auto solved = detail::SolveOnMesh(scene, std::move(seed.knots), start, goal, vehicle_, config_,
                                       cutoff, std::move(seed.gears));
      solved.guide_switches = seed.durations.size() - 1;
      solved.seed_segment_durations = std::move(seed.durations);
      return solved;
    };
    // Reserve time for one longer, denser time grid on the very same guide.
    // Recovery keeps every stop and applies the same hard constraints.
    result = solve(false, hard_gears ? began + (deadline - began) * 2 / 3 : deadline);
    if (hard_gears && !result.success && PlanningClock::now() < deadline) {
      auto recovered = solve(true, deadline);
      ++recovered.temporal_retries;
      recovered.obstacle_rounds.insert(recovered.obstacle_rounds.begin(), result.obstacle_rounds.begin(),
                                       result.obstacle_rounds.end());
      recovered.screening_seconds += result.screening_seconds;
      recovered.node_check_seconds += result.node_check_seconds;
      result = std::move(recovered);
    }
  } else {
    auto warm = detail::BuildWarmStart(guide, start, goal, vehicle_, config_);
    result = detail::SolveOnMesh(scene, std::move(warm), start, goal, vehicle_, config_, deadline);
  }
  if (result.success && result.replay.success)
    result.first_delivery_seconds = std::chrono::duration<double>(PlanningClock::now() - began).count();
  return result;
}

}  // namespace planning_control::self_h_obca
