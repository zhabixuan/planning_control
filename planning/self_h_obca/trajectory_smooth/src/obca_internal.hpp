#pragma once

#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

namespace planning_control::self_h_obca::detail {

Trajectory BuildWarmStart(const PlanResult& guide, const TrajectoryPoint& start,
                          const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                          const TrajectoryOptimizerConfig& config);

OptimizationResult SolveObca(const Scene& scene, const Trajectory& warm,
                             const TrajectoryPoint& start, const VehicleParameters& vehicle,
                             const TrajectoryOptimizerConfig& config,
                             PlanningClock::time_point deadline);

}  // namespace planning_control::self_h_obca::detail
