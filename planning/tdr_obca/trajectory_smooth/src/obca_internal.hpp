#pragma once

#include "planning_control/tdr_obca/trajectory_optimizer.hpp"

namespace planning_control::tdr_obca::detail {

Trajectory BuildWarmStart(const PlanResult& guide, const TrajectoryPoint& start,
                          const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                          const TrajectoryOptimizerConfig& config, std::string& error,
                          PlanningClock::time_point deadline);

// Solves (5) for one obstacle and knot and applies Proposition III.1.
// The returned certificate's signed_distance field is -d.
DualCertificate BuildDualWarmStart(const Pose2d& pose, const VehicleParameters& vehicle,
                                   const ConvexObstacle& obstacle, double beta);

OptimizationResult SolveObca(const Scene& scene, const Trajectory& warm,
                             const TrajectoryPoint& start, const TrajectoryPoint& goal,
                             const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                             PlanningClock::time_point deadline);

}  // namespace planning_control::tdr_obca::detail
