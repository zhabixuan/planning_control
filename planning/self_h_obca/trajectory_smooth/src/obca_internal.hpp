#pragma once

#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

#include <map>
#include <set>

namespace planning_control::self_h_obca::detail {

using ObstacleKey = std::pair<std::size_t, std::size_t>;
using ObstacleKeys = std::set<ObstacleKey>;

struct Multipliers {
  std::vector<double> lower, upper, rows;
};

struct ObstacleWarmStart {
  Pose2d pose;
  std::vector<double> geometry;
  Multipliers ipopt;
};

struct NlpWarmStart {
  double step = 0.0;
  Multipliers physical;
  std::map<ObstacleKey, ObstacleWarmStart> obstacles;
};

struct NlpResult {
  OptimizationResult result;
  ObstacleRoundReport report;
  NlpWarmStart warm;
};

struct TemporalSeed {
  Trajectory knots;
  std::vector<int> gears;  // One direction per interval.
  std::vector<double> durations;
};

TemporalSeed BuildTemporalSeed(const Scene& scene, const PlanResult& guide,
                               const TrajectoryPoint& start, const TrajectoryPoint& goal,
                               const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                               PlanningClock::time_point deadline, bool retime = false);

Trajectory BuildWarmStart(const PlanResult& guide, const TrajectoryPoint& start,
                          const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                          const TrajectoryOptimizerConfig& config);

NlpResult SolveObca(const Scene& scene, const Trajectory& guess,
                    const TrajectoryPoint& start, const VehicleParameters& vehicle,
                    const TrajectoryOptimizerConfig& config, const ObstacleKeys& keys,
                    const std::vector<double>& nominal_steps, const ObstacleKeys& refinement_keys,
                    const std::vector<int>& gears, bool local_time,
                    const Trajectory* trust_center, const NlpWarmStart* previous,
                    PlanningClock::time_point deadline);

OptimizationResult SolveWithObstacleConstraints(
    const Scene& scene, const Trajectory& warm, const TrajectoryPoint& start,
    const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
    const std::vector<double>& nominal_steps, const ObstacleKeys& required_keys,
    const std::vector<int>& gears, bool local_time,
    ObstacleKeys& active,
    PlanningClock::time_point deadline);

OptimizationResult SolveOnMesh(const Scene& scene, Trajectory warm, const TrajectoryPoint& start,
                               const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                               const TrajectoryOptimizerConfig& config,
                               PlanningClock::time_point deadline, std::vector<int> gears = {});

}  // namespace planning_control::self_h_obca::detail
