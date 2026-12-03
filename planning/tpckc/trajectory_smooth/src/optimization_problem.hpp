#pragma once

#include "planning_control/tpckc/trajectory_optimizer.hpp"

#include <tuple>

namespace planning_control::tpckc::detail {

enum class Type { A, B };

struct Key {
  std::size_t knot;
  Type type;
  std::size_t obstacle;
  std::size_t vertex;

  bool operator<(const Key& other) const {
    return std::tie(knot, type, obstacle, vertex) <
           std::tie(other.knot, other.type, other.obstacle, other.vertex);
  }
};

struct Constraint {
  Key key;
  Point vertex;  // Vehicle-local for A, obstacle-global for B.
  std::vector<HalfSpace> sides;
  std::vector<double> warm_dual;
};

struct NlpSolution {
  Trajectory trajectory;
  int status = -1;
  double objective = kInfinity;
  double max_dynamic_defect = kInfinity;
};

Trajectory WarmStart(const PlanResult& coarse, const TrajectoryPoint& start,
                     const TrajectoryPoint& goal, const VehicleParameters& vehicle, double hr);

NlpSolution SolveProblem(const Trajectory& warm, const std::vector<Constraint>& constraints,
                         const TrajectoryPoint& start, const TrajectoryPoint& goal,
                         const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                         double trust_region, PlanningClock::time_point deadline);

}  // namespace planning_control::tpckc::detail
