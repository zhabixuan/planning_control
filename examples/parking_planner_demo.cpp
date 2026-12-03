#include "planning_control/parking_planner.hpp"

#include <cmath>
#include <iostream>

int main() {
  using namespace planning_control;
  OccupancyGrid map(140, 100, 0.2, 0.0, 0.0);
  // An irregular L-shaped obstacle; callers can populate cells from any map source.
  for (int y = 25; y < 70; ++y)
    for (int x = 55; x < 65; ++x) map.setOccupied(x, y);
  for (int y = 60; y < 70; ++y)
    for (int x = 55; x < 100; ++x) map.setOccupied(x, y);

  TrajectoryPoint start, goal;
  start.x = 3.0; start.y = 3.0; start.theta = 0.0;
  goal.x = 21.0; goal.y = 15.0; goal.theta = kPi / 2.0;

  TrajectoryOptimizerConfig optimization;
  optimization.ipopt_print_level = 0;
  ParkingPlanner planner(map, WithTpcapCompetitionLimits(), HybridAStarConfig{}, optimization);
  const auto result = planner.plan(start, goal);
  std::cout << "coarse success=" << result.coarse.success
            << " points=" << result.coarse.path.size()
            << " expanded=" << result.coarse.expanded_nodes << '\n';
  std::cout << "optimization success=" << result.optimized.success
            << " converged=" << result.optimized.converged
            << " iterations=" << result.optimized.outer_iterations
            << " solver_status=" << result.optimized.solver_status
            << " infeasibility=" << result.optimized.infeasibility
            << " final_time=" << result.optimized.final_time << '\n';
  if (!result.optimized.success) std::cerr << result.optimized.message << '\n';
  return result.optimized.success ? 0 : 1;
}
