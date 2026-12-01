#include "planning_control/parking_planner.hpp"
#include "planning_control/artificial_reference_nmpc.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main() {
  using namespace planning_control;
  const VehicleParameters vehicle;
  Require(std::abs(vehicle.front_disc_offset() - 2.58775) < 1e-6,
          "front disc offset does not match paper Eq. (12)");
  Require(std::abs(vehicle.rear_disc_offset() - 0.24325) < 1e-6,
          "rear disc offset does not match paper Eq. (12)");

  OccupancyGrid map(100, 70, 0.25);
  HybridAStarConfig search_config;
  search_config.max_expansions = 50000;
  HybridAStar search(map, vehicle, search_config);
  const Pose2d start{3.0, 3.0, 0.0}, goal{18.0, 12.0, 0.5};
  const auto coarse = search.plan(start, goal);
  Require(coarse.success, "Hybrid A* failed in empty map");
  Require(coarse.path.size() > 2, "Hybrid A* output is too short");
  for (const auto& p : coarse.path)
    Require(!map.vehicleCollision(p, vehicle), "Hybrid A* path collides");

  TrajectoryOptimizerConfig optimizer_config;
  optimizer_config.finite_elements = 8;
  optimizer_config.max_outer_iterations = 1;
  optimizer_config.max_inner_iterations = 20;
  optimizer_config.penalty_weight = 1e5;  // quick smoke test; production default is Table I.
  optimizer_config.corridor_limit = 2.0;
  TrajectoryOptimizer optimizer(map, vehicle, optimizer_config);
  Trajectory reference(9);
  for (int i = 0; i <= 8; ++i) {
    reference[static_cast<std::size_t>(i)].x = 3.0 + i;
    reference[static_cast<std::size_t>(i)].y = 3.0;
  }
  const auto corridors = optimizer.buildCorridors(reference);
  Require(corridors.size() == 8, "Algorithm 2 returned wrong corridor count");
  for (const auto& c : corridors) {
    Require(c.front.valid(), "invalid front-disc corridor");
    Require(c.rear.valid(), "invalid rear-disc corridor");
  }

  // Improvement 1 regression: the conservative rear disc sees this obstacle,
  // while the exact rectangle has 0.1 m of lateral clearance.  Corridor
  // construction must recover with local exact geometry instead of throwing.
  OccupancyGrid narrow_map(160, 120, 0.1);
  const Pose2d narrow_pose{5.0, 5.0, 0.0};
  int obstacle_x = 0, obstacle_y = 0;
  Require(narrow_map.worldToGrid(
              narrow_pose.x + vehicle.rear_disc_offset(),
              narrow_pose.y + vehicle.width * 0.5 + 0.10,
              &obstacle_x, &obstacle_y),
          "failed to place hybrid-geometry regression obstacle");
  narrow_map.setOccupied(obstacle_x, obstacle_y);
  Require(narrow_map.vehicleCollision(narrow_pose, vehicle),
          "regression obstacle should collide with the conservative discs");
  Require(!narrow_map.vehicleRectangleCollision(narrow_pose, vehicle),
          "regression obstacle should not collide with the exact rectangle");
  TrajectoryOptimizerConfig hybrid_config;
  hybrid_config.finite_elements = 2;
  hybrid_config.corridor_limit = 1.0;
  TrajectoryOptimizer hybrid_optimizer(narrow_map, vehicle, hybrid_config);
  Trajectory narrow_reference(3);
  for (auto& q : narrow_reference) {
    q.x = narrow_pose.x; q.y = narrow_pose.y; q.theta = narrow_pose.theta;
  }
  const auto hybrid_corridors = hybrid_optimizer.buildCorridors(narrow_reference);
  Require(hybrid_corridors.size() == 2,
          "hybrid corridor recovery returned wrong corridor count");
  Require(hybrid_corridors.front().exact_geometry,
          "two-disc false positive did not trigger exact geometry");

  // Improvement 3 regression: both endpoint rectangles are collision-free,
  // but the rotating rectangle sweeps across the obstacle between them.
  OccupancyGrid swept_map(300, 300, 0.05);
  const Pose2d rotation_center{7.0, 7.0, 0.0};
  Require(swept_map.worldToGrid(
              rotation_center.x + vehicle.wheelbase +
                  vehicle.front_overhang - 0.10,
              rotation_center.y, &obstacle_x, &obstacle_y),
          "failed to place swept-collision regression obstacle");
  swept_map.setOccupied(obstacle_x, obstacle_y);
  Trajectory swept_trajectory(2);
  swept_trajectory[0].x = rotation_center.x;
  swept_trajectory[0].y = rotation_center.y;
  swept_trajectory[0].theta = -0.5;
  swept_trajectory[0].t = 0.0;
  swept_trajectory[1] = swept_trajectory[0];
  swept_trajectory[1].theta = 0.5;
  swept_trajectory[1].t = 1.0;
  Require(!swept_map.vehicleRectangleCollision(
              swept_trajectory.front().pose(), vehicle) &&
              !swept_map.vehicleRectangleCollision(
                  swept_trajectory.back().pose(), vehicle),
          "swept-collision regression endpoints must be collision-free");
  TrajectoryOptimizerConfig swept_config;
  swept_config.finite_elements = 2;
  swept_config.max_finite_elements = 8;
  TrajectoryOptimizer swept_optimizer(swept_map, vehicle, swept_config);
  const auto swept_report =
      swept_optimizer.validateSweptTrajectory(swept_trajectory);
  Require(!swept_report.collision_free &&
              swept_report.collision_intervals == 1,
          "continuous swept validator missed an inter-knot collision");
  Require(swept_report.checked_samples > 2,
          "continuous swept validator did not adaptively sample rotation");

  PlanResult straight;
  straight.success = true;
  for (int i = 0; i <= 18; ++i) {
    straight.path.push_back({3.0 + 0.5 * i, 3.0, 0.0});
    straight.directions.push_back(1);
  }
  TrajectoryPoint initial, terminal;
  initial.x = 3.0; initial.y = 3.0;
  terminal.x = 12.0; terminal.y = 3.0;
  optimizer_config.finite_elements = 10;
  optimizer_config.max_outer_iterations = 4;
  optimizer_config.max_inner_iterations = 100;
  optimizer_config.penalty_weight = 1e7;
  optimizer_config.infeasibility_tolerance = 1e-5;
  TrajectoryOptimizer straight_optimizer(map, vehicle, optimizer_config);
  const auto optimized = straight_optimizer.optimize(straight, initial, terminal);
  Require(optimized.success, "paper OCP smoke test failed");
  Require(optimized.converged, "Algorithm 3 did not reach epsilon_tol");
  Require(optimized.returned_feasible_archive &&
              optimized.feasible_archive_updates > 0,
          "improvement 4 did not preserve and return a feasible archive");
  Require(optimized.residual_history.size() ==
              optimized.penalty_weight_history.size() &&
              !optimized.residual_history.empty(),
          "improvement 4 residual/penalty histories are incomplete");
  Require(optimized.residuals.dynamic <
              optimizer_config.balanced_residual_tolerance &&
              optimized.residuals.disc_geometry <
                  optimizer_config.balanced_residual_tolerance &&
              optimized.residuals.terminal <
                  optimizer_config.balanced_residual_tolerance &&
              optimized.residuals.exact_geometry <
                  optimizer_config.balanced_residual_tolerance &&
              optimized.residuals.swept == 0.0,
          "improvement 4 archived a trajectory with a failed residual class");
  Require(std::isfinite(optimized.infeasibility) &&
              optimized.infeasibility < optimizer_config.infeasibility_tolerance,
          "reported infeasibility violates the configured tolerance");
  Require(optimized.trajectory.size() == 11, "optimizer returned wrong knot count");
  Require(optimized.continuous_collision_free,
          "straight trajectory failed continuous swept validation");
  Require(std::abs(optimized.trajectory.front().x - initial.x) < 1e-9,
          "initial boundary condition was not enforced");
  Require(std::abs(optimized.trajectory.back().x - terminal.x) < 1e-9,
          "terminal boundary condition was not enforced");
  for (const auto& q : optimized.trajectory)
    Require(!map.vehicleCollision(q.pose(), vehicle), "optimized trajectory collides");

  // Paper Eq. (3): exact zero-order-hold discretization.
  const Pose2d propagated = ArtificialReferenceNmpc::propagate(
      {0.0, 0.0, 0.0}, {0.3, 0.1, 0.0}, 0.1);
  Require(std::abs(propagated.x - 0.299995 * 0.1) < 2e-6,
          "NMPC exact-discretization x update is wrong");
  Require(std::abs(propagated.y - 0.00014999875) < 2e-6,
          "NMPC exact-discretization y update is wrong");
  Require(std::abs(propagated.theta - 0.01) < 1e-12,
          "NMPC exact-discretization heading update is wrong");

  // Problem (7) smoke test: actual and artificial sequences are optimized
  // jointly and no terminal constraint is imposed.
  ArtificialReferenceNmpcConfig nmpc_config;
  nmpc_config.prediction_horizon = 4;
  nmpc_config.max_iterations = 50;
  ArtificialReferenceNmpc nmpc({}, vehicle, nmpc_config);
  std::vector<NmpcReference> horizon(5);
  for (std::size_t i = 0; i < horizon.size(); ++i) {
    horizon[i].pose = {0.03 * static_cast<double>(i), 0.0, 0.0};
    horizon[i].linear_velocity = i + 1 == horizon.size() ? 0.0 : 0.3;
  }
  const auto control_solution = nmpc.solve({0.0, 0.0, 0.0}, horizon);
  Require(control_solution.success, "artificial-reference NMPC smoke test failed");
  Require(control_solution.predicted_states.size() == horizon.size(),
          "NMPC returned wrong predicted-state count");
  Require(control_solution.artificial_references.size() == horizon.size(),
          "NMPC returned wrong artificial-reference count");
  Require(std::abs(control_solution.control.linear_velocity) <=
              nmpc_config.max_linear_velocity + 1e-7,
          "NMPC violated the paper's velocity bound");

  ConvexObstacle distant_box;
  distant_box.vertices = {{5.0, -1.0, 0.0}, {6.0, -1.0, 0.0},
                          {6.0, 1.0, 0.0}, {5.0, 1.0, 0.0}};
  nmpc_config.derivative_test = true;
  ArtificialReferenceNmpc constrained_nmpc({distant_box}, vehicle, nmpc_config);
  const auto constrained_solution = constrained_nmpc.solve({0.0, 0.0, 0.0}, horizon);
  Require(constrained_solution.success,
          "dual collision-constraint NMPC smoke test failed");
  Require(constrained_solution.minimum_predicted_clearance >=
              nmpc_config.safety_distance - 1e-4,
          "NMPC predicted trajectory violated explicit clearance");
  std::cout << "planning_control tests passed\n";
  return 0;
}
