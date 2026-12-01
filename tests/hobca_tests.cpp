#include "planning_control/h_obca/parking_planner.hpp"

#include <iostream>
#include <string_view>
#include <utility>

namespace {

namespace hobca = planning_control::h_obca;
using planning_control::kPi;
using planning_control::Pose2d;
using planning_control::TrajectoryPoint;

void Require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

bool SamePose(Pose2d a, Pose2d b) {
  return std::hypot(a.x - b.x, a.y - b.y) < 1e-8 &&
         std::abs(std::remainder(a.theta - b.theta, 2.0 * kPi)) < 1e-8;
}

void CheckTrajectory(const hobca::OptimizationResult& result, const TrajectoryPoint& start,
                     const TrajectoryPoint& goal, const hobca::TrajectoryOptimizerConfig& config) {
  Require(result.success, result.message + " (IPOPT " + std::to_string(result.solver_status) + ")");
  const auto& path = result.trajectory;
  const auto vehicle = hobca::PaperVehicle();
  const double h = result.step;
  constexpr double tolerance = 2e-6;
  Require(path.size() >= 4 && result.max_constraint_violation <= tolerance,
          "Invalid OBCA solution");
  Require(SamePose(path.front().pose(), start.pose()) && SamePose(path.back().pose(), goal.pose()) &&
              path.front().v == start.v && path.back().v == goal.v,
          "OBCA violated fixed endpoint states");
  Require(h >= config.nominal_step * (1.0 - config.time_variation) - tolerance &&
              h <= config.nominal_step * (1.0 + config.time_variation) + tolerance,
          "OBCA violated the common sampling-time bounds");
  double objective = config.time_weight * h + config.penetration_weight * result.total_penetration_slack;
  Eigen::Vector2d previous(start.phi, start.a);
  for (std::size_t k = 0; k + 1 < path.size(); ++k) {
    const auto& current = path[k];
    const auto& next = path[k + 1];
    const double curvature = std::tan(current.phi) / vehicle.wheelbase;
    const double midpoint_heading = current.theta + h * current.v * curvature / 2.0;
    const double distance = h * (current.v + h * current.a / 2.0);
    Require(std::abs(next.t - current.t - h) < tolerance &&
                std::abs(next.x - current.x - distance * std::cos(midpoint_heading)) < tolerance &&
                std::abs(next.y - current.y - distance * std::sin(midpoint_heading)) < tolerance &&
                std::abs(next.theta - current.theta - distance * curvature) < tolerance &&
                std::abs(next.v - current.v - h * current.a) < tolerance,
            "OBCA violated midpoint RK2 or the common sampling time");
    const Eigen::Vector2d control(current.phi, current.a);
    const Eigen::Vector2d rate = (control - previous) / h;
    Require(current.v >= -config.reverse_speed_limit - tolerance &&
                current.v <= vehicle.max_velocity + tolerance &&
                std::abs(current.phi) <= vehicle.max_steering + tolerance &&
                std::abs(current.a) <= vehicle.max_acceleration + tolerance &&
                std::abs(current.omega - rate.x()) < tolerance &&
                std::abs(rate.x()) <= vehicle.max_steering_rate + tolerance,
            "OBCA violated the parking paper's state or control limits");
    objective += control.dot(config.input_weights * control) + rate.dot(config.input_rate_weights * rate);
    previous = control;
  }
  Require(std::abs(objective - result.objective) < tolerance &&
              std::abs(result.final_time - path.back().t) < tolerance,
          "OBCA objective or maneuver time differs from the paper's formulation");
}

void TestAnalyticExpansion() {
  const Pose2d start{0, 0, 0}, goal{7, 4, 1.1};
  const planning_control::AxisAlignedBox bounds{-20, 20, -20, 20};
  const hobca::Scene scene(bounds, {hobca::ConvexObstacle::FromPolygon(
      {{1.5, 1.5}, {1.7, 1.5}, {1.7, 1.7}, {1.5, 1.7}})});
  const auto vehicle = hobca::PaperVehicle();
  hobca::HybridAStarConfig config;
  config.max_expansions = 1;
  const hobca::HybridAStar search(vehicle, config);
  const auto direct = search.plan(hobca::Scene(bounds, {}), start, goal);
  const auto detour = search.plan(scene, start, goal);
  const auto collides = [&](Pose2d p) { return scene.overlapsVehicle(p, vehicle); };
  Require(direct.success && std::any_of(direct.path.begin(), direct.path.end(), collides),
          "The fixture must obstruct the shortest Reeds–Shepp connection");
  Require(detour.success && detour.expanded_nodes == 1 &&
              SamePose(detour.path.back(), goal) &&
              std::none_of(detour.path.begin(), detour.path.end(), collides),
          "The analytic expansion did not try a feasible alternative Reeds–Shepp word");
}

void TestSignedDistance() {
  const auto vehicle = hobca::PaperVehicle();
  const auto box = hobca::ConvexObstacle::FromPolygon({{5, 2}, {5, 4}, {7, 4}, {7, 2}, {5, 2}});
  const auto dual = hobca::SignedDistance({0, 0, 0}, vehicle, box);
  Require(std::abs(dual.signed_distance - std::hypot(1.3, 1.0)) < 1e-9,
          "The optimal dual certificate must give the Euclidean corner distance");
  hobca::Point normal = hobca::Point::Zero();
  double offset = 0.0;
  for (std::size_t i = 0; i < dual.lambda.size(); ++i) {
    Require(dual.lambda[i] >= 0.0, "The obstacle dual must be nonnegative");
    normal += dual.lambda[i] * box.faces()[i].normal;
    offset += dual.lambda[i] * box.faces()[i].offset;
  }
  Require(std::abs(normal.norm() - 1.0) < 1e-9 &&
              std::abs(dual.mu[0] - dual.mu[2] + normal.x()) < 1e-9 &&
              std::abs(dual.mu[1] - dual.mu[3] + normal.y()) < 1e-9,
          "The dual must satisfy the exact signed distance constraints");
  const double separation = -offset - 3.7 * dual.mu[0] - dual.mu[1] - dual.mu[2] - dual.mu[3];
  Require(std::abs(separation - dual.signed_distance) < 1e-9,
          "The dual variables do not certify the reported separation");

  const hobca::ConvexObstacle curb({{{0, 2}, -1.5}});
  const auto overlap = hobca::SignedDistance({0, 0, 0}, vehicle, curb);
  Require(std::abs(overlap.signed_distance + 0.25) < 1e-9,
          "The certificate must preserve the sign in penetration");
}

void TestOtherObcaFormulations() {
  const auto vehicle = hobca::PaperVehicle();
  hobca::TrajectoryOptimizerConfig config;
  config.time_variation = 0.0;
  config.collision_formulation = hobca::CollisionFormulation::Distance;
  config.input_weights(0, 1) = config.input_weights(1, 0) = 0.01;
  config.input_rate_weights(0, 1) = config.input_rate_weights(1, 0) = -0.02;
  const hobca::Scene road({-10, 10, -10, 10}, {hobca::ConvexObstacle({{{0, 1}, -1.5}})});
  const TrajectoryPoint start{0, 0, 2.0 * kPi}, goal{-3.0, 0, 0};
  const auto reverse = hobca::ParkingPlanner(vehicle, {}, config).plan(road, start, goal);
  Require(reverse.coarse.success && reverse.coarse.directions.back() == -1,
          "Hybrid A* failed a straight reverse connection");
  CheckTrajectory(reverse.optimized, start, goal, config);
  Require(reverse.optimized.collision_free_at_knots && reverse.optimized.step == config.nominal_step,
          "OBCA (15) violated clearance or fixed time");

  const hobca::Scene curb({-10, 10, -10, 10}, {hobca::ConvexObstacle({{{0, 1}, -0.75}})});
  const TrajectoryPoint parked{0, 0, 0};
  const auto stationary = hobca::ParkingPlanner().plan(road, parked, parked);
  CheckTrajectory(stationary.optimized, parked, parked, {});
  Require(stationary.coarse.path.size() == 1, "An identical start and goal needs no search motion");
  const auto hard = hobca::TrajectoryOptimizer().optimize(curb, stationary.coarse, parked, parked);
  Require(!hard.success && hard.trajectory.empty(),
          "Signed-distance OBCA accepted colliding fixed endpoints");

  config.collision_formulation = hobca::CollisionFormulation::MinimumPenetration;
  const auto soft = hobca::TrajectoryOptimizer(vehicle, config).optimize(curb, stationary.coarse, parked, parked);
  CheckTrajectory(soft, parked, parked, config);
  Require(!soft.collision_free_at_knots && std::abs(soft.minimum_signed_distance + 0.25) < 2e-6 &&
              std::abs(soft.total_penetration_slack - 0.25 * soft.trajectory.size()) < 2e-6,
          "OBCA (18) did not report penetration through nonnegative slacks");
}

void TestPaperParking(bool parallel, bool full_grid) {
  const double half_slot = parallel ? 3.0 : 1.3;
  const auto vehicle = hobca::PaperVehicle();
  std::vector<hobca::ConvexObstacle> obstacles;
  obstacles.push_back(hobca::ConvexObstacle({{{1, 0}, -half_slot}, {{0, 1}, 5}}));
  obstacles.push_back(hobca::ConvexObstacle({{{-1, 0}, -half_slot}, {{0, 1}, 5}}));
  obstacles.push_back(hobca::ConvexObstacle({{{0, -1}, -11}}));
  if (parallel) obstacles.push_back(hobca::ConvexObstacle({{{0, 1}, 2.5}}));
  const hobca::Scene scene({-15, 15, -1, 10}, std::move(obstacles));
  hobca::TrajectoryOptimizerConfig config;
  config.nominal_step = parallel ? 0.9 : 0.6;
  const hobca::ParkingPlanner planner(vehicle, {}, config);
  const TrajectoryPoint goal = parallel ? TrajectoryPoint{-1.35, 4, 0}
                                        : TrajectoryPoint{0, 1.3, kPi / 2.0};
  int solved = 0;
  for (double y : {6.5, 8.0, 9.5}) {
    for (int x = -9; x <= 9; ++x) {
      if (!full_grid && (x != -6 || y != 9.5)) continue;
      const TrajectoryPoint start{static_cast<double>(x), y, 0};
      const auto plan = planner.plan(scene, start, goal);
      const auto which = " at start (" + std::to_string(x) + ", " + std::to_string(y) + ")";
      Require(plan.coarse.success, plan.coarse.message + which);
      Require(plan.optimized.success, plan.optimized.message + which);
      CheckTrajectory(plan.optimized, start, goal, config);
      Require(plan.optimized.collision_free_at_knots &&
                  plan.optimized.minimum_signed_distance >= config.minimum_clearance - 2e-6,
              "OBCA violated minimum separation" + which);
      for (const auto& p : plan.optimized.trajectory)
        Require(!scene.overlapsVehicle(p.pose(), vehicle), "Optimized knot in collision" + which);
      ++solved;
    }
  }
  std::cout << (parallel ? "Parallel" : "Reverse") << " parking scenarios passed: " << solved << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const bool full_grid = argc > 1 && std::string_view(argv[1]) == "--paper-grid";
    TestAnalyticExpansion();
    TestSignedDistance();
    TestOtherObcaFormulations();
    TestPaperParking(false, full_grid);
    TestPaperParking(true, full_grid);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
