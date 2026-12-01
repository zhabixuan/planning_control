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
  const auto vehicle = hobca::PaperVehicle(config.paper);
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
  const bool journal = config.paper == hobca::ParkingPaper::Tcst2021;
  const double time_cost = config.time_weight * h * (journal ? path.size() - 1 : 1);
  double objective = time_cost + config.penetration_weight * result.total_penetration_slack;
  Eigen::Vector2d previous(start.phi, start.a);
  for (std::size_t k = 0; k + 1 < path.size(); ++k) {
    const auto& current = path[k];
    const auto& next = path[k + 1];
    const double curvature = std::tan(current.phi) / vehicle.wheelbase;
    const double heading = journal ? current.theta : current.theta + h * current.v * curvature / 2.0;
    const double speed = journal ? current.v : current.v + h * current.a / 2.0;
    const double distance = h * speed;
    Require(std::abs(next.t - current.t - h) < tolerance &&
                std::abs(next.x - current.x - distance * std::cos(heading)) < tolerance &&
                std::abs(next.y - current.y - distance * std::sin(heading)) < tolerance &&
                std::abs(next.theta - current.theta - distance * curvature) < tolerance &&
                std::abs(next.v - current.v - h * current.a) < tolerance,
            "OBCA violated the selected paper's dynamics or the common sampling time");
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

  const hobca::Scene close_curb({-10, 10, -10, 10}, {hobca::ConvexObstacle({{{0, 1}, -1.01}})});
  const auto close = hobca::ParkingPlanner().plan(close_curb, parked, parked);
  CheckTrajectory(close.optimized, parked, parked, {});
  Require(std::abs(close.optimized.minimum_signed_distance - 0.01) < 2e-6,
          "The CDC preset must allow strictly positive clearance below the example's 0.05 m margin");

  config = hobca::TrajectoryOptimizerConfig::Tcst2021(hobca::ParkingManeuver::Reverse,
                                                    hobca::CollisionFormulation::MinimumPenetration);
  config.time_variation = 0.0;
  const auto journal_vehicle = hobca::PaperVehicle(config.paper);
  Require(vehicle.max_acceleration == 0.4 && journal_vehicle.max_acceleration == 1.0,
          "Vehicle acceleration limits must match the respective papers");
  const auto soft = hobca::TrajectoryOptimizer(journal_vehicle, config)
                        .optimize(curb, stationary.coarse, parked, parked);
  CheckTrajectory(soft, parked, parked, config);
  const double expected_slack = (0.25 + 10.0 * config.tolerance) * (soft.trajectory.size() - 1);
  Require(!soft.collision_free_at_knots && std::abs(soft.minimum_signed_distance + 0.25) < 2e-6 &&
              std::abs(soft.total_penetration_slack - expected_slack) < 2e-6,
          "OBCA (18) did not report penetration through nonnegative slacks");
}

bool TestPaperParking(hobca::ParkingManeuver maneuver, bool full_grid,
                      const hobca::TrajectoryOptimizerConfig& config) {
  const bool parallel = maneuver == hobca::ParkingManeuver::Parallel;
  const bool journal = config.paper == hobca::ParkingPaper::Tcst2021;
  const double half_slot = parallel ? 3.0 : 1.3;
  const auto vehicle = hobca::PaperVehicle(config.paper);
  // Use the obstacle faces and endpoint coordinates from the authors' parking examples.
  std::vector<hobca::ConvexObstacle> obstacles;
  obstacles.push_back(hobca::ConvexObstacle({{{1, 0}, -half_slot}, {{0, 1}, 5}}));
  obstacles.push_back(hobca::ConvexObstacle({{{-1, 0}, -half_slot}, {{0, 1}, 5}}));
  obstacles.push_back(hobca::ConvexObstacle({{{0, -1}, -11}}));
  if (parallel) obstacles.push_back(hobca::ConvexObstacle({{{0, 1}, 2.5}}));
  const hobca::Scene scene({-15, 15, 1, 10}, std::move(obstacles),
                           planning_control::AxisAlignedBox{-15, 15, 0, 11});
  const auto planner = hobca::ParkingPlanner::ForPaper(config);
  const TrajectoryPoint goal = parallel ? TrajectoryPoint{-1.35, 4, 0}
                                        : TrajectoryPoint{0, 1.3, kPi / 2.0};
  const char* mode = !journal ? "CDC 2018" :
      config.collision_formulation == hobca::CollisionFormulation::Distance ?
          "TCST 2021 distance" : "TCST 2021 minimum penetration";
  const int x_limit = journal ? 10 : 9;
  const int y_count = journal ? 4 : 3;
  int attempted = 0;
  int solved = 0;
  for (int row = 0; row < y_count; ++row) {
    const double y = 6.5 + 3.0 * row / (y_count - 1);
    for (int x = -x_limit; x <= x_limit; ++x) {
      if (!full_grid && (x != -6 || y != 9.5)) continue;
      ++attempted;
      const TrajectoryPoint start{static_cast<double>(x), y, 0};
      try {
        const auto plan = planner.plan(scene, start, goal);
        Require(plan.coarse.success, plan.coarse.message);
        CheckTrajectory(plan.optimized, start, goal, config);
        Require(plan.optimized.collision_free_at_knots &&
                    plan.optimized.minimum_signed_distance > 0.0 &&
                    plan.optimized.total_penetration_slack <= 2e-6,
                "OBCA violated strict separation or used penetration slack");
        for (const auto& p : plan.optimized.trajectory)
          Require(!scene.overlapsVehicle(p.pose(), vehicle), "Optimized knot in collision");
        ++solved;
      } catch (const std::exception& error) {
        std::cerr << mode << ' ' << (parallel ? "parallel" : "reverse") << " at (" << x << ", "
                  << y << "): " << error.what() << '\n';
      }
    }
  }
  std::cout << mode << ' ' << (parallel ? "parallel" : "reverse") << " parking scenarios passed: "
            << solved << '/' << attempted << '\n';
  return solved == attempted;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const bool full_grid = argc > 1 && std::string_view(argv[1]) == "--paper-grid";
    TestAnalyticExpansion();
    TestSignedDistance();
    TestOtherObcaFormulations();
    using Config = hobca::TrajectoryOptimizerConfig;
    using Formulation = hobca::CollisionFormulation;
    using Maneuver = hobca::ParkingManeuver;
    bool passed = true;
    for (const auto maneuver : {Maneuver::Reverse, Maneuver::Parallel}) {
      passed &= TestPaperParking(maneuver, full_grid, Config::Cdc2018(maneuver));
      passed &= TestPaperParking(maneuver, full_grid, Config::Tcst2021(maneuver));
      passed &= TestPaperParking(maneuver, full_grid,
                                 Config::Tcst2021(maneuver, Formulation::MinimumPenetration));
    }
    if (!passed) return 1;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
