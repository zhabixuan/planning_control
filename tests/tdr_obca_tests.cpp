#include "planning_control/tdr_obca/parking_planner.hpp"

#include "../planning/tdr_obca/trajectory_smooth/src/obca_internal.hpp"

#include <iostream>
#include <string_view>

namespace {

namespace tdr = planning_control::tdr_obca;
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

Eigen::Vector4d State(const TrajectoryPoint& p) { return {p.x, p.y, p.theta, p.v}; }

tdr::TrajectoryOptimizerConfig PaperOptimizerConfig() {
  tdr::TrajectoryOptimizerConfig config;
  config.reverse_speed_limit = 1.0;
  return config;
}

void CheckTrajectory(const tdr::Scene& scene, const tdr::OptimizationResult& result,
                     const TrajectoryPoint& start, const TrajectoryPoint& goal,
                     const tdr::TrajectoryOptimizerConfig& config) {
  Require(result.success, result.message + " (IPOPT " + std::to_string(result.solver_status) + ")");
  const auto& path = result.trajectory;
  const auto vehicle = tdr::PaperVehicle();
  const double h = config.time_step;
  const double tolerance = 2.0 * config.tolerance;
  Require(path.size() >= 2 && result.max_constraint_violation <= tolerance && result.step == h,
          "Invalid TDR-OBCA solution");
  Require(SamePose(path.front().pose(), start.pose()) && path.front().v == start.v,
          "TDR-OBCA violated the fixed initial state");

  auto target = State(goal);
  target[2] = path.back().theta + std::remainder(goal.theta - path.back().theta, 2.0 * kPi);
  double objective = config.terminal_weight * (State(path.back()) - target).squaredNorm() -
                     config.clearance_weight * result.total_certified_clearance;
  double max_possible_clearance = 0.0;
  Eigen::Vector2d previous(start.phi, start.a);
  for (std::size_t k = 0; k < path.size(); ++k) {
    const auto& current = path[k];
    Require(scene.bounds().contains(current.x, current.y) &&
                !scene.overlapsVehicle(current.pose(), vehicle) &&
                current.v >= -config.reverse_speed_limit - tolerance &&
                current.v <= vehicle.max_velocity + tolerance,
            "TDR-OBCA violated the state limits or a knot is in collision");
    if (k > 0) {
      for (const auto& obstacle : scene.obstacles())
        max_possible_clearance += tdr::SignedDistance(current.pose(), vehicle, obstacle).signed_distance;
    }
    if (k + 1 == path.size()) break;
    const auto& next = path[k + 1];
    Require(std::abs(next.t - current.t - h) < tolerance &&
                std::abs(next.x - current.x - h * current.v * std::cos(current.theta)) < tolerance &&
                std::abs(next.y - current.y - h * current.v * std::sin(current.theta)) < tolerance &&
                std::abs(next.theta - current.theta -
                         h * current.v * std::tan(current.phi) / vehicle.wheelbase) < tolerance &&
                std::abs(next.v - current.v - h * current.a) < tolerance,
            "TDR-OBCA violated Eq. (2)");
    const Eigen::Vector2d control(current.phi, current.a);
    const Eigen::Vector2d change = control - previous;
    Require(std::abs(current.phi) <= vehicle.max_steering + tolerance &&
                std::abs(current.a) <= vehicle.max_acceleration + tolerance &&
                std::abs(current.omega - change.x() / h) < tolerance &&
                std::abs(current.omega) <= vehicle.max_steering_rate + tolerance,
            "TDR-OBCA violated the control or steering rate limits");
    objective += config.state_weight * State(next).squaredNorm() +
                 config.state_difference_weight * (State(next) - State(current)).squaredNorm() +
                 config.input_weight * control.squaredNorm() +
                 config.input_difference_weight * change.squaredNorm();
    previous = control;
  }
  const double clearance_tolerance = tolerance * path.size() * scene.obstacles().size() + tolerance;
  Require(result.collision_free_at_knots && result.total_certified_clearance >= 0.0 &&
              std::abs(result.total_certified_clearance - max_possible_clearance) < clearance_tolerance,
          "TDR-OBCA Eq. (9) did not maximize negative separation slacks");
  Require(std::abs(objective - result.objective) < tolerance &&
              std::abs(result.final_time - path.back().t) < tolerance,
          "TDR-OBCA objective or maneuver time disagrees with Eq. (8)");
}

void TestAnalyticExpansion() {
  const Pose2d start{0, 0, 0}, goal{7, 4, 1.1};
  const planning_control::AxisAlignedBox bounds{-20, 20, -20, 20};
  const tdr::Scene scene(bounds, {tdr::ConvexObstacle::FromPolygon(
      {{1.5, 1.5}, {1.7, 1.5}, {1.7, 1.7}, {1.5, 1.7}})});
  auto vehicle = tdr::PaperVehicle();
  vehicle.wheelbase = 2.7;
  vehicle.front_overhang = 1.0;
  vehicle.rear_overhang = 1.0;
  vehicle.width = 2.0;
  vehicle.max_steering = 0.6;
  tdr::HybridAStarConfig config;
  config.max_expansions = 1;
  const tdr::HybridAStar search(vehicle, config);
  const auto direct = search.plan(tdr::Scene(bounds, {}), start, goal);
  const auto detour = search.plan(scene, start, goal);
  const auto collides = [&](Pose2d p) { return scene.overlapsVehicle(p, vehicle); };
  Require(direct.success && std::any_of(direct.path.begin(), direct.path.end(), collides),
          "The fixture must obstruct the shortest Reeds–Shepp connection");
  Require(detour.success && detour.expanded_nodes == 1 &&
              SamePose(detour.path.back(), goal) &&
              std::none_of(detour.path.begin(), detour.path.end(), collides),
          "The analytic expansion did not try a feasible alternative Reeds–Shepp word");
}

void TestDualQP() {
  const auto vehicle = tdr::PaperVehicle();
  const auto box = tdr::ConvexObstacle::FromPolygon({{5, 2}, {5, 4}, {7, 4}, {7, 2}, {5, 2}});
  const Pose2d pose{0, 0, 0};
  const double front = vehicle.wheelbase + vehicle.front_overhang;
  const double half_width = vehicle.width / 2.0;
  const double distance = std::hypot(5.0 - front, 2.0 - half_width);
  for (double beta : {0.1, 4.0}) {
    const auto dual = tdr::detail::BuildDualWarmStart(pose, vehicle, box, beta);
    const double expected_norm = std::min(1.0, beta * distance / 2.0);
    tdr::Point normal = tdr::Point::Zero();
    double offset = 0.0;
    for (std::size_t i = 0; i < dual.lambda.size(); ++i) {
      Require(dual.lambda[i] >= 0.0, "The obstacle dual must be nonnegative");
      normal += dual.lambda[i] * box.faces()[i].normal;
      offset += dual.lambda[i] * box.faces()[i].offset;
    }
    const double separation = -offset - front * dual.mu[0] - half_width * dual.mu[1] -
                              vehicle.rear_overhang * dual.mu[2] - half_width * dual.mu[3];
    Require(std::abs(normal.norm() - expected_norm) < 1e-9 &&
                std::abs(dual.mu[0] - dual.mu[2] + normal.x()) < 1e-9 &&
                std::abs(dual.mu[1] - dual.mu[3] + normal.y()) < 1e-9 &&
                std::abs(separation - dual.signed_distance) < 1e-9 &&
                std::abs(separation - expected_norm * distance) < 1e-9,
            "TDR-OBCA Eq. (5) or Proposition III.1 has an incorrect scale or slack");
  }
}

void TestTemporalQP() {
  const auto vehicle = tdr::PaperVehicle();
  const TrajectoryPoint start{0, 0, 0}, goal{1, 0, 0};
  const auto config = PaperOptimizerConfig();
  planning_control::PlanResult guide;
  guide.success = true;
  guide.path = {{0, 0, 0}, {2, 0, 0}, {1, 0, 0}};
  guide.directions = {1, 1, -1};
  std::string error;
  const auto warm = tdr::detail::BuildWarmStart(guide, start, goal, vehicle, config, error,
                                              planning_control::CapPlanningDeadline());
  const std::size_t cusp = 9;
  const double h = config.time_step;
  Require(warm.size() == 16 && SamePose(warm[cusp].pose(), guide.path[1]) &&
              std::abs(warm[cusp].v) < 1e-9 && warm.back().t == 15.0 * h,
          "TDR-OBCA temporal horizon or zero-speed gear switch is wrong: " + error);
  double previous_acceleration = 0.0;
  for (std::size_t k = 0; k + 1 < warm.size(); ++k) {
    const auto& p = warm[k];
    const auto& q = warm[k + 1];
    const double next_acceleration = 2.0 * p.a - previous_acceleration;
    const double distance = h * p.v + h * h * (previous_acceleration / 3.0 + next_acceleration / 6.0);
    Require(std::abs(q.x - p.x - distance) < 2e-6 &&
                std::abs(q.v - p.v - h * p.a) < 2e-6 &&
                std::abs(next_acceleration - previous_acceleration) <= config.temporal_jerk_limit * h + 2e-6 &&
                (k < cusp ? p.v >= -1e-6 : p.v <= 1e-6),
            "Temporal QP seed violates piecewise-constant jerk or uses the wrong gear");
    previous_acceleration = next_acceleration;
  }
}

void TestSoftTerminal() {
  const auto vehicle = tdr::PaperVehicle();
  auto config = PaperOptimizerConfig();
  config.terminal_weight = 0.25;
  const tdr::Scene road({-10, 10, -10, 10}, {});
  const TrajectoryPoint start{0, 0, 2.0 * kPi, 0.0, 0.02, -0.1}, goal{-3.0, 0, 0};
  const auto plan = tdr::ParkingPlanner(vehicle, {}, config).plan(road, start, goal);
  Require(plan.coarse.success && plan.coarse.directions.back() == -1,
          "Hybrid A* failed a straight reverse connection");
  CheckTrajectory(road, plan.optimized, start, goal, config);
  const double error = std::abs(goal.x - plan.optimized.trajectory.back().x);
  Require(error > 1e-3 && error < 0.5, "The requested terminal state must be a soft target");
}

double CheckParking(const tdr::Scene& scene, const TrajectoryPoint& start,
                  const TrajectoryPoint& goal, bool needs_search) {
  const auto config = PaperOptimizerConfig();
  const auto plan = tdr::ParkingPlanner(tdr::PaperVehicle(), {}, config).plan(scene, start, goal);
  Require(plan.coarse.success, plan.coarse.message);
  if (needs_search)
    Require(plan.coarse.expanded_nodes > 1, "The parking fixture must exercise the SE(2) lattice");
  CheckTrajectory(scene, plan.optimized, start, goal, config);
  const auto& final = plan.optimized.trajectory.back();
  const double position_error = std::hypot(final.x - goal.x, final.y - goal.y);
  Require(position_error < 0.05 &&
              std::abs(std::remainder(final.theta - goal.theta, 2.0 * kPi)) < 0.05,
          "Parking maneuver ended too far from the target");
  return position_error;
}

tdr::Scene Fig2ParkingScene() {
  // Narrow reverse slot reconstructed from TDR-OBCA Fig. 2.
  return tdr::Scene({-15, 15, -5.2, 5.6}, {
      tdr::ConvexObstacle({{{1, 0}, 0}, {{0, 1}, 0}}),
      tdr::ConvexObstacle({{{-1, 0}, -2.8}, {{0, 1}, 0}}),
      tdr::ConvexObstacle({{{0, -1}, -5.6}}),
      tdr::ConvexObstacle({{{0, 1}, -5.2}}),
  });
}

void TestParking() {
  CheckParking(Fig2ParkingScene(), {-6, 4, 0}, {1.4, -4, kPi / 2}, true);

  const tdr::Scene parallel({-15, 15, -1, 10}, {
      tdr::ConvexObstacle({{{1, 0}, -3.4}, {{0, 1}, 5}}),
      tdr::ConvexObstacle({{{-1, 0}, -3.4}, {{0, 1}, 5}}),
      tdr::ConvexObstacle({{{0, -1}, -11}}),
      tdr::ConvexObstacle({{{0, 1}, 2.5}}),
  });
  CheckParking(parallel, {-6, 9.5, 0}, {-1.35, 4, 0}, false);
}

void TestPaperGrid() {
  const auto scene = Fig2ParkingScene();
  const TrajectoryPoint goal{1.4, -4, kPi / 2};
  double max_position_error = 0.0;
  int cases = 0;
  for (double y = 2.0; y <= 4.0; y += 0.5) {
    for (int x = -10; x <= 10; ++x) {
      try {
        max_position_error = std::max(max_position_error,
            CheckParking(scene, {static_cast<double>(x), y, 0}, goal, false));
      } catch (const std::exception& error) {
        throw std::runtime_error("Fig. 2 grid (" + std::to_string(x) + ", " +
                                 std::to_string(y) + "): " + error.what());
      }
      ++cases;
    }
  }
  std::cout << "Fig. 2 grid: " << cases << " cases passed, maximum position error "
            << max_position_error << " m\n";
}

void TestStationaryAndCollision() {
  const tdr::Scene road({-10, 10, -10, 10}, {tdr::ConvexObstacle({{{0, 1}, -1.5}})});
  const TrajectoryPoint parked{0, 0, 0};
  const auto vehicle = tdr::PaperVehicle();
  const auto config = PaperOptimizerConfig();
  const auto plan = tdr::ParkingPlanner(vehicle, {}, config).plan(road, parked, parked);
  Require(plan.coarse.success && plan.coarse.path.size() == 1,
          "An identical start and goal needs no search motion");
  CheckTrajectory(road, plan.optimized, parked, parked, config);
  const tdr::Scene curb({-10, 10, -10, 10}, {tdr::ConvexObstacle({{{0, 1}, -0.75}})});
  const auto collision = tdr::TrajectoryOptimizer(vehicle, config).optimize(curb, plan.coarse, parked, parked);
  Require(!collision.success && collision.trajectory.empty(),
          "TDR-OBCA accepted a colliding initial pose");
}

}  // namespace

int main(int argc, char** argv) {
  try {
    TestAnalyticExpansion();
    TestDualQP();
    TestTemporalQP();
    TestSoftTerminal();
    TestStationaryAndCollision();
    TestParking();
    if (argc > 1 && std::string_view(argv[1]) == "--paper-grid") TestPaperGrid();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
