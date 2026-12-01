#include "planning_control/tpckc/parking_planner.hpp"

#include <iostream>

namespace {

namespace tpckc = planning_control::tpckc;
using planning_control::TrajectoryPoint;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void TestPolygons() {
  const tpckc::Scene concave({-5, 12, -5, 12},
      {{{0, 0}, {0, 5}, {2, 5}, {2, 2}, {5, 2}, {5, 0}, {0, 0}}});
  Require(concave.obstacles().size() > 1, "concave polygon was not decomposed");
  Require(concave.occupied({1, 4}) && concave.occupied({4, 1}) &&
          !concave.occupied({3, 3}), "convex decomposition changed the occupied region");

  const tpckc::Scene crossing({-5, 5, -5, 5},
      {{{1, -3}, {1.1, -3}, {1.1, 3}, {1, 3}}});
  const auto vehicle = tpckc::PaperVehicle();
  for (const auto corner : tpckc::VehicleVertices(vehicle))
    Require(!crossing.occupied(corner), "edge-only fixture intrudes a vehicle vertex");
  for (auto p : crossing.obstacles().front().vertices)
    Require(std::abs(p.y) > vehicle.width / 2.0, "edge-only fixture intrudes an obstacle vertex");
  Require(crossing.overlapsVehicle({0, 0, 0}, vehicle), "missed an edge-only overlap");
}

void CheckTrajectory(const tpckc::OptimizationResult& result, const TrajectoryPoint& start,
                     const TrajectoryPoint& goal) {
  Require(result.success, result.message.c_str());
  const auto& trajectory = result.trajectory;
  Require(trajectory.size() > 2 && result.overlapping_knots == 0, "invalid TPCKC trajectory");
  const auto& a = trajectory.front();
  const auto& b = trajectory.back();
  Require(std::hypot(a.x - start.x, a.y - start.y) < 1e-8 &&
          std::hypot(b.x - goal.x, b.y - goal.y) < 1e-8 &&
          std::abs(std::remainder(b.theta - goal.theta, 2.0 * planning_control::kPi)) < 1e-8 &&
          a.v == start.v && b.v == goal.v && a.phi == start.phi && b.phi == goal.phi,
          "endpoint state constraints were not enforced");
  const double h = b.t / (trajectory.size() - 1);
  const auto vehicle = tpckc::PaperVehicle();
  const tpckc::TrajectoryOptimizerConfig settings;
  double objective = settings.time_weight * b.t;
  for (std::size_t k = 0; k + 1 < trajectory.size(); ++k) {
    const auto& q = trajectory[k];
    const auto& next = trajectory[k + 1];
    Require(std::abs(next.t - q.t - h) < 1e-10 &&
            std::abs(next.x - q.x - h * next.v * std::cos(next.theta)) < 1e-8 &&
            std::abs(next.y - q.y - h * next.v * std::sin(next.theta)) < 1e-8 &&
            std::abs(next.theta - q.theta -
                     h * next.v * std::tan(next.phi) / vehicle.wheelbase) < 1e-8 &&
            std::abs(next.v - q.v - h * q.a) < 1e-8 &&
            std::abs(next.phi - q.phi - h * q.omega) < 1e-8, "violated implicit Euler dynamics");
    Require(std::abs(q.v) <= vehicle.max_velocity + 1e-8 &&
            std::abs(q.phi) <= vehicle.max_steering + 1e-8 &&
            std::abs(q.a) <= vehicle.max_acceleration + 1e-8 &&
            std::abs(q.omega) <= vehicle.max_steering_rate + 1e-8, "violated Table I limits");
    objective += h * (settings.comfort_weight * (q.a * q.a + q.v * q.v * q.omega * q.omega) +
                      settings.steering_weight * q.phi * q.phi);
  }
  Require(std::abs(objective - result.objective) < 1e-8, "objective differs from (18)");
}

void TestUnconstrained() {
  const tpckc::Scene scene({-12, 12, -12, 12}, {});
  const TrajectoryPoint start{0.0, 0.0, 2.0 * planning_control::kPi}, goal{-3.0, 0.0, 0.0};
  const auto plan = tpckc::ParkingPlanner().plan(scene, start, goal);
  Require(plan.coarse.success && plan.coarse.directions.back() == -1,
          "Hybrid A* failed a straight reverse connection");
  CheckTrajectory(plan.optimized, start, goal);
  const auto& stages = plan.optimized.stages;
  Require(stages.size() == 2 && stages.front().stage == tpckc::SolveStage::First &&
          stages.back().stage == tpckc::SolveStage::FinalTrial &&
          stages.back().type_a_constraints == 0 && stages.back().type_b_constraints == 0,
          "Algorithm 1 must perform a final trial even with an empty V2P set");
}

void TestLargeCoordinates() {
  constexpr double x = 7.0e9, y = -8.0e9;
  const tpckc::Scene scene({x - 10, x + 10, y - 10, y + 10}, {});
  const TrajectoryPoint start{x, y, 0.0}, goal{x + 3.0, y, 0.0};
  const auto plan = tpckc::ParkingPlanner().plan(scene, start, goal);
  Require(plan.optimized.success && plan.optimized.max_dynamic_defect < 1e-8 &&
          plan.optimized.trajectory.front().x == start.x &&
          plan.optimized.trajectory.back().x == goal.x,
          "large world coordinates changed NLP feasibility or endpoints");
}

void TestCumulativeConstraints() {
  // A narrow parking slot based on TPCAP2022 Case 3.
  const tpckc::Scene scene({-16, 10, -24, 9},
      {{{-10.829, -0.985}, {1.213, -9.928}, {-5.404, -10.905}, {-17.447, -1.962}},
       {{4.424, -12.313}, {16.466, -21.257}, {9.849, -22.234}, {-2.193, -13.290}},
       {{-15.694, -3.617}, {-5.281, -11.401}, {-3.318, -11.102}, {-2.952, -13.431}}});
  const TrajectoryPoint start{-3.881, -2.264, -0.91237}, goal{-1.891, -11.816, 0.146592};
  const auto plan = tpckc::ParkingPlanner().plan(scene, start, goal);
  Require(plan.coarse.success, plan.coarse.message.c_str());
  CheckTrajectory(plan.optimized, start, goal);
  const auto& stages = plan.optimized.stages;
  Require(stages.size() >= 3 && stages.front().stage == tpckc::SolveStage::First &&
          stages.front().type_a_constraints == 0 && stages.front().type_b_constraints == 0 &&
          stages[1].stage == tpckc::SolveStage::Intermediate &&
          stages[1].type_a_constraints > 0 && stages[1].type_b_constraints > 0 &&
          stages.back().stage == tpckc::SolveStage::FinalTrial,
          "Algorithm 1 did not collect both V2P types and finish with a final trial");
  for (std::size_t i = 1; i < stages.size(); ++i)
    Require(stages[i].type_a_constraints >= stages[i - 1].type_a_constraints &&
            stages[i].type_b_constraints >= stages[i - 1].type_b_constraints,
            "a cumulative V2P constraint was discarded");

  tpckc::TrajectoryOptimizerConfig no_propagation;
  no_propagation.propagation_interval = 0.0;
  const auto unpropagated = tpckc::TrajectoryOptimizer(tpckc::PaperVehicle(), no_propagation)
      .optimize(scene, plan.coarse, start, goal);
  Require(unpropagated.stages.size() >= 2 &&
          unpropagated.stages[1].type_a_constraints < stages[1].type_a_constraints &&
          unpropagated.stages[1].type_b_constraints < stages[1].type_b_constraints,
          "Algorithm 2 did not propagate both V2P types to neighboring knots");
}

}  // namespace

int main() {
  try {
    TestPolygons();
    TestUnconstrained();
    TestLargeCoordinates();
    TestCumulativeConstraints();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
