#pragma once

#include "truth_geometry.hpp"

namespace parking_acceptance {

enum class Injection {
  None, LocalIntrusion, Wall, OccupiedGoal, UnknownBoundary, Crossing, MapChanged,
  MapChangedAfterSolve, PlanReplacedAfterSolve, GearNotAcknowledged, GearLost, StalePose,
  StaleObstacles, DroppedTick, SolveTimeout, LateSolve, OutsideStoppingSet
};

struct Scenario {
  std::string name;
  int gear = 1;
  double offset = 0.0;
  double heading = 0.0;
  Injection injection = Injection::None;
};

inline std::vector<Scenario> Perturbations() {
  return {{"offset_10_forward", 1, 0.10}, {"offset_10_reverse", -1, -0.10},
          {"offset_20_forward", 1, 0.20}, {"offset_20_reverse", -1, -0.20},
          {"heading_3_forward", 1, 0, 3}, {"heading_3_reverse", -1, 0, -3},
          {"heading_5_forward", 1, 0, -5}, {"heading_5_reverse", -1, 0, 5},
          {"local_obstacle_forward", 1, 0, 0, Injection::LocalIntrusion},
          {"local_obstacle_reverse", -1, 0, 0, Injection::LocalIntrusion}};
}

inline std::vector<Scenario> Faults() {
  return {{"blocked_channel", 1, 0, 0, Injection::Wall},
          {"goal_occupied", 1, 0, 0, Injection::OccupiedGoal},
          {"unknown_boundary", 1, 0, 0, Injection::UnknownBoundary},
          {"moving_crossing", 1, 0, 0, Injection::Crossing},
          {"map_changed", 1, 0, 0, Injection::MapChanged},
          {"map_changed_during_solve", 1, 0, 0, Injection::MapChangedAfterSolve},
          {"plan_replaced_during_solve", 1, 0, 0, Injection::PlanReplacedAfterSolve},
          {"gear_ack_lost", 1, 0, 0, Injection::GearNotAcknowledged},
          {"confirmed_gear_lost", 1, 0, 0, Injection::GearLost},
          {"stale_pose", 1, 0, 0, Injection::StalePose},
          {"stale_obstacles", 1, 0, 0, Injection::StaleObstacles},
          {"dropped_tick", 1, 0, 0, Injection::DroppedTick},
          {"solver_budget_exhausted", 1, 0, 0, Injection::SolveTimeout},
          {"late_solver", 1, 0, 0, Injection::LateSolve},
          {"outside_stopping_set", 1, 0, 0, Injection::OutsideStoppingSet}};
}

inline pc::self_h_obca::ConvexObstacle Box(double xmin, double xmax, double ymin, double ymax) {
  return pc::self_h_obca::ConvexObstacle::FromPolygon(
      {{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}});
}

inline pc::self_h_obca::ConvexObstacle LocalIntrusion(int gear) {
  return gear > 0 ? Box(7.8, 8.2, -1.5, -1.005) : Box(-6.2, -5.8, -1.5, -1.005);
}

inline pc::self_h_obca::ConvexObstacle ForwardWall(double boundary) {
  return pc::self_h_obca::ConvexObstacle({{{-1, 0}, -boundary}});
}

struct PathPoint {
  pc::Pose2d pose;
  double phi;
};

inline PathPoint PoseOnWitness(const Scenario& scenario, double distance,
                               const pc::VehicleParameters& vehicle) {
  const double x = scenario.gear * distance;
  double y = 0.0, slope = 0.0, second = 0.0;
  const auto ramp = [&](double start, double span, double left, double right, double derivative) {
    const double s = std::clamp((distance - start) / span, 0.0, 1.0);
    const double d = right - left, m = derivative * span;
    const double a = 10 * d - 6 * m, b = -15 * d + 8 * m, c = 6 * d - 3 * m;
    y = left + s * (m + s * s * (a + s * (b + s * c)));
    slope = (m + s * s * (3 * a + s * (4 * b + s * 5 * c))) / span;
    second = s * (6 * a + s * (12 * b + s * 20 * c)) / (span * span);
  };
  if (scenario.injection == Injection::LocalIntrusion) {
    if (distance < 3.5) ramp(0, 3.5, 0.0, 0.12, 0.0);
    else if (distance < 9.6) y = 0.12;
    else ramp(9.6, 2.4, 0.12, 0.0, 0.0);
  } else if (distance < 6.0) {
    ramp(0, 6.0, scenario.offset, 0.0,
        scenario.gear * std::tan(scenario.heading * pc::kPi / 180));
  }
  return {{x, y, std::atan(scenario.gear * slope)},
          std::atan(vehicle.wheelbase * second / std::pow(1.0 + slope * slope, 1.5))};
}

// The registered same-gear path is checked against the final geometry before
// any closed-loop trial. At crawl speed the steering rate is also admissible.
inline bool WitnessIsFeasible(const Scenario& scenario, const pc::VehicleParameters& vehicle,
                              const pc::self_h_obca::Scene& scene, double clearance) {
  constexpr double spacing = 0.002;
  auto previous = PoseOnWitness(scenario, 0, vehicle);
  for (int i = 0; i <= 6000; ++i) {
    const auto p = PoseOnWitness(scenario, i * spacing, vehicle);
    if (Clearance(p.pose, vehicle, scene) < clearance + 0.005 ||
        scene.overlapsVehicle(p.pose, vehicle) || std::abs(p.phi) > vehicle.max_steering ||
        std::abs(p.phi - previous.phi) * 0.25 / spacing > vehicle.max_steering_rate) return false;
    previous = p;
  }
  return true;
}

}  // namespace parking_acceptance
