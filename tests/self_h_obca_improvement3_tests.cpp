#include "planning_control/self_h_obca/parking_planner.hpp"

#include "../planning/self_h_obca/src/held_bicycle.hpp"

#include <iostream>

namespace {
using namespace planning_control;
namespace h = self_h_obca;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

h::ConvexObstacle Box(double x, double y, double half_width, double half_height) {
  return h::ConvexObstacle::FromPolygon({{x - half_width, y - half_height},
      {x + half_width, y - half_height}, {x + half_width, y + half_height},
      {x - half_width, y + half_height}});
}

void ExpectInterKnotWitness(const h::Scene& scene, const TrajectoryPoint& start,
                            const TrajectoryPoint& goal, const VehicleParameters& vehicle) {
  Require(!scene.overlapsVehicle(start.pose(), vehicle) && !scene.overlapsVehicle(goal.pose(), vehicle),
          "Both optimization knots must be geometrically clear");
  const auto report = h::VerifyReplay(scene, {start, goal}, start, goal, vehicle, 1.0,
                                      h::SteeringReplay::HeldCommandPreviousStep);
  Require(!report.success && report.limits_satisfied && report.witnesses.size() == 1 &&
              (report.sweep == h::SweepStatus::Collision || report.sweep == h::SweepStatus::Uncertified),
          "The sweep check must reject the trajectory with an inter-knot hazard");
  const auto& witness = report.witnesses.front();
  Require(witness.obstacle == 0 && witness.interval == 0 && witness.time > 0.0 && witness.time < goal.t,
          "The sweep witness must identify the active piece and interior time");
}

void CheckSweeps() {
  const VehicleParameters vehicle;
  const AxisAlignedBox bounds{-12, 12, -12, 12};
  const TrajectoryPoint start{0, 0, 0, 1.5, 0.7};
  const double curvature = std::tan(start.phi) / vehicle.wheelbase;
  const double turn = 6.0 * curvature;
  const TrajectoryPoint goal{std::sin(turn) / curvature, (1.0 - std::cos(turn)) / curvature,
                             turn, start.v, 0, 0, 0, 4.0};
  ExpectInterKnotWitness(h::Scene(bounds, {Box(5.52, 3.55, 0.02, 0.02)}), start, goal, vehicle);
  ExpectInterKnotWitness(h::Scene(bounds, {Box(5.52, 3.55, 0.005, 0.22)}), start, goal, vehicle);
  ExpectInterKnotWitness(h::Scene(bounds, {h::ConvexObstacle({{{-1, 0}, -5.1}})}),
                        start, goal, vehicle);
  const TrajectoryPoint reversing{0, 0, 0, 0.8, 0, -0.4};
  const TrajectoryPoint reverse_goal{0, 0, 0, -0.8, 0, 0, 0, 4.0};
  ExpectInterKnotWitness(h::Scene(bounds, {Box(4.4, 0.8, 0.01, 0.20)}),
                        reversing, reverse_goal, vehicle);

  const h::Scene clear_pipe(bounds, {h::ConvexObstacle({{{0, 1}, -0.97102}})});
  const auto clear = h::VerifyReplay(clear_pipe, {reversing, reverse_goal}, reversing, reverse_goal,
                                    vehicle, 1.0, h::SteeringReplay::HeldCommandPreviousStep);
  Require(clear.success, "A near-wall reversal must be certified with its true signed arc extent");
  const auto too_close = h::VerifyReplay(clear_pipe, {reversing, reverse_goal}, reversing, reverse_goal,
                                        vehicle, 1.0, h::SteeringReplay::HeldCommandPreviousStep, 0.001);
  Require(!too_close.success, "Requiring positive clearance must reject the near-wall reversal");
}

void CheckSincDerivatives() {
  for (const double x : {-0.3, -0.05, -0.049, -1e-7, 0.0, 1e-7, 0.049, 0.05, 0.3}) {
    const auto d = h::detail::SincAt(x);
    constexpr double h = 1e-4;
    const auto left = self_h_obca::detail::SincAt(x - h);
    const auto right = self_h_obca::detail::SincAt(x + h);
    Require(std::abs((right.value - left.value) / (2.0 * h) - d.first) < 2e-9 &&
                std::abs((right.first - left.first) / (2.0 * h) - d.second) < 2e-9,
            "Sinc derivatives must agree across the straight-line limit and series switch");
  }
}

}  // namespace

int main() try {
  CheckSweeps();
  CheckSincDerivatives();
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
