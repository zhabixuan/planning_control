#pragma once

#include "planning_control/types.hpp"

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace planning_control {

struct ConvexObstacle {
  std::vector<Pose2d> vertices;
};

struct ArtificialReferenceNmpcConfig {
  // Yang et al., T-ASE 2026, Tables I-II.
  double sampling_period = 0.1;
  int prediction_horizon = 10;
  double safety_distance = 0.30;
  double max_linear_velocity = 0.30;
  double max_angular_velocity = 0.105;
  std::array<double, 3> q{{2.0, 2.0, 1.0}};
  std::array<double, 2> s{{0.5, 0.5}};
  std::array<double, 3> p{{2.0, 2.0, 1.0}};
  std::array<double, 2> h{{0.5, 0.5}};

  int max_iterations = 80;
  double tolerance = 1.0e-5;
  int print_level = 0;
  bool derivative_test = false;
};

struct NmpcReference {
  Pose2d pose;
  double linear_velocity = 0.0;
  double angular_velocity = 0.0;
};

struct NmpcControl {
  double linear_velocity = 0.0;
  double angular_velocity = 0.0;
  double steering_angle = 0.0;
};

struct NmpcSolution {
  bool success = false;
  int solver_status = -1;
  int iterations = 0;
  double objective = kInfinity;
  double solve_time_ms = 0.0;
  double minimum_predicted_clearance = kInfinity;
  NmpcControl control;
  std::vector<Pose2d> predicted_states;
  std::vector<Pose2d> artificial_references;
  std::string message;
};

class ArtificialReferenceNmpc {
 public:
  ArtificialReferenceNmpc(std::vector<ConvexObstacle> obstacles,
                          VehicleParameters vehicle = {},
                          ArtificialReferenceNmpcConfig config = {});
  ~ArtificialReferenceNmpc();
  ArtificialReferenceNmpc(ArtificialReferenceNmpc&&) noexcept;
  ArtificialReferenceNmpc& operator=(ArtificialReferenceNmpc&&) noexcept;
  ArtificialReferenceNmpc(const ArtificialReferenceNmpc&) = delete;
  ArtificialReferenceNmpc& operator=(const ArtificialReferenceNmpc&) = delete;

  // Implements optimization problem (7): actual and artificial state/control
  // sequences are optimized jointly, without a terminal cost or constraint.
  NmpcSolution solve(const Pose2d& current_state,
                     const std::vector<NmpcReference>& reference_horizon);

  void reset();

  static Pose2d propagate(const Pose2d& state, const NmpcControl& control,
                          double sampling_period);

  double vehicleClearance(const Pose2d& state) const;

 private:
  struct WarmStart;

  std::vector<ConvexObstacle> obstacles_;
  VehicleParameters vehicle_;
  ArtificialReferenceNmpcConfig config_;
  std::unique_ptr<WarmStart> warm_start_;
};

}  // namespace planning_control
