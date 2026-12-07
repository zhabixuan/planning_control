#pragma once

#include "planning_control/self_h_obca/parking_planner.hpp"

#include <cstdint>
#include <memory>
#include <optional>

namespace planning_control::control {

using Clock = PlanningClock;

enum class Gear { Reverse = -1, Neutral = 0, Forward = 1 };
enum class ControllerState {
  AwaitPlan, TrackSegment, StopAtSwitch, WaitGearAck, FinalApproach, Hold, Replan, Emergency
};
enum class ControlStatus { Tracking, StoppedHolding, GoalReached, ReplanRequested, Emergency };
enum class CommandMode { Drive, Brake, Hold, EmergencyBrake };
enum class CommandSource { None, Nmpc, Shifted, Supervisor };
enum class NmpcMode { SingleTrajectory, ArtificialReference, LtvQp };

struct BicycleState {
  double x = 0.0, y = 0.0, theta = 0.0, v = 0.0, phi = 0.0;
  Pose2d pose() const { return {x, y, theta}; }
};

struct BicycleInput {
  double a = 0.0, eta = 0.0;
};

BicycleState AdvanceBicycle(BicycleState state, BicycleInput input, double duration,
                            double wheelbase);

struct TrackingConfig {
  NmpcMode mode = NmpcMode::ArtificialReference;
  double period = 0.10;
  int horizon = 20;
  double solve_budget = 0.065;
  int max_iterations = 80;
  double forward_speed = 1.0, reverse_speed = 0.7;
  double acceleration = 0.8, jerk = 1.5;
  double steering = 0.75, steering_rate = 0.5;
  double reference_acceleration = 0.5, reference_braking = 0.5, braking = 0.6;
  double lateral_acceleration = 0.6, approach_speed = 0.35, approach_distance = 1.0;
  double physical_clearance = 0.05;
  double position_error = 0.0, heading_error = 0.0, execution_error = 0.0;
  double numerical_margin = 0.002;
  double execution_delay = 0.0, max_state_age = 0.15, max_obstacle_age = 0.25;
  double stop_speed = 0.03, switch_position = 0.12, switch_heading = 4.0 * kPi / 180;
  double goal_position = 0.10, goal_heading = 3.0 * kPi / 180, goal_dwell = 0.30;
  double terminal_overshoot = 0.05, gear_timeout = 2.0, stall_timeout = 2.0;
  double lateral_corridor = 0.40, longitudinal_corridor = 0.60, heading_corridor = 0.35;
  bool steer_at_rest = true;
  bool collect_diagnostics = false;
  bool coarse_far_preview = false;
  bool elapsed_reference_for_comparison = false;
};

struct PlanContext {
  std::uint64_t plan_id;
  std::string frame;
  std::uint64_t map_version;
  self_h_obca::Scene scene;
  TrajectoryPoint start, goal;
  VehicleParameters vehicle = WithTpcapCompetitionLimits();
  self_h_obca::TrajectoryOptimizerConfig options{};
  self_h_obca::GuideStrategy strategy = self_h_obca::GuideStrategy::BackendFeedback;
  std::string configuration_id;
  // Optional axis-aligned region which must contain the entire parked body.
  std::optional<AxisAlignedBox> parking_region;
};

struct VehicleState {
  BicycleState state;
  Clock::time_point stamp{};
  std::string frame;
  Gear gear = Gear::Neutral;
  bool gear_confirmed = false;
  bool brake_confirmed = false;
  bool valid = false;
  // Effective input during the known old-command prefix up to new activation.
  BicycleInput applied;
};

struct ObstaclePieceId {
  std::uint64_t obstacle = 0, piece = 0;
};

struct ObstacleSnapshot {
  std::shared_ptr<const self_h_obca::Scene> scene;
  Clock::time_point stamp{};
  std::string frame;
  std::uint64_t map_version = 0, version = 0;
  // Includes convex pieces for occupied and unknown space. Bounds apply to the rear axle.
  // If supplied, the entire vehicle must also stay inside this observed box.
  std::optional<AxisAlignedBox> observed_region;
  std::vector<ObstaclePieceId> ids;  // Optional. Matches scene->obstacles() order.
  double obstacle_error = 0.0;
  bool valid = false;
  // With a finite value, the pieces must cover occupancy continuously from stamp to this time.
  Clock::time_point coverage_until = Clock::time_point::max();
};

struct ControlCommand {
  std::uint64_t sequence = 0;
  Clock::time_point activation{}, valid_until{};
  CommandMode mode = CommandMode::Hold;
  Gear gear_request = Gear::Neutral;
  double a_cmd = 0.0, phi_cmd = 0.0, v_target = 0.0;
  // Drive and stationary Hold use this rate to track the steering ramp.
  double steering_rate = 0.0;
  bool brake_hold = true;
};

struct PlanAcceptance {
  bool accepted = false;
  std::size_t delivered_candidate = 0, delivered_attempt = 0;
  self_h_obca::ReplayReport replay;
  std::vector<std::size_t> switch_knots;
  std::vector<Gear> gears;
  double reference_duration = 0.0;
  bool reference_requires_correction = false;
  std::string reason;
};

struct ReplanRequest {
  std::uint64_t plan_id = 0, map_version = 0, obstacle_version = 0;
  std::shared_ptr<const self_h_obca::Scene> scene;
  TrajectoryPoint start, goal;
  std::string reason;
  std::optional<ObstaclePieceId> obstacle;
};

struct SolveDiagnostics {
  double assembly_seconds = 0.0;
  double actual_dynamics_residual = 0.0, artificial_dynamics_residual = 0.0;
  double collision_constraint_violation = 0.0, jerk_violation = 0.0;
  std::size_t collision_constraints = 0;
};

struct ControlReport {
  ControlCommand command;
  Clock::time_point feedback_stamp{}, obstacle_stamp{};
  std::string frame;
  ControlStatus status = ControlStatus::StoppedHolding;
  ControllerState state = ControllerState::AwaitPlan;
  CommandSource source = CommandSource::None;
  std::uint64_t plan_id = 0, obstacle_version = 0, map_version = 0;
  std::size_t segment = 0;
  double progress = 0.0;
  double minimum_clearance = -std::numeric_limits<double>::infinity();
  std::optional<ObstaclePieceId> obstacle;
  double solve_seconds = 0.0, verify_seconds = 0.0, total_seconds = 0.0;
  int solver_status = 0, solver_iterations = 0;
  bool solver_attempted = false, solver_timed_out = false;
  bool warm_started = false;
  std::string reason;
  std::optional<ReplanRequest> replan;
  std::optional<BicycleState> reference, artificial_reference;
  std::vector<BicycleState> predicted, artificial;
  std::optional<SolveDiagnostics> solver_diagnostics;
  double reference_seconds = 0.0;
  std::size_t uncertified_sweeps = 0, collision_sweeps = 0;
  std::optional<ObstaclePieceId> sweep_witness;
  // Rejected prediction saved for node-only comparison outside the control deadline.
  std::vector<BicycleState> rejected_prediction;
  bool rejected_prediction_is_artificial = false;
};

// Call on the dispatch path. A drive must arrive before its scheduled activation
// and match the newest snapshots. The chassis watchdog handles absent/expired drives.
bool CanDispatchDrive(const ControlReport& report, const VehicleState& latest_vehicle,
                      const ObstacleSnapshot& latest_obstacles, std::uint64_t latest_plan_id,
                      Clock::time_point dispatch_time);

class ParkingTrackingController {
 public:
  explicit ParkingTrackingController(TrackingConfig config = {});
  ~ParkingTrackingController();
  ParkingTrackingController(const ParkingTrackingController&) = delete;
  ParkingTrackingController& operator=(const ParkingTrackingController&) = delete;

  // Call all methods serially on the control owner. A rejected plan
  // leaves the current plan installed. Plan IDs increase within a session.
  PlanAcceptance setPlan(const self_h_obca::ParkingPlan& plan, const PlanContext& context,
                         Clock::time_point deadline = Clock::time_point::max());
  ControlReport step(const VehicleState& vehicle, const ObstacleSnapshot& obstacles,
                     Clock::time_point now = Clock::now());
  // Pause retains the plan and commands a certified stop on subsequent ticks.
  void setPaused(bool paused);
  void reset();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace planning_control::control
