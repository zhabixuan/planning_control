#include "../src/tracking_internal.hpp"

#include <iostream>

namespace {

using namespace planning_control;
using namespace planning_control::control;
using namespace planning_control::control::detail;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void ModelDerivatives() {
  constexpr double h = 0.13, wheelbase = 2.8, delta = 1e-5;
  const StateVector z{1.2, 2.3, 3.14, -0.6, 0.31};
  const InputVector u{0.28, -0.38};
  const Eigen::Vector3d weights{0.25, -0.8, 1.7};
  DynamicsJacobian jacobian;
  Rk4(z, u, h, wheelbase, &jacobian);
  const auto hessian = WeightedRk4Hessian(z, u, h, wheelbase, weights);
  for (int column = 0; column < 7; ++column) {
    StateVector za = z, zb = z;
    InputVector ua = u, ub = u;
    if (column < 5) {
      za[column] += delta;
      zb[column] -= delta;
    } else {
      ua[column - 5] += delta;
      ub[column - 5] -= delta;
    }
    DynamicsJacobian ja, jb;
    const auto a = Rk4(za, ua, h, wheelbase, &ja);
    const auto b = Rk4(zb, ub, h, wheelbase, &jb);
    Require(((a - b) / (2 * delta) - jacobian.col(column)).norm() < 1e-8,
            "bicycle Jacobian differs from an independent central difference");
    if (column >= 2) {
      const auto numeric = ((ja - jb).block<3, 5>(0, 2).transpose() * weights) / (2 * delta);
      Require((numeric - hessian.col(column - 2)).norm() < 1e-8,
              "bicycle Hessian differs from an independent central difference");
    }
  }
  const auto held = AdvanceBicycle({0, 0, kPi - 0.01, 0, 0.1}, {0, 0.3}, 0.1, wheelbase);
  Require(held.x == 0.0 && held.y == 0.0 && held.theta == kPi - 0.01 &&
          std::abs(held.phi - 0.13) < 1e-10, "stationary steering changed the vehicle pose");
  const auto reverse = AdvanceBicycle({0, 0, 0, -0.6, 0.3}, {}, h, wheelbase);
  Require(reverse.x < 0 && reverse.theta < 0, "reverse failed to preserve signed bicycle dynamics");
}

obca::ParkingPlan PlanFrom(const PlanContext& context, Trajectory path,
                           std::vector<std::size_t> switches) {
  obca::ParkingPlan plan;
  auto& result = plan.optimized;
  result.trajectory = std::move(path);
  result.replay = obca::VerifyReplay(context.scene, result.trajectory, context.start, context.goal,
      context.vehicle, context.options.reverse_speed_limit, obca::SteeringReplay::HeldCommandPreviousStep);
  result.success = result.collision_free_at_knots = result.replay.success;
  result.switch_knots = std::move(switches);
  return plan;
}

void NativePlanAndGearInterlock() {
  const obca::Scene scene({-20, 20, -20, 20}, {});
  PlanContext context{1, "map", 2, scene, {}, {}, WithTpcapCompetitionLimits(), {},
                      obca::GuideStrategy::BackendFeedback, "test", {}};
  context.start.theta = kPi - 0.002;
  auto z = StateOf(context.start);
  Trajectory path;
  const std::array<double, 6> dt{0.6, 0.9, 0.4, 0.6, 0.7, 1.0};
  const std::array<double, 6> steer{0.21, 0.28, 0.0, -0.14, -0.03, 0.02};
  const std::array<double, 6> a{0.50, -1.0 / 3.0, -0.60, 0.40, 0.5, -0.35};
  double time = 0.0, phi = context.start.phi;
  for (std::size_t i = 0; i < dt.size(); ++i) {
    const double h = dt[i];
    path.push_back({z.x, z.y, Wrap(z.theta), z.v, steer[i], a[i],
                    (steer[i] - phi) / dt[i ? i - 1 : 0], time});
    // Exact constant-curvature arc used to construct planner-format knots.
    const double d = (z.v + 0.5 * a[i] * h) * h;
    const double k = std::tan(steer[i]) / context.vehicle.wheelbase;
    const double yaw = d * k;
    const double chord = k == 0.0 ? d : 2 * std::sin(yaw / 2) / k;
    z.x += chord * std::cos(z.theta + yaw / 2);
    z.y += chord * std::sin(z.theta + yaw / 2);
    z.theta += yaw;
    z.v += a[i] * h;
    time += h;
    phi = steer[i];
  }
  context.goal = {z.x, z.y, Wrap(z.theta)};
  path.push_back({z.x, z.y, Wrap(z.theta), z.v, NAN, NAN, NAN, time});
  const auto plan = PlanFrom(context, path, {2, 4});
  TrackingConfig config;
  config.solve_budget = 1e-8;
  ParkingTrackingController controller(config);
  const auto accepted = controller.setPlan(plan, context);
  Require(accepted.accepted && accepted.switch_knots == std::vector<std::size_t>({2, 4}) &&
          accepted.gears == std::vector<Gear>({Gear::Forward, Gear::Reverse, Gear::Forward}),
          "nonuniform, wrapped three-segment source was rejected");
  auto bad = plan;
  bad.optimized.switch_knots.clear();
  auto newer = context;
  ++newer.plan_id;
  Require(!controller.setPlan(bad, newer).accepted, "undeclared reversal was accepted");
  bad = plan;
  bad.optimized.trajectory[1].omega =
      (bad.optimized.trajectory[1].phi - bad.optimized.trajectory[0].phi) / dt[1];
  Require(!controller.setPlan(bad, newer).accepted, "wrong held-command rate convention was accepted");
  const auto t0 = Clock::now();
  VehicleState feedback{StateOf(context.start), t0, "map", Gear::Neutral, true, true, true, {}};
  ObstacleSnapshot obstacles;
  obstacles.scene = std::make_shared<const obca::Scene>(scene);
  obstacles.frame = "map";
  obstacles.map_version = 2;
  obstacles.version = 1;
  obstacles.valid = true;
  obstacles.stamp = t0;
  auto step = controller.step(feedback, obstacles, t0);
  Require(step.plan_id == 1 && step.command.gear_request == Gear::Forward &&
          step.command.brake_hold && step.command.mode == CommandMode::Hold,
          "initial gear selection released brake or replaced a valid plan");
  feedback.gear_confirmed = false;
  feedback.stamp = obstacles.stamp = t0 + Duration(0.1);
  step = controller.step(feedback, obstacles, feedback.stamp);
  Require(step.state == ControllerState::WaitGearAck && step.command.brake_hold,
          "unacknowledged gear released brake");
  feedback.gear = Gear::Forward;
  feedback.gear_confirmed = true;
  feedback.state.phi = steer[0];
  feedback.stamp = obstacles.stamp = t0 + Duration(0.2);
  step = controller.step(feedback, obstacles, feedback.stamp);
  Require(step.solver_timed_out && step.command.brake_hold,
          "exhausted solve budget was allowed to release brake");
  feedback.stamp = obstacles.stamp = t0 + Duration(0.3);
  obstacles.map_version = 3;
  step = controller.step(feedback, obstacles, feedback.stamp);
  Require(step.status == ControlStatus::ReplanRequested && step.replan &&
          step.replan->map_version == 3 && step.command.brake_hold,
          "map replacement did not trigger stopped replan");
  feedback.stamp = obstacles.stamp = t0 + Duration(0.4);
  step = controller.step(feedback, obstacles, feedback.stamp);
  Require(step.status == ControlStatus::ReplanRequested && !step.replan,
          "unchanged replan request was emitted twice");
}

void StationaryGoalDwell() {
  const obca::Scene scene({-20, 20, -20, 20}, {});
  PlanContext context{1, "map", 1, scene, {}, {}, WithTpcapCompetitionLimits(), {},
                      obca::GuideStrategy::BackendFeedback, "test", {}};
  const auto plan = PlanFrom(context, Trajectory(1), {});
  ParkingTrackingController controller;
  Require(controller.setPlan(plan, context).accepted, "stationary native plan was rejected");
  const auto t0 = Clock::now();
  VehicleState feedback{{}, t0, "map", Gear::Neutral, true, true, true, {}};
  ObstacleSnapshot obstacles;
  obstacles.scene = std::make_shared<const obca::Scene>(scene);
  obstacles.frame = "map";
  obstacles.map_version = 1;
  obstacles.valid = true;
  controller.setPaused(true);
  obstacles.stamp = t0;
  Require(controller.step(feedback, obstacles, t0).status == ControlStatus::StoppedHolding,
          "pause did not retain a stationary plan");
  controller.setPaused(false);
  for (int i = 1; i <= 4; ++i) {
    feedback.stamp = obstacles.stamp = t0 + Duration(i * 0.1);
    const auto result = controller.step(feedback, obstacles, feedback.stamp);
    Require(result.command.mode == CommandMode::Hold &&
            (result.status == ControlStatus::GoalReached) == (i == 4),
            "stationary plan skipped the hold confirmation dwell");
  }
}

void SweptGeometryAndDispatch() {
  VehicleParameters vehicle = WithTpcapCompetitionLimits();
  vehicle.wheelbase = 0.05;
  vehicle.front_overhang = 0.02;
  vehicle.rear_overhang = 0.025;
  vehicle.width = 0.04;
  const auto wall = obca::ConvexObstacle::FromPolygon({{0, -0.12}, {0.004, -0.12},
                                                      {0.004, 0.12}, {0, 0.12}});
  const auto scene = std::make_shared<const obca::Scene>(AxisAlignedBox{-2, 2, -2, 2},
      std::vector<obca::ConvexObstacle>{wall});
  const Limits limits{vehicle, 2.5, 2.5, 0.8, 0.75, 0.5, 0.6};
  const BicycleState start{-0.1, 0, 0, 2.2, 0};
  const BicycleState end = AdvanceBicycle(start, {}, 0.1, vehicle.wheelbase);
  Require(!scene->overlapsVehicle(start.pose(), vehicle) && !scene->overlapsVehicle(end.pose(), vehicle),
          "thin-wall fixture must be clear at the control knots");
  const auto collision = VerifyMotion({scene, 0.001}, limits, start, {{{}, 0.1}},
                                      Clock::now() + Duration(1.0));
  Require(!collision.clear && collision.obstacle == 0, "thin obstacle between knots was missed");
  const auto wedge = std::make_shared<const obca::Scene>(AxisAlignedBox{-2, 2, -2, 2},
      std::vector<obca::ConvexObstacle>{obca::ConvexObstacle({{{-1, 0}, -0.2}, {{0, -1}, -0.2}})});
  const auto cert = VerifyMotion({wedge, 0.01}, limits, {}, {}, Clock::now() + Duration(1.0));
  Require(cert.clear && cert.clearance > 0.15, "unbounded convex obstacle failed certification");
  const auto diagonal = std::make_shared<const obca::Scene>(AxisAlignedBox{-2, 2, -2, 2},
      std::vector<obca::ConvexObstacle>{obca::ConvexObstacle::FromPolygon(
          {{0.10, 0.05}, {0.14, 0.05}, {0.14, 0.10}, {0.10, 0.10}})});
  Require(VerifyMotion({diagonal, 0.04}, limits, {}, {}, Clock::now() + Duration(1.0)).clear,
          "diagonal corner gap was not certified");
  const auto t = Clock::now();
  ControlReport report;
  report.plan_id = 1;
  report.frame = "map";
  report.feedback_stamp = report.obstacle_stamp = t;
  report.map_version = 1;
  report.obstacle_version = 2;
  report.status = ControlStatus::Tracking;
  report.command.mode = CommandMode::Drive;
  report.command.gear_request = Gear::Forward;
  report.command.activation = t + Duration(0.03);
  report.command.valid_until = t + Duration(0.13);
  VehicleState feedback{{}, t, "map", Gear::Forward, true, false, true, {}};
  ObstacleSnapshot obstacles;
  obstacles.scene = scene;
  obstacles.stamp = t;
  obstacles.frame = "map";
  obstacles.map_version = 1;
  obstacles.version = 2;
  obstacles.valid = true;
  Require(CanDispatchDrive(report, feedback, obstacles, 1, t), "current drive was unexpectedly invalid");
  Require(!CanDispatchDrive(report, feedback, obstacles, 1, t + Duration(0.1)), "late drive was accepted");
  Require(!CanDispatchDrive(report, feedback, obstacles, 2, t), "obsolete plan was accepted");
  ++obstacles.version;
  Require(!CanDispatchDrive(report, feedback, obstacles, 1, t), "stale obstacle version was accepted");
}

void SteeringRampCanInvalidateHeldSteeringCertificate() {
  VehicleParameters vehicle = WithTpcapCompetitionLimits();
  vehicle.wheelbase = 0.30;
  vehicle.front_overhang = 0.10;
  vehicle.rear_overhang = 0.10;
  vehicle.width = 0.20;
  const auto obstacle = obca::ConvexObstacle::FromPolygon(
      {{0.645, -0.035}, {0.660, -0.035}, {0.660, -0.015}, {0.645, -0.015}});
  const auto scene = std::make_shared<const obca::Scene>(AxisAlignedBox{-2, 2, -2, 2},
      std::vector<obca::ConvexObstacle>{obstacle});
  const double speed = 0.45, step = 0.8, steer = 0.38;
  const double curvature = std::tan(steer) / vehicle.wheelbase;
  const double turn = step * speed * curvature;
  const TrajectoryPoint start{0, 0, 0, speed, steer};
  const TrajectoryPoint end{std::sin(turn) / curvature, (1 - std::cos(turn)) / curvature,
      turn, speed, steer, 0, 0, step};
  const auto held = obca::VerifyReplay(*scene, {start, end}, start, end, vehicle, 0.7,
      obca::SteeringReplay::HeldCommandPreviousStep, 0.01);
  Require(held.success, "nominal held-steering replay must be clear");
  const Limits limits{vehicle, 1.0, 0.7, 0.8, 0.75, 0.5, 0.6};
  const auto ramp = VerifyMotion({scene, 0.01}, limits, {0, 0, 0, speed, 0},
                                {{{0, 0.5}, step}}, Clock::now() + Duration(1.0));
  Require(!ramp.clear && ramp.obstacle == 0, "continuous steering ramp obstacle was missed");
}

void BrakeTailBeyondPrediction() {
  const auto vehicle = WithTpcapCompetitionLimits();
  const Limits limits{vehicle, 1.0, 0.7, 0.8, 0.75, 0.5, 0.6};
  const auto wall = obca::ConvexObstacle({{{-1, 0}, -4.03}});
  const auto scene = std::make_shared<const obca::Scene>(AxisAlignedBox{-10, 10, -10, 10},
      std::vector<obca::ConvexObstacle>{wall});
  const Environment environment{scene, 0.05};
  const BicycleState start{0, 0, 0, 0.6, 0};
  const auto deadline = Clock::now() + Duration(1.0);
  const auto preview = VerifyMotion(environment, limits, start, {{{}, 0.1}}, deadline);
  Require(preview.clear, "short prediction must be geometrically clear");
  const auto stop = BrakeToStop(preview.end, limits.braking);
  Require(stop && stop->duration > 0.1, "fixture requires braking beyond the prediction");
  const auto with_stop = VerifyMotion(environment, limits, start, {{{}, 0.1}, *stop}, deadline);
  Require(!with_stop.clear, "safe first step was confused with a safe first step and complete stop");
}

void PredictionGridKeepsDispatchPeriodAndHorizon() {
  TrackingConfig config;
  const auto uniform = MakePredictionGrid(config);
  Require(uniform.steps.size() == 20 && std::abs(uniform.times.back() - 2.0) < 1e-12,
          "uniform grid changed its prediction duration");
  config.coarse_far_preview = true;
  const auto nonuniform = MakePredictionGrid(config);
  Require(nonuniform.steps.size() == 15 && std::abs(nonuniform.times.back() - 2.0) < 1e-12,
          "near/far grid must keep the same 2 s horizon");
  Require(nonuniform.step(0) == config.period && nonuniform.step(10) == 2 * config.period &&
          nonuniform.jerkInterval(10) == config.period && nonuniform.jerkInterval(11) == 2 * config.period,
          "dispatch period or rate limits use the wrong interval");
  Require(nonuniform.shift(9) == 10 && nonuniform.shift(10) == 10 && nonuniform.shift(14) == 14,
          "warm shift must follow elapsed time across the near/far boundary");
}

void ResetInvalidatesInstalledPlan() {
  const obca::Scene scene({-20, 20, -20, 20}, {});
  PlanContext context{1, "map", 1, scene, {}, {}, WithTpcapCompetitionLimits(), {},
                      obca::GuideStrategy::BackendFeedback, "test", {}};
  const auto plan = PlanFrom(context, Trajectory(1), {});
  ParkingTrackingController controller;
  Require(controller.setPlan(plan, context).accepted, "reset fixture requires an installed plan");
  controller.reset();
  const auto t = Clock::now();
  VehicleState feedback{{}, t, "map", Gear::Neutral, true, true, true, {}};
  ObstacleSnapshot obstacles;
  obstacles.scene = std::make_shared<const obca::Scene>(scene);
  obstacles.stamp = t;
  obstacles.frame = "map";
  obstacles.map_version = 1;
  obstacles.valid = true;
  const auto result = controller.step(feedback, obstacles, t);
  Require(result.plan_id == 0 && result.state == ControllerState::AwaitPlan &&
          result.command.mode == CommandMode::Hold,
          "reset retained a plan or released the brake");
}

}  // namespace

int main() try {
  ModelDerivatives();
  NativePlanAndGearInterlock();
  StationaryGoalDwell();
  SweptGeometryAndDispatch();
  BrakeTailBeyondPrediction();
  PredictionGridKeepsDispatchPeriodAndHorizon();
  ResetInvalidatesInstalledPlan();
  SteeringRampCanInvalidateHeldSteeringCertificate();
  std::cout << "parking tracking tests passed\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
