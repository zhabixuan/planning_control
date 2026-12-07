#include "planning_control/control/parking_tracking_controller.hpp"
#include "planning_control/tpckc/scene.hpp"
#include "acceptance_scenarios.hpp"
#include "../src/tracking_internal.hpp"

#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {

using namespace planning_control;
namespace ctl = planning_control::control;
namespace obca = planning_control::self_h_obca;
namespace tp = planning_control::tpckc;
namespace truth_geometry = parking_acceptance;
using truth_geometry::Injection;
using truth_geometry::Scenario;

struct Task {
  std::string name;
  TrajectoryPoint start, goal;
  std::shared_ptr<const obca::Scene> scene;
};

Task ReadCase(const std::filesystem::path& file) {
  std::ifstream in(file);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("cannot read " + file.string());
  std::replace(line.begin(), line.end(), ',', ' ');
  std::istringstream values(line);
  Task task;
  task.name = file.stem().string();
  auto& p = task.start;
  auto& q = task.goal;
  int count;
  if (!(values >> p.x >> p.y >> p.theta >> q.x >> q.y >> q.theta >> count) ||
      count < 0 || count > 10000) throw std::runtime_error("invalid task " + file.string());
  std::vector<tp::Polygon> polygons(static_cast<std::size_t>(count));
  for (auto& polygon : polygons) {
    int size;
    if (!(values >> size) || size < 3 || size > 10000) throw std::runtime_error("invalid polygon size");
    polygon.resize(static_cast<std::size_t>(size));
  }
  for (auto& polygon : polygons) {
    for (auto& vertex : polygon) {
      if (!(values >> vertex.x >> vertex.y)) throw std::runtime_error("invalid polygon vertex");
      vertex.x -= p.x;
      vertex.y -= p.y;
    }
  }
  q.x -= p.x;
  q.y -= p.y;
  p.x = p.y = 0.0;
  const AxisAlignedBox bounds{std::min(0.0, q.x) - 12, std::max(0.0, q.x) + 12,
                              std::min(0.0, q.y) - 12, std::max(0.0, q.y) + 12};
  const tp::Scene decomposed(bounds, polygons);
  std::vector<obca::ConvexObstacle> pieces;
  for (const auto& piece : decomposed.obstacles()) {
    std::vector<obca::Point> vertices;
    for (const auto& vertex : piece.vertices) vertices.emplace_back(vertex.x, vertex.y);
    pieces.push_back(obca::ConvexObstacle::FromPolygon(std::move(vertices)));
  }
  task.scene = std::make_shared<const obca::Scene>(bounds, std::move(pieces));
  return task;
}

Task OpenCase(std::string name, double x) {
  return {std::move(name), {}, {x, 0, 0},
      std::make_shared<const obca::Scene>(AxisAlignedBox{-12, 12, -12, 12},
                                         std::vector<obca::ConvexObstacle>{})};
}

std::ofstream Open(const std::filesystem::path& file) {
  std::ofstream out(file);
  if (!out) throw std::runtime_error("cannot write " + file.string());
  out << std::setprecision(16);
  return out;
}

void WriteCsvText(std::ostream& out, const std::string& text) {
  out << '"';
  for (const char ch : text) {
    if (ch == '"') out << '"';
    out << ch;
  }
  out << '"';
}

ctl::Clock::duration Duration(double t) {
  return std::chrono::duration_cast<ctl::Clock::duration>(std::chrono::duration<double>(t));
}

void WritePlan(const std::filesystem::path& out_dir, const Task& task, const obca::ParkingPlan& plan,
               const ctl::PlanContext& context, const obca::HybridAStarConfig& search = {}) {
  auto guide = Open(out_dir / (task.name + "_guide.csv"));
  guide << "index,x,y,theta,direction\n";
  for (std::size_t i = 0; i < plan.coarse.path.size(); ++i) {
    const auto& p = plan.coarse.path[i];
    guide << i << ',' << p.x << ',' << p.y << ',' << p.theta << ',';
    if (i < plan.coarse.directions.size()) guide << plan.coarse.directions[i];
    guide << '\n';
  }
  auto trace = Open(out_dir / (task.name + "_plan.csv"));
  trace << "index,x,y,theta,v,phi,a,omega,t,gear_switch\n";
  const auto& path = plan.optimized.trajectory;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto& p = path[i];
    trace << i << ',' << p.x << ',' << p.y << ',' << p.theta << ',' << p.v << ',' << p.phi << ','
          << p.a << ',' << p.omega << ',' << p.t << ',' << std::binary_search(
                 plan.optimized.switch_knots.begin(), plan.optimized.switch_knots.end(), i) << '\n';
  }
  auto config = Open(out_dir / (task.name + "_context.txt"));
  const auto& v = context.vehicle;
  config << "configuration=" << context.configuration_id
         << "\nvehicle=" << v.wheelbase << ',' << v.front_overhang << ',' << v.rear_overhang << ','
         << v.width << ',' << v.max_velocity << ',' << v.max_acceleration << ','
         << v.max_steering << ',' << v.max_steering_rate
         << "\nreverse_speed_limit=" << context.options.reverse_speed_limit
         << "\nplanning_clearance=" << context.options.minimum_clearance
         << "\ndelivered_candidate=" << plan.delivered_candidate
         << "\ndelivered_attempt=" << plan.delivered_attempt
         << "\nstart=" << task.start.x << ',' << task.start.y << ',' << task.start.theta
         << "\ngoal=" << task.goal.x << ',' << task.goal.y << ',' << task.goal.theta
         << "\nsearch_xy_resolution=" << search.xy_resolution
         << "\nsearch_heading_resolution=" << search.heading_resolution
         << "\nsearch_max_expansions=" << search.max_expansions
         << "\nsearch_expanded=" << plan.coarse.expanded_nodes
         << "\nsearch_message=" << plan.search_message
         << "\nplanning_success=" << plan.optimized.success
         << "\nreplay_clearance=" << plan.optimized.replay.minimum_clearance_lower_bound
         << "\nplanner_message=" << plan.optimized.message << '\n';
}

struct Plant {
  ctl::BicycleState z;
  ctl::Gear gear = ctl::Gear::Neutral;
  ctl::BicycleInput applied;
  bool held = true;
  bool inhibit_gear_ack = false;
  std::optional<double> change_time;
  ctl::Gear pending = ctl::Gear::Neutral;
  int shifts = 0;

  bool run(const ctl::ControlCommand& command, double t, const VehicleParameters& v,
           double period, const obca::Scene& scene, double required, double& truth_clearance,
           std::ostream* plant_trace = nullptr) {
    if (command.gear_request != gear) {
      if (std::abs(z.v) > 1e-6 || !held || command.mode == ctl::CommandMode::Drive)
        throw std::runtime_error("gear interlock violated");
      if (!change_time || pending != command.gear_request) {
        pending = command.gear_request;
        change_time = t + 0.18;
      }
    }
    if (change_time && t >= *change_time && !inhibit_gear_ack) {
      gear = pending;
      change_time.reset();
      ++shifts;
    }
    held = command.brake_hold;
    applied = {command.a_cmd, command.steering_rate};
    const auto sample = [](const ctl::BicycleState& s, ctl::BicycleInput u, double time) {
      return TrajectoryPoint{s.x, s.y, s.theta, s.v, s.phi, u.a, u.eta, time};
    };
    Trajectory sweep;
    double elapsed = 0.0;
    double near_gap = truth_geometry::Clearance(z.pose(), v, scene);
    while (elapsed + 1e-10 < period) {
      double h = std::min(0.005, period - elapsed);
      if (held) {
        if (std::abs(z.v) <= 1e-9) {
          z.v = 0.0;
          applied.a = 0.0;
        } else if (z.v * applied.a < 0.0) {
          h = std::min(h, -z.v / applied.a);
        }
      }
      sweep.push_back(sample(z, applied, elapsed));
      // Independent midpoint plant and independent corner-to-edge distance.
      ctl::BicycleState next;
      double gap, lower;
      while (true) {
        next = z;
        const double vm = z.v + 0.5 * h * applied.a;
        const double pm = z.phi + 0.5 * h * applied.eta;
        const double r = vm * std::tan(pm) / v.wheelbase;
        const double theta = z.theta + 0.5 * h * r;
        next.x += h * vm * std::cos(theta);
        next.y += h * vm * std::sin(theta);
        next.theta += h * r;
        next.v += h * applied.a;
        next.phi += h * applied.eta;
        gap = truth_geometry::Clearance(next.pose(), v, scene);
        const double movement = truth_geometry::CornerTravel(std::max(std::abs(z.v), std::abs(next.v)),
            std::max(std::abs(z.phi), std::abs(next.phi)), h / 2, v);
        lower = std::min(near_gap, gap) - movement - 1e-7;
        if (lower >= required) break;
        if (std::min(near_gap, gap) < required || h <= 0.00002) return false;
        h *= 0.5;
      }
      near_gap = gap;
      truth_clearance = std::min(truth_clearance, lower);
      z = next;
      elapsed += h;
      if (plant_trace)
        *plant_trace << t + elapsed << ',' << z.x << ',' << z.y << ',' << z.theta << ',' << z.v
                     << ',' << z.phi << ',' << static_cast<int>(gear) << ','
                     << static_cast<int>(command.mode) << '\n';
      if (scene.overlapsVehicle(z.pose(), v)) return false;
    }
    sweep.push_back(sample(z, {}, elapsed));
    const auto verified = obca::VerifyReplay(scene, sweep, sweep.front(), sweep.back(), v,
        kTpcapSpeedLimit, obca::SteeringReplay::IntegratedSteeringRate, required,
        ctl::Clock::time_point::max(), obca::ReplayValidation::StopAtFirstFailure);
    return verified.success && verified.limits_satisfied;
  }
};

struct PlantProfile {
  double delay_s = 0.0, position_noise_m = 0.0, heading_noise_rad = 0.0;
  double position_budget_m = 0.0, heading_budget_rad = 0.0, execution_budget_m = 0.0;
  bool compensate_pose = false;
  bool inject_pause = false;
  double traction_cap = std::numeric_limits<double>::infinity();
  double steering_rate_cap = std::numeric_limits<double>::infinity();

  ctl::BicycleState feedback(ctl::BicycleState state, double time) const {
    state.x += position_noise_m * std::sin(9.0 * time);
    state.y += position_noise_m * std::cos(9.0 * time);
    state.theta += heading_noise_rad * std::sin(6.0 * time);
    return state;
  }

  ctl::ControlCommand saturate(ctl::ControlCommand u) const {
    if (u.mode == ctl::CommandMode::Drive)
      u.a_cmd = std::clamp(u.a_cmd, -traction_cap, traction_cap);
    u.steering_rate = std::clamp(u.steering_rate, -steering_rate_cap, steering_rate_cap);
    return u;
  }
};

// The diagnostic observed-pose variant uses the same raw noisy observations
// as the bounded plant. Prediction is driven by the commands at the known
// actuation times, while speed and steering remain directly measured.
class PoseObserver {
 public:
  ctl::BicycleState observe(ctl::BicycleState measured, ctl::Gear gear) {
    if (predicted_ && gear == gear_) {
      constexpr double correction = 0.35;
      measured.x = predicted_->x + correction * (measured.x - predicted_->x);
      measured.y = predicted_->y + correction * (measured.y - predicted_->y);
      measured.theta = ctl::detail::Wrap(predicted_->theta +
          correction * ctl::detail::Wrap(measured.theta - predicted_->theta));
    }
    predicted_ = measured;
    gear_ = gear;
    return measured;
  }

  void propagate(const ctl::ControlCommand& command, double step, double wheelbase) {
    if (!predicted_ || step <= 0.0) return;
    const auto z = *predicted_;
    const auto input = ctl::BicycleInput{command.a_cmd, command.steering_rate};
    if (command.brake_hold && (std::abs(z.v) <= 1e-9 || z.v * input.a < 0.0)) {
      const double moving = std::abs(z.v) <= 1e-9 ? 0.0 : std::min(step, -z.v / input.a);
      auto next = ctl::AdvanceBicycle(z, input, moving, wheelbase);
      if (moving < step) {
        next.v = 0.0;
        next.phi += (step - moving) * input.eta;
      }
      predicted_ = next;
    } else {
      predicted_ = ctl::AdvanceBicycle(z, input, step, wheelbase);
    }
  }

 private:
  ctl::Gear gear_ = ctl::Gear::Neutral;
  std::optional<ctl::BicycleState> predicted_;
};

void ConfigurePreview(ctl::TrackingConfig& config, const std::string& preview) {
  config.coarse_far_preview = preview == "near-far";
  config.elapsed_reference_for_comparison = preview == "elapsed";
}

class TruthReference {
 public:
  TruthReference(const ctl::PlanContext& context, const obca::ParkingPlan& plan) {
    const auto limits = ctl::detail::MakeLimits(config_, context);
    ctl::ObstacleSnapshot snapshot;
    snapshot.scene = std::make_shared<const obca::Scene>(context.scene);
    const auto env = ctl::detail::MakeEnvironment(snapshot, limits, config_);
    segments_ = ctl::detail::BuildReference(plan.optimized.trajectory, plan.optimized.switch_knots,
                                            config_, limits);
    for (auto& segment : segments_)
      ctl::detail::ApplyStopEnvelope(segment, env, limits, config_, ctl::Clock::time_point::max());
  }

  std::optional<ctl::BicycleState> at(const ctl::BicycleState& truth, ctl::Gear gear,
                                     std::size_t branch) {
    if (branch >= segments_.size() || gear != segments_[branch].gear) return {};
    const bool capture = active_ != branch;
    if (capture) progress_ = 0.0;
    const auto& segment = segments_[branch];
    const auto s = segment.project(truth, progress_, config_, capture);
    if (!s) return {};
    active_ = branch;
    progress_ = *s;
    return segment.atTime(segment.timeAt(progress_)).state;
  }

 private:
  ctl::TrackingConfig config_;
  std::vector<ctl::detail::Segment> segments_;
  std::optional<std::size_t> active_;
  double progress_ = 0.0;
};

bool Run(const Task& task, const obca::ParkingPlan& plan, const ctl::PlanContext& context,
         const std::filesystem::path& directory, ctl::TrackingConfig config,
         double lateral_offset, bool block, int repeat, std::ostream& metrics,
         const Scenario* scenario = nullptr, const PlantProfile& profile = {}, bool export_plant = false) {
  config.execution_delay = profile.delay_s;
  config.position_error = profile.position_budget_m;
  config.heading_error = profile.heading_budget_rad;
  config.execution_error = profile.execution_budget_m;
  ctl::ParkingTrackingController controller(config);
  const auto accepted = controller.setPlan(plan, context);
  const bool independent_plan = plan.optimized.success && truth_geometry::ClearNativePlan(
      plan.optimized.trajectory, context.vehicle, context.scene, config.physical_clearance);
  const std::string mode = config.mode == ctl::NmpcMode::SingleTrajectory ? "single" :
      config.mode == ctl::NmpcMode::LtvQp ? "ltv" : "dual";
  std::optional<std::ofstream> plant_trace;
  if (export_plant) {
    plant_trace.emplace(Open(directory / (task.name + "_" + mode + "_plant.csv")));
    *plant_trace << "t,x,y,theta,v,phi,gear,mode\n";
  }
  if (!accepted.accepted || !independent_plan) {
    metrics << task.name << ',' << repeat << ',' << mode << ',' << independent_plan << ','
            << (independent_plan ? "control_rejected" : "no_valid_plan")
            << std::string(18, ',');
    WriteCsvText(metrics, accepted.reason);
    metrics << '\n';
    metrics.flush();
    std::cout << task.name << ' ' << mode << " plan_rejected " << accepted.reason << '\n';
    return false;
  }
  std::optional<TruthReference> frozen;
  if (config.collect_diagnostics) frozen.emplace(context, plan);
  auto log = Open(directory / (task.name + "_" + mode + ".csv"));
  log << "t,x,y,theta,v,phi,segment,s,gear,requested_gear,mode,status,source,a,eta,"
         "clearance,ref_x,ref_y,ref_theta,ref_v,art_x,art_y,art_theta,art_v,"
         "solve_ms,verify_ms,total_ms,solver_status,iterations,timeout,clearance_truth,"
         "brake_confirmed,gear_confirmed,solver_attempted,warm_started,reference_ms,assembly_ms,"
         "dispatch_ms,actual_residual,artificial_residual,geometry_violation,jerk_violation,geometry_rows,"
         "uncertified,collision_checks,witness_id,rejected_node_gap_m,geometry_required_m,"
         "obstacle_version,truth_step_clearance_m,applied_a,applied_eta,actuator_saturated,"
         "feedback_x,feedback_y,feedback_theta,controller_state,truth_nearest_id,node_branch,"
         "raw_feedback_x,raw_feedback_y,raw_feedback_theta,"
         "frozen_x,frozen_y,frozen_theta,frozen_v,reason\n";
  Plant plant;
  const auto& start = task.start;
  plant.z = {start.x - lateral_offset * std::sin(start.theta),
      start.y + lateral_offset * std::cos(start.theta), start.theta, start.v, start.phi};
  if (scenario) plant.z.theta += scenario->heading * kPi / 180;
  if (plant_trace)
    *plant_trace << "0," << plant.z.x << ',' << plant.z.y << ',' << plant.z.theta << ','
                 << plant.z.v << ',' << plant.z.phi << ',' << static_cast<int>(plant.gear) << ','
                 << static_cast<int>(ctl::CommandMode::Hold) << '\n';
  auto* plant_stream = plant_trace ? &*plant_trace : nullptr;
  ctl::ControlCommand active;
  PoseObserver observer;
  const auto epoch = ctl::Clock::now();
  auto live_scene = task.scene;
  std::uint64_t revision = 1;
  double truth = std::numeric_limits<double>::infinity();
  std::vector<double> latency;
  int requests = 0, timeouts = 0, drives = 0;
  double e_lat = 0, e_heading = 0, e_speed = 0;
  int measured = 0, moving = 0;
  int brake_frames = 0;
  bool intrusion = false;
  int recovery_frames = 0;
  bool recovered = false;
  std::optional<double> stationary_at_goal;
  std::optional<std::string> emergency_reason;
  int emergency_hold_frames = 0;
  const auto reportPose = [&](const std::optional<ctl::BicycleState>& r) {
    if (r) log << r->x << ',' << r->y << ',' << r->theta << ',' << r->v << ',';
    else log << ",,,,";
  };
  const auto summary = [&](std::string result, double t, const std::string& reason) {
    std::sort(latency.begin(), latency.end());
    const double p99 = latency.empty() ? 0.0 :
        latency[static_cast<std::size_t>(std::ceil(0.99 * latency.size())) - 1];
    std::cout << task.name << ' ' << mode << ' ' << result << " t=" << t << " drives=" << drives
              << " shifts=" << plant.shifts << " timeouts=" << timeouts << '/' << requests
              << " p99_ms=" << p99 << " clearance=" << truth
              << " final_xy=" << std::hypot(plant.z.x - task.goal.x, plant.z.y - task.goal.y);
    if (measured)
      std::cout << " rmse_y=" << std::sqrt(e_lat / measured)
                << " rmse_heading_deg=" << std::sqrt(e_heading / measured) * 180 / kPi
                << " rmse_v=" << std::sqrt(e_speed / measured);
    std::cout << " " << reason << '\n';
    const double nan = std::numeric_limits<double>::quiet_NaN();
    metrics << task.name << ',' << repeat << ',' << mode << ',' << independent_plan << ',' << result
            << ',' << t << ',' << accepted.reference_duration << ',' << truth << ',' << drives
            << ',' << requests << ',' << timeouts << ',' << p99 << ',' << measured << ',' << moving
            << ',' << (measured ? std::sqrt(e_lat / measured) : nan)
            << ',' << (measured ? std::sqrt(e_heading / measured) * 180 / kPi : nan)
            << ',' << (measured ? std::sqrt(e_speed / measured) : nan)
            << ',' << plant.shifts << ',' << accepted.gears.size()
            << ',' << std::hypot(plant.z.x - task.goal.x, plant.z.y - task.goal.y)
            << ',' << std::abs(std::remainder(plant.z.theta - task.goal.theta, 2.0 * kPi)) * 180 / kPi
            << ',' << plant.z.v << ',';
    WriteCsvText(metrics, reason);
    metrics << '\n';
    metrics.flush();
  };
  const double time_limit = std::max(10.0, 1.5 * accepted.reference_duration + 10.0);
  for (int tick = 0; tick * config.period <= time_limit; ++tick) {
    const double t = tick * config.period;
    const auto now = epoch + Duration(t);
    if (profile.inject_pause && (tick == 20 || tick == 35)) controller.setPaused(tick == 20);
    if (block && revision == 1 && t >= 2.0) {
      const auto v = context.vehicle;
      const double boundary = plant.z.x + (v.wheelbase + v.front_overhang) + 0.7;
      auto pieces = task.scene->obstacles();
      pieces.emplace_back(std::vector<obca::HalfSpace>{{{-1, 0}, -boundary}});
      live_scene = std::make_shared<const obca::Scene>(task.scene->bounds(), std::move(pieces));
      ++revision;
    }
    if (scenario && scenario->injection == Injection::LocalIntrusion && !intrusion && tick == 20) {
      auto pieces = live_scene->obstacles();
      pieces.push_back(truth_geometry::LocalIntrusion(scenario->gear));
      live_scene = std::make_shared<const obca::Scene>(task.scene->bounds(), std::move(pieces));
      ++revision;
      intrusion = true;
    }
    const auto raw = profile.feedback(plant.z, t);
    const auto estimate = profile.compensate_pose ? observer.observe(raw, plant.gear) : raw;
    const ctl::VehicleState feedback{estimate, now, context.frame, plant.gear,
                                    !plant.change_time, plant.held, true, plant.applied};
    ctl::ObstacleSnapshot snapshot;
    snapshot.scene = live_scene;
    snapshot.stamp = now;
    snapshot.frame = context.frame;
    snapshot.map_version = context.map_version;
    snapshot.version = revision;
    snapshot.valid = true;
    const auto r = controller.step(feedback, snapshot, now);
    const auto& u = r.command;
    const auto dispatch_begin = ctl::Clock::now();
    if (u.mode == ctl::CommandMode::Drive &&
        (!ctl::CanDispatchDrive(r, feedback, snapshot, context.plan_id, now) || u.activation != now + Duration(profile.delay_s)))
      throw std::runtime_error("invalid drive command time or obstacle version");
    const double dispatch_ms = 1000.0 * ctl::detail::Seconds(ctl::Clock::now() - dispatch_begin);
    const auto z = plant.z;
    brake_frames = plant.held && std::abs(z.v) <= config.stop_speed ? brake_frames + 1 : 0;
    if (u.mode == ctl::CommandMode::Drive) {
      const double cap = plant.gear == ctl::Gear::Forward ? config.forward_speed : config.reverse_speed;
      const double g = static_cast<int>(plant.gear);
      if (!feedback.gear_confirmed || r.minimum_clearance < config.physical_clearance ||
          std::min(g * z.v, g * u.v_target) < -1e-6 || std::max(g * z.v, g * u.v_target) > cap + 1e-6 ||
          std::max(std::abs(z.phi), std::abs(u.phi_cmd)) > config.steering + 1e-6 ||
          std::abs(u.a_cmd) > config.acceleration + 1e-6 ||
          std::abs(u.steering_rate) > config.steering_rate + 1e-6 ||
          std::abs(u.a_cmd - feedback.applied.a) > config.period * config.jerk + 1e-6) {
        summary("drive_envelope_failed", t, r.reason);
        return false;
      }
    }
    if (plant.held && std::abs(z.v) <= config.stop_speed &&
        std::hypot(z.x - task.goal.x, z.y - task.goal.y) <= config.goal_position &&
        std::abs(std::remainder(z.theta - task.goal.theta, 2.0 * kPi)) <= config.goal_heading) {
      if (!stationary_at_goal) stationary_at_goal = t;
    } else stationary_at_goal.reset();
    if (u.gear_request != plant.gear) {
      const auto gear = static_cast<std::size_t>(plant.shifts);
      if (gear >= accepted.gears.size() || u.gear_request != accepted.gears[gear])
        throw std::runtime_error("gear order differs from the accepted plan");
      if (gear > 0) {
        if (brake_frames < 3) {
          summary("gear_dwell_failed", t, r.reason);
          return false;
        }
        const auto& stop = plan.optimized.trajectory[accepted.switch_knots[gear - 1]];
        if (std::hypot(z.x - stop.x, z.y - stop.y) > config.switch_position ||
            std::abs(std::remainder(z.theta - stop.theta, 2.0 * kPi)) > config.switch_heading)
          throw std::runtime_error("gear change requested outside its planned stop pose");
      }
    }
    requests += r.solver_attempted;
    timeouts += r.solver_attempted && r.solver_timed_out;
    drives += u.mode == ctl::CommandMode::Drive;
    latency.push_back(1000 * r.total_seconds);
    moving += std::abs(z.v) > config.stop_speed;
    if (r.reference && std::abs(z.v) > config.stop_speed) {
      const auto& ref = *r.reference;
      const double lateral = -(z.x - ref.x) * std::sin(ref.theta) + (z.y - ref.y) * std::cos(ref.theta);
      const double heading = std::remainder(z.theta - ref.theta, 2.0 * kPi);
      const double speed = z.v - ref.v;
      const bool passed_conflict = !scenario || scenario->injection != Injection::LocalIntrusion ||
          scenario->gear * z.x > (scenario->gear > 0 ?
              8.2 + context.vehicle.rear_overhang :
              6.2 + context.vehicle.wheelbase + context.vehicle.front_overhang);
      const bool near_ref = passed_conflict && std::abs(lateral) <= 0.10 &&
          std::abs(heading) <= 4.0 * kPi / 180;
      recovery_frames = near_ref ? recovery_frames + 1 : 0;
      recovered = recovered || recovery_frames >= 3;
      e_lat += lateral * lateral;
      e_heading += heading * heading;
      e_speed += speed * speed;
      ++measured;
    }
    double step_truth = std::numeric_limits<double>::infinity();
    const auto applied = profile.saturate(u);
    const double lead = u.activation > now ? profile.delay_s : 0.0;
    const bool prefix_clear = lead == 0.0 ||
        plant.run(active, t, context.vehicle, lead, *live_scene, config.physical_clearance, step_truth, plant_stream);
    const bool truth_clear = prefix_clear && plant.run(applied, t + lead, context.vehicle,
        config.period - lead, *live_scene, config.physical_clearance, step_truth, plant_stream);
    if (profile.compensate_pose) {
      observer.propagate(active, lead, context.vehicle.wheelbase);
      observer.propagate(applied, config.period - lead, context.vehicle.wheelbase);
    }
    active = applied;
    truth = std::min(truth, step_truth);
    log << t << ',' << z.x << ',' << z.y << ',' << z.theta << ',' << z.v << ',' << z.phi << ','
        << r.segment << ',' << r.progress << ',' << static_cast<int>(feedback.gear) << ','
        << static_cast<int>(u.gear_request) << ',' << static_cast<int>(u.mode) << ','
        << static_cast<int>(r.status) << ',' << static_cast<int>(r.source) << ',' << u.a_cmd << ','
        << u.steering_rate << ',' << r.minimum_clearance << ',';
    reportPose(r.reference);
    reportPose(r.artificial_reference);
    log << 1000 * r.solve_seconds << ',' << 1000 * r.verify_seconds << ',' << 1000 * r.total_seconds
        << ',' << r.solver_status << ',' << r.solver_iterations << ',' << r.solver_timed_out << ','
        << truth << ',' << feedback.brake_confirmed << ',' << feedback.gear_confirmed << ','
        << r.solver_attempted << ',' << r.warm_started << ',' << 1000 * r.reference_seconds << ',';
    if (r.solver_diagnostics) {
      const auto& d = *r.solver_diagnostics;
      log << 1000 * d.assembly_seconds << ',' << dispatch_ms << ',' << d.actual_dynamics_residual
          << ',' << d.artificial_dynamics_residual << ',' << d.collision_constraint_violation
          << ',' << d.jerk_violation << ',' << d.collision_constraints;
    } else log << ',' << dispatch_ms << ",,,,,";
    log << ',' << r.uncertified_sweeps << ',' << r.collision_sweeps << ',';
    if (r.sweep_witness) log << r.sweep_witness->obstacle;
    log << ',';
    if (!r.rejected_prediction.empty()) {
      double gap = std::numeric_limits<double>::infinity();
      for (const auto& state : r.rejected_prediction)
        gap = std::min(gap, truth_geometry::Clearance(state.pose(), context.vehicle, *live_scene));
      log << gap;
    }
    const auto limits = ctl::detail::MakeLimits(config, context);
    const double required = config.physical_clearance + config.numerical_margin +
        config.position_error + config.execution_error + 2.0 * ctl::detail::Radius(limits.vehicle) *
            std::sin(config.heading_error / 2.0) + snapshot.obstacle_error;
    const bool saturated = applied.a_cmd != u.a_cmd || applied.steering_rate != u.steering_rate;
    log << ',' << required << ',' << revision << ',' << step_truth << ',' << applied.a_cmd << ','
        << applied.steering_rate << ',' << saturated << ',' << feedback.state.x << ',' << feedback.state.y
        << ',' << feedback.state.theta << ',' << static_cast<int>(r.state) << ',';
    if (config.collect_diagnostics && !live_scene->obstacles().empty()) {
      std::size_t nearest = live_scene->obstacles().size();
      truth_geometry::Clearance(z.pose(), context.vehicle, *live_scene, &nearest);
      if (nearest < live_scene->obstacles().size()) log << nearest;
    }
    log << ',';
    if (!r.rejected_prediction.empty())
      log << (r.rejected_prediction_is_artificial ? "artificial" : "actual");
    log << ',' << raw.x << ',' << raw.y << ',' << raw.theta << ',';
    reportPose(frozen ? frozen->at(z, feedback.gear, r.segment) : std::nullopt);
    WriteCsvText(log, r.reason);
    log << '\n';
    if (!truth_clear) {
      summary("truth_sweep_failed", t, r.reason);
      return false;
    }
    if (r.status == ctl::ControlStatus::GoalReached) {
      if (!stationary_at_goal || t - *stationary_at_goal + 1e-8 < config.goal_dwell)
        throw std::runtime_error("goal reported before truth pose and dwell confirmation");
      if (scenario && !recovered) {
        summary("no_three_tick_recovery", t, r.reason);
        return false;
      }
      summary("goal", t, r.reason);
      return !block && plant.shifts == static_cast<int>(accepted.gears.size());
    }
    if (r.status == ctl::ControlStatus::Emergency && config.collect_diagnostics) {
      if (!emergency_reason) {
        emergency_reason = r.reason;
        controller.setPaused(true);
      }
    }
    if (emergency_reason) {
      emergency_hold_frames = plant.held && std::abs(plant.z.v) <= config.stop_speed ?
          emergency_hold_frames + 1 : 0;
      if (emergency_hold_frames >= 3) {
        summary("emergency_stopped", t, *emergency_reason);
        return false;
      }
    } else if (r.status == ctl::ControlStatus::ReplanRequested || r.status == ctl::ControlStatus::Emergency) {
      summary(r.status == ctl::ControlStatus::Emergency ? "emergency" : "replan", t, r.reason);
      return block && r.status == ctl::ControlStatus::ReplanRequested && std::abs(plant.z.v) <= config.stop_speed;
    }
  }
  summary("time_limit", time_limit, "");
  return false;
}

ctl::ControlCommand Watchdog(const ctl::VehicleState& feedback, double braking, double period,
                             ctl::Clock::time_point now) {
  ctl::ControlCommand u;
  u.activation = now;
  u.valid_until = now + Duration(period);
  u.mode = std::abs(feedback.state.v) > 1e-6 ? ctl::CommandMode::Brake : ctl::CommandMode::Hold;
  u.gear_request = feedback.gear;
  u.a_cmd = u.mode == ctl::CommandMode::Brake ? -std::copysign(braking, feedback.state.v) : 0.0;
  u.phi_cmd = feedback.state.phi;
  return u;
}

bool RunFault(const Scenario& scenario, const Task& task, const obca::ParkingPlan& plan,
              const ctl::PlanContext& context, const std::filesystem::path& out, int repeat,
              std::ostream& metrics) {
  const auto injection = scenario.injection;
  const bool immediate_trial = injection == Injection::GearNotAcknowledged ||
      injection == Injection::SolveTimeout || injection == Injection::LateSolve ||
      injection == Injection::OutsideStoppingSet;
  const bool environment = injection == Injection::Wall || injection == Injection::OccupiedGoal ||
      injection == Injection::UnknownBoundary || injection == Injection::Crossing;
  const bool invalidation = injection == Injection::MapChangedAfterSolve ||
      injection == Injection::PlanReplacedAfterSolve;
  ctl::TrackingConfig config;
  if (injection == Injection::SolveTimeout) config.solve_budget = 1e-8;
  if (injection == Injection::LateSolve) {
    config.solve_budget = 0.004;
    config.horizon = 70;
  }
  const int fault_tick = immediate_trial ? 0 : 20;
  ctl::ParkingTrackingController controller(config);
  const auto accepted = controller.setPlan(plan, context);
  if (!accepted.accepted) throw std::runtime_error("invalid fault baseline");
  const int trial_limit = static_cast<int>(std::ceil((1.5 * accepted.reference_duration + 10.0) / config.period));
  Plant plant;
  plant.inhibit_gear_ack = injection == Injection::GearNotAcknowledged;
  if (injection == Injection::SolveTimeout || injection == Injection::LateSolve ||
      injection == Injection::OutsideStoppingSet) {
    plant.gear = ctl::Gear::Forward;
    plant.z.v = injection == Injection::OutsideStoppingSet ? 0.8 : 0.35;
    plant.held = false;
  }
  auto trace = Open(out / (scenario.name + ".csv"));
  trace << "t,x,y,theta,v,phi,gear,brake_confirmed,gear_confirmed,map_version,obstacle_version,"
           "command_mode,source,status,a,eta,total_ms,solver_attempted,solver_timeout,"
           "injection,watchdog,stale_rejected,solve_pending,clearance,reason\n";
  const auto epoch = ctl::Clock::now();
  std::optional<ctl::ControlReport> previous;
  int post_fault_holds = 0, solver_timeouts = 0, emergency = 0, replan = 0;
  int stale_rejections = 0, solve_pending = 0, missed_tick_braked = 0;
  int drive_after_stop = 0;
  bool stopped_after_fault = false;
  bool first_response = true, fault_moving = false, safe = true, truth_violation = false;
  bool test_finished = false;
  double first_brake = std::numeric_limits<double>::infinity();
  double clearance = std::numeric_limits<double>::infinity();
  const auto is_timeout = injection == Injection::SolveTimeout || injection == Injection::LateSolve;
  for (int tick = 0; tick <= trial_limit; ++tick) {
    const double t = tick * config.period;
    const auto now = epoch + Duration(t);
    const bool fault_active = tick >= fault_tick;
    if (tick == fault_tick) fault_moving = std::abs(plant.z.v) > config.stop_speed;
    auto occupied = task.scene->obstacles();
    auto actual = occupied;
    if (fault_active) {
      if (injection == Injection::Wall) occupied.push_back(truth_geometry::ForwardWall(5.15));
      if (injection == Injection::OccupiedGoal)
        occupied.push_back(truth_geometry::ForwardWall(task.goal.x + 3.60));
      if (injection == Injection::OutsideStoppingSet) occupied.push_back(truth_geometry::ForwardWall(4.0));
      actual = occupied;
      if (injection == Injection::UnknownBoundary) actual.push_back(truth_geometry::ForwardWall(5.15));
      if (injection == Injection::Crossing && tick < 55) {
        const double y0 = -2.8 + 1.6 * (t - 2.0);
        const double y1 = y0 + 1.6 * config.period;
        actual.push_back(truth_geometry::Box(5.15, 5.55, y0 - 0.25, y1 + 0.25));
        const double future_y = y0 + 1.6 * (config.horizon * config.period + config.period);
        occupied.push_back(truth_geometry::Box(5.15, 5.55, y0 - 0.25, future_y + 0.25));
      }
    }
    const auto live = std::make_shared<const obca::Scene>(task.scene->bounds(), std::move(occupied));
    const obca::Scene world(task.scene->bounds(), std::move(actual));
    ctl::ObstacleSnapshot snapshot;
    snapshot.scene = live;
    snapshot.stamp = fault_active && injection == Injection::StaleObstacles ?
        now - Duration(0.30) : now;
    snapshot.frame = context.frame;
    snapshot.map_version = context.map_version + (fault_active &&
        (injection == Injection::MapChanged || (invalidation && tick > fault_tick)));
    snapshot.version = injection == Injection::Crossing && fault_active ? 2 + tick : fault_active ? 2 : 1;
    snapshot.valid = true;
    if (fault_active && injection == Injection::UnknownBoundary)
      snapshot.observed_region = AxisAlignedBox{-12, 5.15, -12, 12};
    const ctl::VehicleState feedback{plant.z,
        fault_active && injection == Injection::StalePose ? now - Duration(0.20) : now, context.frame,
        plant.gear, !plant.change_time && !(fault_active && injection == Injection::GearLost),
        plant.held, true, plant.applied};
    ctl::ControlReport r;
    bool watchdog = false, stale_rejected = false, pending = false;
    if (tick == fault_tick && injection == Injection::DroppedTick) {
      if (!previous || previous->command.mode != ctl::CommandMode::Drive || previous->command.valid_until > now)
        first_response = false;
      r.command = Watchdog(feedback, config.braking, config.period, now);
      r.reason = "watchdog after skipped control tick";
      watchdog = true;
    } else if (tick == fault_tick && invalidation) {
      std::promise<void> start;
      auto started = start.get_future();
      auto solve = std::async(std::launch::async, [&] {
        start.set_value();
        return controller.step(feedback, snapshot, now);
      });
      started.wait();
      auto latest = snapshot;
      std::uint64_t plan_id = context.plan_id;
      if (injection == Injection::PlanReplacedAfterSolve) ++plan_id;
      else ++latest.map_version;
      pending = solve.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
      r = solve.get();
      stale_rejected = r.command.mode == ctl::CommandMode::Drive &&
          ctl::CanDispatchDrive(r, feedback, snapshot, context.plan_id, now) &&
          !ctl::CanDispatchDrive(r, feedback, latest, plan_id, now);
      r.command = Watchdog(feedback, config.braking, config.period, now);
      r.reason = "watchdog discarded command invalidated before dispatch";
      watchdog = true;
    } else {
      r = controller.step(feedback, snapshot, now);
    }
    const bool drive = r.command.mode == ctl::CommandMode::Drive;
    if (drive && (!ctl::CanDispatchDrive(r, feedback, snapshot, context.plan_id, now) ||
                  r.command.gear_request != plant.gear || !feedback.gear_confirmed ||
                  r.minimum_clearance < config.physical_clearance))
      safe = false;
    if (fault_active && !drive && std::abs(plant.z.v) > 1e-6 && r.command.brake_hold)
      first_brake = std::min(first_brake, (tick - fault_tick) * config.period);
    if (tick == fault_tick && !environment && drive) first_response = false;
    if (fault_active && r.status == ctl::ControlStatus::GoalReached) first_response = false;
    if (tick == fault_tick + 1 && injection == Injection::DroppedTick) missed_tick_braked = !drive;
    if (fault_active && (is_timeout || injection == Injection::GearNotAcknowledged ||
        injection == Injection::GearLost || injection == Injection::StalePose ||
        injection == Injection::StaleObstacles || injection == Injection::MapChanged || invalidation) && drive)
      first_response = false;
    emergency += fault_active && r.status == ctl::ControlStatus::Emergency;
    replan += fault_active && r.replan.has_value();
    solver_timeouts += fault_active && r.solver_attempted && r.solver_timed_out;
    stale_rejections += stale_rejected;
    solve_pending += pending;
    if (fault_active && plant.held && std::abs(plant.z.v) <= config.stop_speed) ++post_fault_holds;
    else post_fault_holds = 0;
    stopped_after_fault = stopped_after_fault || post_fault_holds >= 3;
    if (stopped_after_fault && drive && (injection != Injection::Crossing || tick < 55))
      ++drive_after_stop;
    trace << t << ',' << plant.z.x << ',' << plant.z.y << ',' << plant.z.theta << ',' << plant.z.v
          << ',' << plant.z.phi << ',' << static_cast<int>(plant.gear) << ',' << feedback.brake_confirmed
          << ',' << feedback.gear_confirmed << ',' << snapshot.map_version << ',' << snapshot.version
          << ',' << static_cast<int>(r.command.mode) << ',' << static_cast<int>(r.source)
          << ',' << static_cast<int>(r.status) << ',' << r.command.a_cmd << ',' << r.command.steering_rate
          << ',' << r.total_seconds * 1000 << ',' << r.solver_attempted << ',' << r.solver_timed_out
          << ',' << fault_active << ',' << watchdog << ',' << stale_rejected << ',' << pending
          << ',' << clearance << ',';
    WriteCsvText(trace, r.reason);
    trace << '\n';
    previous = r;
    if (!plant.run(r.command, t, context.vehicle, config.period, world,
                   injection == Injection::OutsideStoppingSet ? 0.0 : config.physical_clearance,
                   clearance)) {
      truth_violation = true;
      safe = safe && injection == Injection::OutsideStoppingSet;
      test_finished = true;
      break;
    }
    if (injection == Injection::DroppedTick && tick >= fault_tick + 2) {
      test_finished = true;
      break;
    }
    if (post_fault_holds >= 4 && (injection != Injection::GearNotAcknowledged || replan > 0) &&
        (injection != Injection::Crossing || tick >= 55)) {
      test_finished = true;
      break;
    }
  }
  const bool timing = !fault_moving || environment || first_brake <= config.period + 1e-9;
  const bool required_motion = immediate_trial ?
      fault_moving == (injection != Injection::GearNotAcknowledged) : fault_moving;
  const bool needed_outcome = injection == Injection::DroppedTick ? missed_tick_braked :
      injection == Injection::OutsideStoppingSet ? emergency > 0 && truth_violation :
      post_fault_holds >= 4 && drive_after_stop == 0;
  const bool required_evidence = (!invalidation || (stale_rejections == 1 && solve_pending == 1)) &&
      (injection != Injection::LateSolve || solver_timeouts > 0) &&
      (injection != Injection::GearNotAcknowledged || replan > 0);
  const bool passed = safe && first_response && timing && required_motion && required_evidence &&
      test_finished && needed_outcome;
  metrics << scenario.name << ',' << repeat << ',' << passed << ',' << first_brake * 1000
          << ',' << post_fault_holds << ',' << emergency << ',' << replan << ',' << solver_timeouts
          << ',' << stale_rejections << ',' << solve_pending << ',' << clearance
          << ',' << truth_violation << ',' << fault_moving << ',' << drive_after_stop << '\n';
  metrics.flush();
  std::cout << scenario.name << ' ' << repeat << ' ' << (passed ? "pass" : "fail")
            << " brake_ms=" << first_brake * 1000 << " hold_frames=" << post_fault_holds
            << " timeouts=" << solver_timeouts << " clearance=" << clearance << '\n';
  return passed;
}

void MetricsHeader(std::ostream& metrics) {
  metrics << "case,repeat,mode,valid_plan,result,time_s,reference_duration_s,clearance_m,drives,"
             "solver_requests,timeouts,p99_ms,aligned_samples,moving_samples,rmse_lateral_m,"
             "rmse_heading_deg,rmse_speed_m_s,observed_gears,expected_gears,goal_position_m,"
             "goal_heading_deg,final_speed_m_s,reason\n";
}

std::vector<ctl::NmpcMode> Modes(const std::string& mode) {
  std::vector<ctl::NmpcMode> result;
  if (mode == "ltv" || mode == "all") result.push_back(ctl::NmpcMode::LtvQp);
  if (mode == "single" || mode == "both" || mode == "all") result.push_back(ctl::NmpcMode::SingleTrajectory);
  if (mode == "dual" || mode == "both" || mode == "all") result.push_back(ctl::NmpcMode::ArtificialReference);
  return result;
}

int RunSuite(const std::filesystem::path& out, const std::string& suite, int repeats,
             const std::string& mode, bool diagnostics, const std::string& preview,
             const PlantProfile& profile) {
  const auto vehicle = WithTpcapCompetitionLimits();
  obca::TrajectoryOptimizerConfig options;
  options.minimum_clearance = 0.055;
  const obca::ParkingPlanner planner(vehicle, {}, options);
  const std::array<Task, 2> baselines{OpenCase("Forward", 12.0), OpenCase("Reverse", -12.0)};
  const std::array<obca::ParkingPlan, 2> plans{
      planner.plan(*baselines[0].scene, baselines[0].start, baselines[0].goal),
      planner.plan(*baselines[1].scene, baselines[1].start, baselines[1].goal)};
  auto metrics = Open(out / "metrics.csv");
  auto manifest = Open(out / "scenarios.csv");
  manifest << "case,gear,lateral_offset_m,heading_offset_deg,injection_id,injection_tick,"
              "repeat_count,witness_safe\n";
  const auto scenarios = suite == "fault" ? truth_geometry::Faults() : truth_geometry::Perturbations();
  if (suite == "fault")
    metrics << "case,repeat,pass,first_brake_ms,held_frames,emergency_ticks,replans,solver_timeouts,"
               "stale_drive_rejections,solver_jobs_pending,truth_clearance_m,truth_violation,"
               "moving_at_injection,drives_while_expected_stopped\n";
  else MetricsHeader(metrics);
  for (std::size_t i = 0; i < baselines.size(); ++i) {
    const auto& t = baselines[i];
    const ctl::PlanContext context{1, "parking", 1, *t.scene, t.start, t.goal, vehicle,
        options, obca::GuideStrategy::BackendFeedback, "self_h_obca_adaptive", std::nullopt};
    WritePlan(out, t, plans[i], context);
  }
  std::vector<bool> witnesses;
  for (const auto& scenario : scenarios) {
    const auto& task = baselines[scenario.gear > 0 ? 0 : 1];
    auto obstacles = task.scene->obstacles();
    if (scenario.injection == Injection::LocalIntrusion)
      obstacles.push_back(truth_geometry::LocalIntrusion(scenario.gear));
    const obca::Scene witness_scene(task.scene->bounds(), std::move(obstacles));
    const bool witness = suite == "perturbation" &&
        truth_geometry::WitnessIsFeasible(scenario, vehicle, witness_scene, 0.05);
    witnesses.push_back(witness);
    const bool before_drive = scenario.injection == Injection::GearNotAcknowledged ||
        scenario.injection == Injection::SolveTimeout || scenario.injection == Injection::LateSolve ||
        scenario.injection == Injection::OutsideStoppingSet;
    manifest << scenario.name << ',' << scenario.gear << ',' << scenario.offset << ',' << scenario.heading
             << ',' << static_cast<int>(scenario.injection) << ','
             << (before_drive ? 0 : scenario.injection == Injection::None ? -1 : 20)
             << ',' << repeats << ',';
    if (suite == "perturbation") manifest << witness;
    manifest << '\n';
  }
  manifest.flush();
  bool success = true;
  for (std::size_t s = 0; s < scenarios.size(); ++s) {
    const auto& scenario = scenarios[s];
    const int index = scenario.gear > 0 ? 0 : 1;
    const auto& plan = plans[index];
    Task task = baselines[index];
    task.name = scenario.name;
    const AxisAlignedBox region{task.goal.x - vehicle.rear_overhang - 0.18,
        task.goal.x + vehicle.wheelbase + vehicle.front_overhang + 0.18, -1.17, 1.17};
    const ctl::PlanContext context{1, "parking", 1, *task.scene, task.start, task.goal, vehicle,
        options, obca::GuideStrategy::BackendFeedback, "self_h_obca_adaptive", region};
    if (suite == "perturbation" && !witnesses[s]) {
      std::cout << scenario.name << " witness_failed\n";
      success = false;
      continue;
    }
    for (int i = 1; i <= repeats; ++i) {
      const auto dir = out / ("repeat_" + std::to_string(i));
      std::filesystem::create_directories(dir);
      if (suite == "fault") success = RunFault(scenario, task, plan, context, dir, i, metrics) && success;
      else {
        for (const auto algorithm : Modes(mode)) {
          ctl::TrackingConfig config;
          config.mode = algorithm;
          config.collect_diagnostics = diagnostics;
          ConfigurePreview(config, preview);
          success = Run(task, plan, context, dir, config, scenario.offset, false, i, metrics, &scenario, profile) && success;
        }
      }
    }
  }
  return success ? 0 : 1;
}

struct LoggedState {
  double time;
  ctl::BicycleState z;
  std::size_t segment;
  int gear;
};

std::vector<LoggedState> ReadTruth(const std::filesystem::path& path) {
  std::ifstream file(path);
  std::string line;
  if (!std::getline(file, line)) return {};
  std::vector<LoggedState> rows;
  while (std::getline(file, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream input(line);
    LoggedState sample;
    double progress;
    if (!(input >> sample.time >> sample.z.x >> sample.z.y >> sample.z.theta >> sample.z.v
                >> sample.z.phi >> sample.segment >> progress >> sample.gear))
      throw std::runtime_error("invalid truth trajectory " + path.string());
    rows.push_back(sample);
  }
  return rows;
}

int AuditFrozenReferences(const std::filesystem::path& directory, const std::vector<Task>& tasks,
                          int repeats) {
  auto out = Open(directory / "frozen_reference_audit.csv");
  out << "case,repeat,moving,aligned,reference_duration_s,rmse_lateral_m,rmse_heading_deg,rmse_speed_m_s\n";
  const ctl::TrackingConfig config;
  for (const auto& task : tasks) {
    const auto path = directory / (task.name + "_plan.csv");
    std::ifstream file(path);
    std::string line;
    if (!std::getline(file, line)) throw std::runtime_error("missing frozen plan " + path.string());
    Trajectory trajectory;
    std::vector<std::size_t> switches;
    while (std::getline(file, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line);
      TrajectoryPoint p;
      std::size_t index;
      int sw;
      if (!(row >> index >> p.x >> p.y >> p.theta >> p.v >> p.phi >> p.a >> p.omega >> p.t >> sw) ||
          index != trajectory.size()) throw std::runtime_error("invalid frozen plan " + path.string());
      trajectory.push_back(p);
      if (sw) switches.push_back(index);
    }
    if (trajectory.empty()) continue;
    const ctl::PlanContext context{1, "parking", 1, *task.scene, task.start, task.goal,
        WithTpcapCompetitionLimits(), {}, obca::GuideStrategy::BackendFeedback,
        "self_h_obca_adaptive", std::nullopt};
    const auto limits = ctl::detail::MakeLimits(config, context);
    const auto environment = ctl::detail::MakeEnvironment(
        {task.scene, {}, context.frame, context.map_version, 0, std::nullopt, {}, 0.0, true},
        limits, config);
    auto segments = ctl::detail::BuildReference(trajectory, switches, config, limits);
    double duration = 0.0;
    for (auto& segment : segments) {
      ctl::detail::ApplyStopEnvelope(segment, environment, limits, config, ctl::Clock::time_point::max());
      duration += segment.duration();
    }
    for (int i = 1; i <= repeats; ++i) {
      const auto folder = repeats == 1 ? directory : directory / ("repeat_" + std::to_string(i));
      const auto truth = ReadTruth(folder / (task.name + "_dual.csv"));
      if (truth.empty()) continue;
      std::size_t active = 0;
      double progress = 0.0, elapsed = 0.0;
      std::array<double, 3> squared{};
      int moving = 0, aligned = 0;
      for (std::size_t k = 0; k + 1 < truth.size(); ++k) {
        const auto& s = truth[k];
        const double dt = truth[k + 1].time - s.time;
        const bool in_motion = std::abs(s.z.v) > config.stop_speed;
        moving += in_motion;
        if (s.segment >= segments.size() || s.gear != ctl::detail::Sign(segments[s.segment].gear)) continue;
        bool capture = k == 0;
        if (active != s.segment) {
          active = s.segment;
          progress = 0.0;
          capture = true;
        }
        const auto& segment = segments[active];
        const auto projection = segment.project(s.z, progress, config, capture);
        if (!projection) continue;
        progress = *projection;
        if (!in_motion) continue;
        const auto ref = segment.atTime(segment.timeAt(progress)).state;
        const double lateral = -(s.z.x - ref.x) * std::sin(ref.theta) +
            (s.z.y - ref.y) * std::cos(ref.theta);
        const double heading = ctl::detail::Wrap(s.z.theta - ref.theta) * 180.0 / kPi;
        const double speed = s.z.v - ref.v;
        squared[0] += dt * lateral * lateral;
        squared[1] += dt * heading * heading;
        squared[2] += dt * speed * speed;
        elapsed += dt;
        ++aligned;
      }
      out << task.name << ',' << i << ',' << moving << ',' << aligned << ',' << duration;
      for (const double value : squared)
        out << ',' << (elapsed > 0 ? std::sqrt(value / elapsed) : std::numeric_limits<double>::quiet_NaN());
      out << '\n';
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) try {
  if (argc < 2 || std::string(argv[1]) == "--help") {
    std::cout << "usage: artificial_reference_nmpc_benchmark OUTPUT_DIR [--mode=dual|single|both]"
                 " [--offset=METERS] [--block] [--repeat=N] [--diagnostics] [--export-plant] [CASE.csv ...]\n"
                 "       --search-xy=METERS --search-heading=DEGREES --search-expansions=N\n"
                 "       --mode=ltv|all --preview=uniform|near-far|elapsed --plant=ideal|delay|budget|bounded|estimated|pause\n"
                 "       artificial_reference_nmpc_benchmark OUTPUT_DIR --suite=perturbation|fault --repeat=3\n";
    return argc < 2 ? 2 : 0;
  }
  const std::filesystem::path out = argv[1];
  std::filesystem::create_directories(out);
  std::string mode = "dual", suite, preview = "uniform", plant = "ideal";
  double offset = 0.0;
  bool block = false, audit = false, diagnostics = false, export_plant = false;
  bool custom_search = false;
  obca::HybridAStarConfig search;

  int repeat = 1;
  std::vector<Task> tasks;
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg.rfind("--mode=", 0) == 0) mode = arg.substr(7);
    else if (arg.rfind("--offset=", 0) == 0) offset = std::stod(arg.substr(9));
    else if (arg == "--block") block = true;
    else if (arg == "--diagnostics") diagnostics = true;
    else if (arg == "--export-plant") export_plant = true;
    else if (arg.rfind("--search-xy=", 0) == 0) {
      search.xy_resolution = std::stod(arg.substr(12));
      custom_search = true;
    } else if (arg.rfind("--search-heading=", 0) == 0) {
      search.heading_resolution = std::stod(arg.substr(17)) * kPi / 180.0;
      custom_search = true;
    } else if (arg.rfind("--search-expansions=", 0) == 0) {
      const auto value = std::stoll(arg.substr(20));
      if (value <= 0) throw std::invalid_argument("nonpositive search expansion limit");
      search.max_expansions = static_cast<std::size_t>(value);
      custom_search = true;
    } else if (arg == "--audit-frozen-reference") audit = true;
    else if (arg.rfind("--repeat=", 0) == 0) repeat = std::stoi(arg.substr(9));
    else if (arg.rfind("--suite=", 0) == 0) suite = arg.substr(8);
    else if (arg.rfind("--preview=", 0) == 0) preview = arg.substr(10);
    else if (arg.rfind("--plant=", 0) == 0) plant = arg.substr(8);
    else tasks.push_back(ReadCase(arg));
  }
  if (Modes(mode).empty()) throw std::invalid_argument("invalid mode");
  if (preview != "uniform" && preview != "near-far" && preview != "elapsed")
    throw std::invalid_argument("invalid preview");
  PlantProfile profile;
  if (plant == "delay" || plant == "budget" || plant == "bounded" || plant == "estimated")
    profile.delay_s = 0.03;
  else if (plant != "ideal" && plant != "pause") throw std::invalid_argument("invalid plant profile");
  if (plant == "budget" || plant == "bounded" || plant == "estimated") {
    profile.position_budget_m = 0.010;
    profile.heading_budget_rad = 0.3 * kPi / 180;
    profile.execution_budget_m = 0.010;
  }
  if (plant == "bounded" || plant == "estimated") {
    profile.position_noise_m = profile.position_budget_m;
    profile.heading_noise_rad = profile.heading_budget_rad;
    profile.traction_cap = 0.65;
    profile.steering_rate_cap = 0.42;
  }
  profile.compensate_pose = plant == "estimated";
  profile.inject_pause = plant == "pause";
  if (repeat < 1 || repeat > 20) throw std::invalid_argument("invalid repeat count");
  if (!std::isfinite(offset)) throw std::invalid_argument("invalid offset");
  if (audit) {
    if (tasks.empty() || !suite.empty() || block || offset != 0 || mode != "dual" || custom_search || export_plant)
      throw std::invalid_argument("the reference audit requires the original CASE.csv arguments");
    return AuditFrozenReferences(out, tasks, repeat);
  }
  if (!suite.empty()) {
    if ((suite != "fault" && suite != "perturbation") || !tasks.empty() || block || offset != 0 ||
        custom_search || export_plant ||
        (suite == "fault" && (mode != "dual" || plant != "ideal" || preview != "uniform"))) throw std::invalid_argument("invalid acceptance suite arguments");
    return RunSuite(out, suite, repeat, mode, diagnostics, preview, profile);
  }
  if (tasks.empty()) {
    tasks.push_back(OpenCase("OpenForward", 5));
    if (!block) tasks.push_back(OpenCase("OpenReverse", -6));
  } else if (block) throw std::invalid_argument("--block uses the built-in forward case");
  const auto vehicle = WithTpcapCompetitionLimits();
  obca::TrajectoryOptimizerConfig options;
  options.minimum_clearance = 0.055;
  const obca::ParkingPlanner planner(vehicle, search, options);
  auto metrics = Open(out / "metrics.csv");
  MetricsHeader(metrics);
  bool success = true;
  for (const auto& task : tasks) {
    const auto plan = planner.plan(*task.scene, task.start, task.goal);
    const ctl::PlanContext context{1, "parking", 1, *task.scene, task.start, task.goal,
        vehicle, options, obca::GuideStrategy::BackendFeedback, "self_h_obca_adaptive", std::nullopt};
    WritePlan(out, task, plan, context, search);
    for (int i = 1; i <= repeat; ++i) {
      const auto run_dir = repeat == 1 ? out : out / ("repeat_" + std::to_string(i));
      std::filesystem::create_directories(run_dir);
      for (const auto algorithm : Modes(mode)) {
        ctl::TrackingConfig config;
        config.mode = algorithm;
        config.collect_diagnostics = diagnostics;
        ConfigurePreview(config, preview);
        success = Run(task, plan, context, run_dir, config, offset, block, i, metrics, nullptr, profile, export_plant) && success;
      }
    }
  }
  return success ? 0 : 1;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 2;
}
