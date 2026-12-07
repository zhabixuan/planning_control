#include "tracking_internal.hpp"

#include <condition_variable>
#include <future>
#include <mutex>
#include <thread>

namespace planning_control::control {
namespace {

using namespace detail;

bool Positive(double x) { return std::isfinite(x) && x > 0; }
bool Nonnegative(double x) { return std::isfinite(x) && x >= 0; }

void ValidateConfig(const TrackingConfig& c) {
  for (const double x : {c.period, c.solve_budget, c.forward_speed, c.reverse_speed, c.acceleration,
          c.jerk, c.steering, c.steering_rate, c.reference_acceleration, c.reference_braking,
          c.braking, c.lateral_acceleration, c.approach_speed, c.approach_distance,
          c.max_state_age, c.max_obstacle_age, c.stop_speed, c.switch_position, c.switch_heading,
          c.goal_position, c.goal_heading, c.goal_dwell, c.terminal_overshoot, c.gear_timeout,
          c.stall_timeout, c.lateral_corridor, c.longitudinal_corridor, c.heading_corridor})
    if (!Positive(x)) throw std::invalid_argument("invalid positive tracking parameter");
  for (const double x : {c.physical_clearance, c.position_error, c.heading_error,
          c.execution_error, c.numerical_margin, c.execution_delay})
    if (!Nonnegative(x)) throw std::invalid_argument("invalid tracking error budget");
  if (c.horizon < 2 || c.horizon > 100 || c.max_iterations < 1 || c.solve_budget >= c.period ||
      c.period > 1.0 || c.execution_delay >= c.period || c.max_state_age > 1.0 ||
      c.max_obstacle_age > 30.0 || c.gear_timeout > 60.0 || c.stall_timeout > 60.0 ||
      c.goal_dwell > 60.0 || c.steering >= kPi / 2 || c.heading_error > kPi ||
      c.heading_corridor >= kPi || c.braking > c.acceleration ||
      c.physical_clearance + c.numerical_margin <= 0.0)
    throw std::invalid_argument("inconsistent tracking limits");
}

bool GoodReplay(const obca::ReplayReport& report) {
  return report.success && report.limits_satisfied && !report.timed_out &&
      report.sweep == obca::SweepStatus::Clear &&
      report.maximum_position_deviation <= kNativeTolerance &&
      report.maximum_heading_deviation <= kNativeTolerance &&
      report.maximum_speed_deviation <= kNativeTolerance &&
      report.minimum_clearance_lower_bound >= 0.0;
}

std::vector<Motion> Motions(const Branch& branch, const PredictionGrid& grid) {
  std::vector<Motion> motions;
  motions.reserve(branch.u.size());
  for (std::size_t j = 0; j < branch.u.size(); ++j) motions.push_back({branch.u[j], grid.step(j)});
  return motions;
}

bool Near(const BicycleState& a, const BicycleState& b, double position, double heading) {
  return PositionError(a, b) <= position && std::abs(Wrap(a.theta - b.theta)) <= heading;
}

std::vector<Motion> WithStop(std::vector<Motion> actions, const BicycleState& z, double braking) {
  if (const auto stop = BrakeToStop(z, braking)) actions.push_back(*stop);
  return actions;
}

bool RegularInput(BicycleState& z, BicycleInput& u, BicycleInput previous, const Limits& limits,
                  Gear gear, double h, double jerk_delta) {
  const int g = Sign(gear);
  const double q = g * z.v;
  if (!Finite(z) || !Finite(u) || q < -kPhysicalTolerance ||
      q > limits.speed(gear) + kPhysicalTolerance ||
      std::abs(z.phi) > limits.steering + kPhysicalTolerance) return false;
  const double a_min = std::max({-limits.acceleration, previous.a - jerk_delta,
      g > 0 ? -q / h : (q - limits.speed(gear)) / h});
  const double a_max = std::min({limits.acceleration, previous.a + jerk_delta,
      g > 0 ? (limits.speed(gear) - q) / h : q / h});
  const double eta_min = std::max(-limits.rate, (-limits.steering - z.phi) / h);
  const double eta_max = std::min(limits.rate, (limits.steering - z.phi) / h);
  if (a_min > a_max || eta_min > eta_max || u.a < a_min - 3e-5 ||
      u.a > a_max + 3e-5 || u.eta < eta_min - 3e-5 || u.eta > eta_max + 3e-5) return false;
  u.a = std::clamp(u.a, a_min, a_max);
  u.eta = std::clamp(u.eta, eta_min, eta_max);
  z = AdvanceBicycle(z, u, h, limits.vehicle.wheelbase);
  return Finite(z);
}

bool ReplayBranch(Branch& branch, BicycleState start, BicycleInput previous,
                  const Limits& limits, Gear gear, const TrackingConfig& config,
                  const PredictionGrid& grid) {
  if (branch.z.size() != branch.u.size() + 1 || branch.z.size() != grid.times.size()) return false;
  auto z = start;
  for (std::size_t j = 0; j < branch.u.size(); ++j) {
    if (!RegularInput(z, branch.u[j], previous, limits, gear, grid.step(j),
                      config.jerk * grid.jerkInterval(j))) return false;
    const auto& p = branch.z[j + 1];
    if (!Near(z, p, 1e-3, 1e-3) || std::abs(z.v - p.v) > 1e-3 ||
        std::abs(z.phi - p.phi) > 1e-3) return false;
    branch.z[j] = start;
    start = z;
    previous = branch.u[j];
  }
  branch.z.back() = z;
  return true;
}

// A timed-out IPOPT call cannot occupy the command-publishing thread. Each
// future owns exactly one immutable tick request. Late results have no consumer.
class SolverWorker {
 public:
  SolverWorker() : worker_([this] { run(); }) {}
  ~SolverWorker() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
  }

  std::future<NmpcResult> submit(NmpcRequest request) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (busy_) return {};
    job_.emplace(Job{std::move(request), {}});
    auto future = job_->completion.get_future();
    busy_ = true;
    ready_.notify_one();
    return future;
  }

 private:
  struct Job {
    NmpcRequest request;
    std::promise<NmpcResult> completion;
  };

  void run() {
    for (;;) {
      std::optional<Job> job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [&] { return stopping_ || job_.has_value(); });
        if (stopping_) return;
        job.swap(job_);
      }
      NmpcResult result;
      std::exception_ptr error;
      try {
        result = SolveNmpc(std::move(job->request));
      } catch (...) {
        error = std::current_exception();
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
      }
      // Let the next tick submit as soon as the completed solve is visible.
      if (error) job->completion.set_exception(error);
      else job->completion.set_value(std::move(result));
    }
  }

  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Job> job_;
  bool stopping_ = false, busy_ = false;
  std::thread worker_;
};

}  // namespace

struct ParkingTrackingController::Impl {
  explicit Impl(TrackingConfig c) : config(std::move(c)) { ValidateConfig(config); }

  struct Plan {
    PlanContext context;
    Limits limits;
    std::vector<Segment> segments;
  };

  TrackingConfig config;
  SolverWorker solver;
  const PredictionGrid grid = MakePredictionGrid(config);
  std::optional<Clock::time_point> reference_clock_start;
  double reference_start_phase = 0.0;
  std::optional<Plan> plan;
  std::optional<Clock::time_point> last_tick, last_feedback, dwell_start, gear_start, stall_start;
  std::size_t segment = 0;
  std::uint64_t sequence = 0;
  std::optional<std::pair<std::uint64_t, std::uint64_t>> obstacle_generation;
  std::uint64_t warm_version = 0;
  double progress = 0.0, stall_progress = 0.0;
  int brake_frames = 0, stopped_failures = 0, recovery_frames = 0;
  bool captured = false, used_shift = false, replan_sent = false, terminal_pending = false;
  bool waiting_gear = false, tracking_engaged = false, emergency_latched = false;
  bool paused = false, reacquire = false;
  Branch warm_actual, warm_artificial;
  std::string replan_reason;

  void clearWarm() {
    warm_actual = {};
    warm_artificial = {};
    used_shift = false;
  }

  void resetSegment() {
    progress = stall_progress = 0.0;
    brake_frames = stopped_failures = 0;
    captured = terminal_pending = tracking_engaged = reacquire = false;
    dwell_start.reset();
    reference_clock_start.reset();
    gear_start.reset();
    waiting_gear = false;
    stall_start.reset();
    clearWarm();
  }

  void resetPlan() {
    segment = 0;
    replan_sent = false;
    replan_reason.clear();
    resetSegment();
  }

  std::optional<ObstaclePieceId> pieceId(const ObstacleSnapshot& snapshot,
                                         const Certificate& cert) const {
    if (!cert.obstacle || *cert.obstacle >= snapshot.scene->obstacles().size()) return {};
    const auto i = *cert.obstacle;
    return snapshot.ids.empty() ? ObstaclePieceId{i, 0} : snapshot.ids[i];
  }

  ControlReport step(const VehicleState& feedback, const ObstacleSnapshot& snapshot,
                     Clock::time_point now) {
    const auto began = Clock::now();
    auto verification = Clock::duration::zero();
    const auto finish = [&](ControlReport report) {
      report.verify_seconds = Seconds(verification);
      report.total_seconds = Seconds(Clock::now() - began);
      return report;
    };
    const auto deadline = began + Duration(config.period);
    const auto solve_deadline = began + Duration(config.solve_budget);
    const auto activation = now + Duration(config.execution_delay);
    const auto& z = feedback.state;
    const bool gear_valid = feedback.gear == Gear::Forward || feedback.gear == Gear::Reverse ||
        feedback.gear == Gear::Neutral;
    const bool fresh_tick = !last_tick || now > *last_tick;
    const bool continuous_tick = !last_tick || now - *last_tick <= Duration(1.5 * config.period);
    const bool fresh_feedback = !last_feedback || feedback.stamp > *last_feedback;
    if (fresh_tick) last_tick = now;
    ControlReport report;
    report.plan_id = plan ? plan->context.plan_id : 0;
    report.feedback_stamp = feedback.stamp;
    report.obstacle_stamp = snapshot.stamp;
    report.frame = feedback.frame;
    report.map_version = snapshot.map_version;
    report.obstacle_version = snapshot.version;
    report.segment = segment;
    report.progress = progress;
    report.command.sequence = ++sequence;
    report.command.gear_request = gear_valid ? feedback.gear : Gear::Neutral;
    report.command.phi_cmd = std::isfinite(z.phi) ? z.phi : 0.0;
    report.command.activation = now;
    report.command.valid_until = now + Duration(config.period);
    report.source = CommandSource::Supervisor;
    const auto stop = [&](bool emergency, std::string reason) {
      if (emergency) {
        report.state = ControllerState::Emergency;
        report.status = ControlStatus::Emergency;
        report.command.mode = CommandMode::EmergencyBrake;
        emergency_latched = true;
        recovery_frames = 0;
        brake_frames = 0;
        dwell_start.reset();
        terminal_pending = false;
        clearWarm();
      } else {
        report.command.mode = std::abs(z.v) > 1e-6 ? CommandMode::Brake : CommandMode::Hold;
      }
      const double b = plan ? plan->limits.braking : config.braking;
      report.command.a_cmd = std::isfinite(z.v) && std::abs(z.v) > 1e-6 ?
          -std::copysign(b, z.v) : 0.0;
      report.command.v_target = 0.0;
      report.command.brake_hold = true;
      report.reason = std::move(reason);
    };

    const bool valid_state = feedback.valid && gear_valid && Finite(z) && Finite(feedback.applied) &&
        feedback.stamp <= now && now - feedback.stamp <= Duration(config.max_state_age);
    if (!plan) {
      stop(!valid_state || std::abs(z.v) > config.stop_speed, "awaiting a certified plan");
      return finish(std::move(report));
    }
    const auto& context = plan->context;
    const auto& limits = plan->limits;
    const auto key = std::make_pair(snapshot.map_version, snapshot.version);
    const bool valid_map = snapshot.valid && snapshot.scene && snapshot.frame == context.frame &&
        snapshot.stamp <= now && now - snapshot.stamp <= Duration(config.max_obstacle_age) &&
        snapshot.coverage_until >= now && Nonnegative(snapshot.obstacle_error) &&
        (snapshot.ids.empty() || snapshot.ids.size() == snapshot.scene->obstacles().size()) &&
        (!snapshot.observed_region || ValidBox(*snapshot.observed_region)) &&
        (!obstacle_generation || key >= *obstacle_generation);
    if (!valid_state || !valid_map || feedback.frame != context.frame || !fresh_tick ||
        (!fresh_feedback && last_feedback && feedback.stamp != *last_feedback)) {
      stop(true, "invalid or stale feedback or obstacle snapshot");
      return finish(std::move(report));
    }
    if (fresh_feedback) last_feedback = feedback.stamp;
    obstacle_generation = key;
    if ((!feedback.gear_confirmed && tracking_engaged && !waiting_gear) ||
        (std::abs(z.v) > config.stop_speed && (!feedback.gear_confirmed ||
            feedback.gear == Gear::Neutral || Sign(feedback.gear) * z.v < -kPhysicalTolerance))) {
      stop(true, "motion without a compatible confirmed gear");
      return finish(std::move(report));
    }
    auto estimated = z;
    estimated.theta = Wrap(estimated.theta);
    const auto env = MakeEnvironment(snapshot, limits, config);
    const auto certify = [&](BicycleState start, const std::vector<Motion>& motions,
                             const std::optional<Gate>& gate = std::nullopt,
                             double time_offset = 0.0) {
      const auto before = Clock::now();
      double duration = 0.0;
      for (const auto& m : motions) duration += m.duration;
      Certificate cert;
      if (snapshot.coverage_until == Clock::time_point::max() ||
          duration + time_offset <= Seconds(snapshot.coverage_until - feedback.stamp))
        cert = VerifyMotion(env, limits, start, motions, deadline, gate);
      verification += Clock::now() - before;
      if (config.collect_diagnostics) {
        report.uncertified_sweeps += cert.status == obca::SweepStatus::Uncertified;
        report.collision_sweeps += cert.status == obca::SweepStatus::Collision;
        if (!cert.clear && cert.obstacle) report.sweep_witness = pieceId(snapshot, cert);
      }
      return cert;
    };
    const auto note = [&](const Certificate& cert) {
      report.minimum_clearance = cert.clearance;
      report.obstacle = pieceId(snapshot, cert);
    };

    std::vector<Motion> prefix;
    const double delay = Seconds(activation - feedback.stamp);
    if (delay > 0.0) {
      const auto u = feedback.applied;
      const double predicted_v = z.v + u.a * delay;
      if (std::abs(u.a) > limits.vehicle.max_acceleration + kPhysicalTolerance ||
          std::abs(u.eta) > limits.vehicle.max_steering_rate + kPhysicalTolerance ||
          (feedback.gear == Gear::Neutral ? std::abs(predicted_v) > kPhysicalTolerance :
              Sign(feedback.gear) * predicted_v < -kPhysicalTolerance)) {
        stop(true, "old-command prefix is incompatible with limits");
        return finish(std::move(report));
      }
      prefix.push_back({u, delay});
      estimated = AdvanceBicycle(estimated, u, delay, context.vehicle.wheelbase);
    }
    const auto fallback = certify(z, WithStop(prefix, estimated, limits.braking));
    note(fallback);
    if (!fallback.clear) {
      stop(true, "current-state stopping sweep is uncertified");
      return finish(std::move(report));
    }
    const auto hold = [&](std::string reason) {
      stop(false, std::move(reason));
      report.command.activation = activation;
      report.command.valid_until = activation + Duration(config.period);
      report.command.phi_cmd = estimated.phi;
      const bool moving = std::abs(estimated.v) > 1e-9;
      report.command.mode = moving ? CommandMode::Brake : CommandMode::Hold;
      report.command.a_cmd = moving ? -std::copysign(limits.braking, estimated.v) : 0.0;
    };
    if (!continuous_tick || !fresh_feedback) {
      clearWarm();
      brake_frames = 0;
      dwell_start.reset();
      report.state = ControllerState::Hold;
      hold("control tick or feedback sample was missed");
      return finish(std::move(report));
    }
    if (emergency_latched) {
      const bool stationary = std::abs(z.v) <= 1e-4 && std::abs(estimated.v) <= 1e-4;
      recovery_frames = stationary && feedback.gear_confirmed && feedback.brake_confirmed ?
          recovery_frames + 1 : 0;
      hold("waiting for three fresh brake-confirmed samples after emergency");
      report.state = ControllerState::Emergency;
      report.status = ControlStatus::Emergency;
      if (recovery_frames >= 3) {
        emergency_latched = false;
        tracking_engaged = false;
        stall_start.reset();
      }
      return finish(std::move(report));
    }
    if (snapshot.map_version != context.map_version) replan_reason = "planning map version changed";
    const auto replan = [&](const std::string& reason) {
      if (replan_reason.empty()) replan_reason = reason;
      clearWarm();
      report.state = ControllerState::Replan;
      hold(replan_reason);
      if (std::abs(z.v) <= 1e-4 && feedback.brake_confirmed) {
        report.status = ControlStatus::ReplanRequested;
        if (!replan_sent) {
          report.replan = ReplanRequest{context.plan_id, snapshot.map_version, snapshot.version, env.scene,
              {z.x, z.y, z.theta, z.v, z.phi, feedback.applied.a}, context.goal,
              replan_reason, report.obstacle};
          replan_sent = true;
        }
      }
    };
    if (!replan_reason.empty()) {
      replan(replan_reason);
      return finish(std::move(report));
    }

    if (paused) {
      report.state = ControllerState::Hold;
      hold("task paused");
      return finish(std::move(report));
    }

    const auto target = StateOf(context.goal);
    const bool parked_inside = !context.parking_region ||
        InParkingRegion(z, limits.vehicle, *context.parking_region, env.required);
    const auto goal = [&] {
      report.state = ControllerState::Hold;
      const bool in_pose = Near(z, target, config.goal_position, config.goal_heading) && parked_inside &&
          Near(fallback.end, target, config.goal_position, config.goal_heading) &&
          (!context.parking_region ||
              InParkingRegion(fallback.end, limits.vehicle, *context.parking_region, env.required));
      if (in_pose && std::abs(z.v) <= config.stop_speed && feedback.brake_confirmed) {
        if (!dwell_start) dwell_start = now;
      } else {
        dwell_start.reset();
      }
      hold(in_pose ? "waiting for stationary parking confirmation" : "parking pose outside tolerance");
      if (dwell_start && now - *dwell_start >= Duration(config.goal_dwell)) {
        report.status = ControlStatus::GoalReached;
        report.reason = "parked pose and brake hold confirmed";
      }
      return in_pose;
    };

    if (plan->segments.empty()) {
      if (!goal()) replan("stationary plan does not match the current parking pose");
      return finish(std::move(report));
    }
    const auto& path = plan->segments[segment];
    if (!captured && !Near(z, path.atTime(0.0).state, config.longitudinal_corridor, 0.50)) {
      replan("feedback is incompatible with the start of the active segment");
      return finish(std::move(report));
    }
    const bool last = segment + 1 == plan->segments.size();
    const bool terminal_pose = Near(z, last ? target : path.end,
        last ? config.goal_position : config.switch_position,
        last ? config.goal_heading : config.switch_heading);
    const bool stopping_pose = Near(fallback.end, last ? target : path.end,
        last ? config.goal_position : config.switch_position,
        last ? config.goal_heading : config.switch_heading);
    const bool at_end = (terminal_pending || path.length() - progress <= 0.26) && terminal_pose &&
        stopping_pose && std::abs(z.v) <= config.stop_speed;
    const auto holdGear = [&] {
      report.state = ControllerState::WaitGearAck;
      waiting_gear = true;
      if (!gear_start) gear_start = now;
      if (now - *gear_start > Duration(config.gear_timeout)) {
        replan("gear or entry steering confirmation timed out");
        return false;
      }
      hold("waiting for confirmed gear and entry steering");
      if (std::abs(z.v) > config.stop_speed || !feedback.brake_confirmed) return false;
      // Do not request a gear when any predicted old command would roll the car.
      if (std::abs(estimated.v) > 1e-6) return false;
      report.command.gear_request = path.gear;
      const bool aligned = std::abs(path.entry_steer - estimated.phi) <= 0.012;
      if (config.steer_at_rest && !aligned && std::abs(z.v) <= 1e-6) {
        const double eta = std::clamp((path.entry_steer - estimated.phi) / config.period,
                                      -limits.rate, limits.rate);
        auto actions = prefix;
        actions.push_back({{0, eta}, config.period});
        const auto steering = certify(z, actions);
        if (steering.clear) {
          report.command.steering_rate = eta;
          report.command.phi_cmd = estimated.phi + eta * config.period;
          report.command.activation = activation;
          report.command.valid_until = activation + Duration(config.period);
          note(steering);
        }
      }
      return feedback.gear_confirmed && feedback.gear == path.gear &&
          (!config.steer_at_rest || aligned);
    };
    if (!tracking_engaged || waiting_gear) {
      if (feedback.gear_confirmed && feedback.gear == path.gear && !waiting_gear &&
          std::abs(z.v) > config.stop_speed && segment == 0) {
        tracking_engaged = true;
      } else {
        if (!holdGear()) return finish(std::move(report));
        tracking_engaged = true;
        waiting_gear = false;
        gear_start.reset();
        clearWarm();
      }
    } else if (!feedback.gear_confirmed || feedback.gear != path.gear) {
      stop(true, "confirmed tracking gear changed");
      return finish(std::move(report));
    }

    if (at_end) {
      terminal_pending = true;
      if (last) {
        if (!goal()) replan("goal pose or parking region cannot be reached on the current segment");
      } else {
        report.state = ControllerState::StopAtSwitch;
        hold("waiting for three brake-confirmed samples at the switch");
        brake_frames = feedback.brake_confirmed ? brake_frames + 1 : 0;
        if (brake_frames >= 3) {
          ++segment;
          resetSegment();
          waiting_gear = true;
          gear_start = now;
        }
      }
      return finish(std::move(report));
    }
    if (terminal_pending) {
      replan("vehicle moved outside the confirmed terminal pose");
      return finish(std::move(report));
    }

    const auto reference_start = Clock::now();
    const bool capture = !captured || reacquire;
    const auto projection = path.project(z, progress, config, capture);
    const auto activation_projection = delay > 0.0 ?
        path.project(estimated, progress, config, capture) : projection;
    if (!projection || !activation_projection) {
      replan("vehicle is outside the active segment capture range");
      return finish(std::move(report));
    }
    captured = true;
    reacquire = false;
    progress = *projection;
    report.progress = progress;
    const double remaining = path.length() - progress;
    report.state = remaining <= config.approach_distance ?
        (last ? ControllerState::FinalApproach : ControllerState::StopAtSwitch) :
        ControllerState::TrackSegment;

    const auto track_gate = remaining <= config.approach_distance + limits.speed(path.gear) *
        grid.times.back() ?
        std::optional<Gate>(Gate{path.end, path.gear, config.approach_distance,
                                config.terminal_overshoot}) : std::nullopt;
    const auto finish_position = fallback.end;
    if (track_gate && track_gate->near(finish_position) &&
        track_gate->longitudinal(finish_position) > track_gate->overshoot) {
      replan("stopping path overshoots the current segment");
      return finish(std::move(report));
    }
    if (warm_version != snapshot.version) clearWarm();

    if (!stall_start || progress - stall_progress >= 0.05) {
      stall_start = now;
      stall_progress = progress;
    }
    if (now - *stall_start >= Duration(config.stall_timeout)) {
      replan("no physical progress on the active segment");
      return finish(std::move(report));
    }

    // Feedback drives the phase. All preview fields use the same retimed clock.
    double phase = path.timeAt(std::max(progress, *activation_projection));
    if (config.elapsed_reference_for_comparison) {
      if (!reference_clock_start) {
        reference_clock_start = activation;
        reference_start_phase = phase;
      }
      phase = reference_start_phase + Seconds(activation - *reference_clock_start);
    }
    std::vector<ReferenceSample> ref;
    const double plan_speed = std::abs(path.atTime(phase).state.v);
    const double start_scale = plan_speed > 1e-6 ?
        std::min(1.0, (std::abs(estimated.v) + 0.10) / plan_speed) : 1.0;
    const double scale_rate = config.reference_acceleration / std::max(plan_speed, 0.30);
    const double ramp_time = (1.0 - start_scale) / scale_rate;
    for (const double t : grid.times) {
      const double ramp = std::min(t, ramp_time);
      const double scale = start_scale + scale_rate * ramp;
      auto sample = path.atTime(phase + ramp * (start_scale + 0.5 * scale_rate * ramp) +
                               t - ramp);
      sample.input.a = sample.input.a * scale * scale +
          (t < ramp_time ? scale_rate * sample.state.v : 0.0);
      sample.state.v *= scale;
      sample.input.eta *= scale;
      ref.push_back(sample);
    }
    const double heading_offset = estimated.theta - ref.front().state.theta;
    estimated.theta = ref.front().state.theta + Wrap(heading_offset);
    report.reference = ref.front().state;
    report.reference_seconds = Seconds(Clock::now() - reference_start);
    const int g = Sign(path.gear);
    if (Sign(feedback.gear) * estimated.v < -kPhysicalTolerance ||
        g * estimated.v > limits.speed(path.gear) + kPhysicalTolerance ||
        std::abs(estimated.phi) > limits.steering + kPhysicalTolerance) {
      replan("feedback exceeds active control limits");
      return finish(std::move(report));
    }

    BicycleState artificial = ref.front().state;
    BicycleInput prev_artificial = feedback.applied;
    if (warm_artificial.z.size() > 1 &&
        Near(warm_artificial.z[1], artificial, 0.28, 0.24)) {
      artificial = warm_artificial.z[1];
      prev_artificial = warm_artificial.u[0];
    }
    if (config.mode == NmpcMode::ArtificialReference) {
      const auto cert = certify(artificial, {});
      if (!cert.clear || !Near(artificial, estimated, 0.40, 0.33)) {
        artificial = estimated;
        prev_artificial = feedback.applied;
        warm_artificial = {};
      }
    }

    const auto in_corridor = [&](const Branch& branch, const BicycleState& initial) {
      if (branch.z.size() != ref.size()) return false;
      const auto& anchor = ref.front().state;
      for (std::size_t j = 1; j < branch.z.size(); ++j) {
        const auto& q = ref[j].state;
        const auto& s = branch.z[j];
        const Eigen::Vector2d along{std::cos(q.theta), std::sin(q.theta)};
        const Eigen::Vector2d lateral{-along.y(), along.x()};
        const Eigen::Vector2d error{s.x - q.x, s.y - q.y};
        const Eigen::Vector2d initial_error{initial.x - anchor.x, initial.y - anchor.y};
        const double ease = std::max(0.0, 1.0 - grid.times[j] / 1.5);
        if (std::abs(error.dot(along)) > config.longitudinal_corridor +
                ease * std::abs(initial_error.dot(along)) + 1e-3 ||
            std::abs(error.dot(lateral)) > config.lateral_corridor +
                ease * std::abs(initial_error.dot(lateral)) + 1e-3 ||
            std::abs(Wrap(s.theta - q.theta)) > config.heading_corridor +
                ease * std::abs(Wrap(initial.theta - anchor.theta)) + 1e-3) return false;
      }
      return true;
    };
    std::string rejection;
    const auto publish = [&](NmpcResult candidate, CommandSource source) {
      const bool dual = config.mode == NmpcMode::ArtificialReference;
      if (!candidate.feasible || Clock::now() >= deadline ||
          !ReplayBranch(candidate.actual, estimated, feedback.applied, limits, path.gear, config, grid) ||
          !in_corridor(candidate.actual, estimated) ||
          (dual && (!ReplayBranch(candidate.artificial, artificial, prev_artificial,
                                  limits, path.gear, config, grid) ||
                    !in_corridor(candidate.artificial, artificial)))) {
        if (candidate.feasible) rejection = "prediction failed dynamics, input, or corridor verification";
        return false;
      }
      auto motions = Motions(candidate.actual, grid);
      const auto first = motions.front();
      const auto actual = certify(estimated, motions, track_gate, delay);
      if (!actual.clear) {
        rejection = "actual prediction sweep not certified";
        if (config.collect_diagnostics) {
          report.rejected_prediction = std::move(candidate.actual.z);
          report.rejected_prediction_is_artificial = false;
        }
        if (actual.obstacle) report.obstacle = pieceId(snapshot, actual);
        return false;
      }
      if (dual) {
        const auto art = certify(artificial, Motions(candidate.artificial, grid), track_gate, delay);
        if (!art.clear) {
          rejection = "artificial reference sweep not certified";
          if (config.collect_diagnostics) {
            report.rejected_prediction = std::move(candidate.artificial.z);
            report.rejected_prediction_is_artificial = true;
          }
          if (art.obstacle) report.obstacle = pieceId(snapshot, art);
          return false;
        }
      }
      auto actions = prefix;
      actions.push_back(first);
      const auto first_end = AdvanceBicycle(estimated, first.input, first.duration, limits.vehicle.wheelbase);
      const auto cert = certify(z, WithStop(std::move(actions), first_end, limits.braking), track_gate);
      if (!cert.clear || Clock::now() >= deadline) {
        rejection = "first command and complete brake sweep not certified";
        if (cert.obstacle) report.obstacle = pieceId(snapshot, cert);
        return false;
      }
      note(cert);
      report.command.mode = CommandMode::Drive;
      report.command.brake_hold = false;
      report.command.activation = activation;
      report.command.valid_until = activation + Duration(config.period);
      report.command.a_cmd = first.input.a;
      report.command.steering_rate = first.input.eta;
      report.command.v_target = first_end.v;
      report.command.phi_cmd = first_end.phi;
      report.source = source;
      report.status = ControlStatus::Tracking;
      report.reason.clear();
      report.predicted = candidate.actual.z;
      report.artificial = candidate.artificial.z;
      if (dual) report.artificial_reference = candidate.artificial.z.front();
      warm_actual = std::move(candidate.actual);
      warm_artificial = std::move(candidate.artificial);
      warm_version = snapshot.version;
      return true;
    };

    NmpcResult candidate;
    if (Clock::now() < solve_deadline) {
      const auto begin_solve = Clock::now();
      auto future = solver.submit({config, grid, limits, env, path.gear, estimated, artificial,
          feedback.applied, prev_artificial, ref, track_gate, remaining,
          warm_actual, warm_artificial, solve_deadline});
      report.solver_attempted = future.valid();
      try {
        if (future.valid() && future.wait_until(solve_deadline) == std::future_status::ready)
          candidate = future.get();
        else candidate.timed_out = true;
      } catch (const std::exception&) {
        candidate.status = -100;
      }
      report.solve_seconds = Seconds(Clock::now() - begin_solve);
    } else {
      candidate.timed_out = true;
    }
    report.solver_status = candidate.status;
    report.solver_iterations = candidate.iterations;
    report.solver_timed_out = candidate.timed_out;
    report.warm_started = candidate.warm_started;
    report.solver_diagnostics = candidate.diagnostics;
    if (!candidate.timed_out && publish(std::move(candidate), CommandSource::Nmpc)) {
      stopped_failures = 0;
      used_shift = false;
      return finish(std::move(report));
    }
    if (!used_shift && !warm_actual.u.empty()) {
      const auto shift = [&](const Branch& warm, BicycleState start) {
        Branch shifted;
        shifted.z.push_back(start);
        for (std::size_t j = 0; j < warm.u.size(); ++j) {
          const auto u = warm.u[grid.shift(j)];
          shifted.u.push_back(u);
          shifted.z.push_back(AdvanceBicycle(shifted.z.back(), u, grid.step(j), limits.vehicle.wheelbase));
        }
        return shifted;
      };
      NmpcResult shifted;
      shifted.feasible = true;
      shifted.actual = shift(warm_actual, estimated);
      if (!warm_artificial.u.empty()) shifted.artificial = shift(warm_artificial, artificial);
      if (publish(std::move(shifted), CommandSource::Shifted)) {
        used_shift = true;
        return finish(std::move(report));
      }
    }

    clearWarm();
    stall_start.reset();
    stopped_failures = std::abs(z.v) <= config.stop_speed && feedback.brake_confirmed ?
        stopped_failures + 1 : 0;
    report.state = ControllerState::Hold;
    hold(rejection.empty() ? (report.solver_timed_out ? "NMPC solve deadline exceeded" :
        "NMPC did not return a feasible candidate") : rejection);
    if (stopped_failures >= 4 && std::abs(z.v) <= config.stop_speed && feedback.brake_confirmed)
      replan(report.reason);
    return finish(std::move(report));
  }
};

bool CanDispatchDrive(const ControlReport& report, const VehicleState& vehicle,
                      const ObstacleSnapshot& obstacles, std::uint64_t latest_plan_id,
                      Clock::time_point dispatch_time) {
  return report.command.mode == CommandMode::Drive && report.status == ControlStatus::Tracking &&
      report.plan_id != 0 && report.plan_id == latest_plan_id && vehicle.valid && obstacles.valid && obstacles.scene &&
      vehicle.gear_confirmed && vehicle.gear == report.command.gear_request &&
      vehicle.frame == report.frame && obstacles.frame == report.frame &&
      vehicle.stamp == report.feedback_stamp && obstacles.stamp == report.obstacle_stamp &&
      obstacles.map_version == report.map_version && obstacles.version == report.obstacle_version &&
      dispatch_time <= report.command.activation && dispatch_time < report.command.valid_until;
}

ParkingTrackingController::ParkingTrackingController(TrackingConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

ParkingTrackingController::~ParkingTrackingController() = default;

PlanAcceptance ParkingTrackingController::setPlan(const self_h_obca::ParkingPlan& plan,
                                                   const PlanContext& context,
                                                   Clock::time_point deadline) {
  PlanAcceptance verdict;
  verdict.delivered_candidate = plan.delivered_candidate;
  verdict.delivered_attempt = plan.delivered_attempt;
  const auto reject = [&](std::string reason) {
    verdict.reason = std::move(reason);
    return verdict;
  };
  const auto& result = plan.optimized;
  const auto& path = result.trajectory;
  const auto& options = context.options;
  if (!context.plan_id || context.frame.empty() ||
      (impl_->plan && context.plan_id <= impl_->plan->context.plan_id))
    return reject("plan ID or coordinate frame is invalid");
  if (options.mesh_mode != obca::MeshMode::Adaptive ||
      options.collision_formulation != obca::CollisionFormulation::SignedDistance ||
      options.warm_start_mode != obca::WarmStartMode::GearJerkHard ||
      context.strategy != obca::GuideStrategy::BackendFeedback)
    return reject("unsupported self_h_obca optimization configuration");
  if (!result.success || !result.collision_free_at_knots || !GoodReplay(result.replay) || path.empty())
    return reject("planner did not deliver a continuously certified trajectory");
  if (!Finite(StateOf(context.start)) || !Finite(StateOf(context.goal)) ||
      !std::isfinite(context.start.a) || std::abs(context.goal.v) > kNativeTolerance ||
      !Nonnegative(options.minimum_clearance) || !Positive(options.reverse_speed_limit) ||
      (context.parking_region && !ValidBox(*context.parking_region)))
    return reject("invalid task start, goal, or planning parameters");
  const auto& vehicle = context.vehicle;
  for (const double x : {vehicle.wheelbase, vehicle.width, vehicle.max_velocity,
          vehicle.max_acceleration, vehicle.max_steering, vehicle.max_steering_rate})
    if (!Positive(x)) return reject("invalid vehicle geometry or motion limits");
  if (!Nonnegative(vehicle.front_overhang) || !Nonnegative(vehicle.rear_overhang) ||
      vehicle.max_steering >= kPi / 2.0 || impl_->config.braking > vehicle.max_acceleration)
    return reject("invalid vehicle geometry or brake capacity");
  if (!Near(StateOf(path.front()), StateOf(context.start), kNativeTolerance, kNativeTolerance) ||
      !Near(StateOf(path.back()), StateOf(context.goal), kNativeTolerance, kNativeTolerance) ||
      std::abs(path.front().v - context.start.v) > kNativeTolerance ||
      std::abs(path.back().v - context.goal.v) > kNativeTolerance ||
      !std::isfinite(path.front().t) || std::abs(path.front().t) > kNativeTolerance)
    return reject("trajectory does not match the task endpoints");
  std::size_t previous = 0;
  for (const auto k : result.switch_knots) {
    if (k <= previous || k >= path.size() - 1 || std::abs(path[k].v) > kNativeTolerance)
      return reject("switch knots must be increasing, interior, and stationary");
    previous = k;
  }
  double steer = context.start.phi;
  double elapsed = 0.0;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto& p = path[i];
    if (!std::isfinite(p.t) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
        !std::isfinite(p.theta) || !std::isfinite(p.v) || !context.scene.bounds().contains(p.x, p.y))
      return reject("invalid trajectory knot");
    if (i + 1 == path.size()) break;  // Terminal inputs have no interval semantics.
    const double dt = path[i + 1].t - p.t;
    if (!Positive(dt) || !std::isfinite(p.phi) || !std::isfinite(p.a) || !std::isfinite(p.omega) ||
        std::abs(p.omega - (p.phi - steer) / (i ? elapsed : dt)) > kNativeTolerance)
      return reject("invalid interval time or held-steering rate");
    elapsed = dt;
    steer = p.phi;
  }
  verdict.replay = obca::VerifyReplay(context.scene, path, context.start, context.goal, vehicle,
      options.reverse_speed_limit, obca::SteeringReplay::HeldCommandPreviousStep,
      options.minimum_clearance, deadline);
  if (!GoodReplay(verdict.replay) || verdict.replay.terminal_position_error > kNativeTolerance ||
      verdict.replay.terminal_heading_error > kNativeTolerance ||
      verdict.replay.terminal_speed_error > kNativeTolerance)
    return reject("native replay of the supplied plan and scene failed");
  auto limits = MakeLimits(impl_->config, context);
  std::vector<Segment> segments;
  try {
    segments = BuildReference(path, result.switch_knots, impl_->config, limits);
  } catch (const std::invalid_argument& error) {
    return reject(error.what());
  }
  const auto nominal_scene = std::make_shared<const obca::Scene>(context.scene);
  const auto nominal_env = MakeEnvironment({nominal_scene, {}, context.frame, context.map_version, 0,
      std::nullopt, {}, 0.0, true}, limits, impl_->config);
  for (auto& segment : segments) {
    try {
      if (!ApplyStopEnvelope(segment, nominal_env, limits, impl_->config, deadline))
        verdict.reference_requires_correction = true;
    } catch (const std::invalid_argument& error) {
      return reject(error.what());
    }
    verdict.gears.push_back(segment.gear);
    verdict.reference_duration += segment.duration();
    const auto& knots = segment.knots;
    auto initial = segment.atTime(0).state;
    for (std::size_t j = 1; j < knots.size(); ++j) {
      if (Clock::now() >= deadline) return reject("reference construction exceeded deadline");
      const auto& a = knots[j - 1];
      const auto& b = knots[j];
      const double h = b.t - a.t;
      const BicycleInput u{Sign(segment.gear) * (b.q - a.q) / h, (b.phi - a.phi) / h};
      const auto sweep = VerifyMotion(nominal_env, limits, initial, {{u, h}}, deadline);
      if (!sweep.clear || std::hypot(sweep.end.x - b.pose.x, sweep.end.y - b.pose.y) > 0.06 ||
          std::abs(Wrap(sweep.end.theta - b.pose.theta)) > 0.06) {
        verdict.reference_requires_correction = true;
        break;
      }
      initial = sweep.end;
    }
  }
  if (Clock::now() >= deadline) return reject("reference preparation exceeded deadline");
  verdict.switch_knots = result.switch_knots;
  impl_->plan.emplace(Impl::Plan{context, limits, std::move(segments)});
  impl_->resetPlan();
  verdict.accepted = true;
  if (verdict.reference_requires_correction)
    verdict.reason = "retimed feedforward needs online correction";
  return verdict;
}

ControlReport ParkingTrackingController::step(const VehicleState& vehicle,
                                               const ObstacleSnapshot& obstacles,
                                               Clock::time_point now) {
  return impl_->step(vehicle, obstacles, now);
}

void ParkingTrackingController::setPaused(bool paused) {
  if (impl_->paused == paused) return;
  impl_->paused = paused;
  impl_->reacquire = true;
  impl_->clearWarm();
  impl_->stall_start.reset();
  impl_->dwell_start.reset();
  impl_->gear_start.reset();
  impl_->brake_frames = impl_->stopped_failures = 0;
}

void ParkingTrackingController::reset() {
  impl_->plan.reset();
  impl_->last_tick.reset();
  impl_->last_feedback.reset();
  impl_->obstacle_generation.reset();
  impl_->emergency_latched = false;
  impl_->paused = false;
  impl_->recovery_frames = 0;
  impl_->resetPlan();
}

}  // namespace planning_control::control
