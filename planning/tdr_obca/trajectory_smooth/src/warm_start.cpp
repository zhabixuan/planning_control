#include "obca_internal.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpTNLP.hpp>

namespace planning_control::tdr_obca::detail {
namespace {

using Ipopt::Index;
using Ipopt::Number;

struct SpeedKnot {
  double s, speed, acceleration;
};

class TemporalProblem final : public Ipopt::TNLP {
 public:
  TemporalProblem(Index intervals, double distance, double speed_limit, double acceleration_limit,
                  double initial_speed, double final_speed, const TrajectoryOptimizerConfig& config)
      : intervals_(intervals), distance_(distance), speed_limit_(speed_limit),
        acceleration_limit_(acceleration_limit), initial_speed_(initial_speed),
        final_speed_(final_speed), config_(config) {
    const double h = config.time_step;
    for (Index k = 0; k < intervals_; ++k) {
      const Index s = 3 * k, v = s + 1, a = s + 2;
      // Constant jerk on each interval. The final row is the acceleration change.
      addRow({{s + 3, 1.0}, {s, -1.0}, {v, -h}, {a, -h * h / 3.0}, {a + 3, -h * h / 6.0}});
      addRow({{v + 3, 1.0}, {v, -1.0}, {a, -h / 2.0}, {a + 3, -h / 2.0}});
      addRow({{a + 3, 1.0}, {a, -1.0}});
    }
  }

  bool get_nlp_info(Index& n, Index& m, Index& jac_nnz, Index& hess_nnz,
                    IndexStyleEnum& style) override {
    n = 3 * (intervals_ + 1);
    m = 3 * intervals_;
    jac_nnz = jacobian_.size();
    hess_nnz = 2 * (intervals_ + 1) + intervals_;
    style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Index, Number* lower, Number* upper, Index m, Number* g_lower,
                       Number* g_upper) override {
    for (Index k = 0; k <= intervals_; ++k) {
      const Index i = 3 * k;
      lower[i] = 0.0;
      upper[i] = distance_;
      lower[i + 1] = 0.0;
      upper[i + 1] = speed_limit_;
      lower[i + 2] = -acceleration_limit_;
      upper[i + 2] = acceleration_limit_;
    }
    const Index last = 3 * intervals_;
    lower[0] = upper[0] = 0.0;
    lower[1] = upper[1] = initial_speed_;
    lower[2] = upper[2] = 0.0;
    lower[last] = upper[last] = distance_;
    lower[last + 1] = upper[last + 1] = final_speed_;
    lower[last + 2] = upper[last + 2] = 0.0;

    const double acceleration_change = config_.temporal_jerk_limit * config_.time_step;
    for (Index i = 0; i < m; ++i) {
      g_upper[i] = i % 3 == 2 ? acceleration_change : 0.0;
      g_lower[i] = -g_upper[i];
    }
    return true;
  }

  bool get_starting_point(Index, bool init_x, Number* x, bool init_z, Number*, Number*, Index,
                          bool init_lambda, Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    const double duration = intervals_ * config_.time_step;
    for (Index k = 0; k <= intervals_; ++k) {
      const double fraction = static_cast<double>(k) / intervals_;
      x[3 * k] = distance_ * fraction;
      x[3 * k + 1] = distance_ / duration;
      x[3 * k + 2] = 0.0;
    }
    x[1] = initial_speed_;
    x[3 * intervals_ + 1] = final_speed_;
    return true;
  }

  bool eval_f(Index, const Number* x, bool, Number& objective) override {
    objective = 0.0;
    for (Index k = 0; k <= intervals_; ++k) {
      const Index i = 3 * k;
      const double remaining = x[i] - distance_;
      objective += config_.temporal_distance_weight * remaining * remaining +
                   config_.temporal_acceleration_weight * x[i + 2] * x[i + 2];
      if (k == intervals_) break;
      const double da = x[i + 5] - x[i + 2];
      objective += jerkWeight() * da * da;
    }
    return true;
  }

  bool eval_grad_f(Index n, const Number* x, bool, Number* gradient) override {
    std::fill_n(gradient, n, 0.0);
    for (Index k = 0; k <= intervals_; ++k) {
      const Index i = 3 * k;
      gradient[i] = 2.0 * config_.temporal_distance_weight * (x[i] - distance_);
      gradient[i + 2] += 2.0 * config_.temporal_acceleration_weight * x[i + 2];
      if (k == intervals_) break;
      const double jerk_gradient = 2.0 * jerkWeight() * (x[i + 5] - x[i + 2]);
      gradient[i + 2] -= jerk_gradient;
      gradient[i + 5] += jerk_gradient;
    }
    return true;
  }

  bool eval_g(Index, const Number* x, bool, Index m, Number* g) override {
    std::fill_n(g, m, 0.0);
    for (const auto& entry : jacobian_) g[entry.row] += entry.value * x[entry.column];
    return true;
  }

  bool eval_jac_g(Index, const Number*, bool, Index, Index nz, Index* rows, Index* columns,
                  Number* values) override {
    for (Index j = 0; j < nz; ++j) {
      if (values) {
        values[j] = jacobian_[j].value;
      } else {
        rows[j] = jacobian_[j].row;
        columns[j] = jacobian_[j].column;
      }
    }
    return true;
  }

  bool eval_h(Index, const Number*, bool, Number obj_factor, Index, const Number*, bool, Index,
              Index* rows, Index* columns, Number* values) override {
    Index entry = 0;
    const auto emit = [&](Index row, Index column, double value) {
      if (values) {
        values[entry] = obj_factor * value;
      } else {
        rows[entry] = row;
        columns[entry] = column;
      }
      ++entry;
    };
    for (Index k = 0; k <= intervals_; ++k) {
      const Index i = 3 * k;
      emit(i, i, 2.0 * config_.temporal_distance_weight);
      const int neighbors = (k > 0) + (k < intervals_);
      emit(i + 2, i + 2, 2.0 * (config_.temporal_acceleration_weight + neighbors * jerkWeight()));
      if (k > 0) emit(i + 2, i - 1, -2.0 * jerkWeight());
    }
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn, Index, const Number* x, const Number*, const Number*,
                         Index, const Number*, const Number*, Number, const Ipopt::IpoptData*,
                         Ipopt::IpoptCalculatedQuantities*) override {
    for (Index k = 0; k <= intervals_; ++k)
      profile.push_back({x[3 * k], x[3 * k + 1], x[3 * k + 2]});
  }

  std::vector<SpeedKnot> profile;

 private:
  struct Entry {
    Index row, column;
    double value;
  };

  void addRow(std::initializer_list<std::pair<Index, double>> terms) {
    for (const auto& [column, value] : terms) jacobian_.push_back({next_row_, column, value});
    ++next_row_;
  }

  double jerkWeight() const {
    return config_.temporal_jerk_weight / (config_.time_step * config_.time_step);
  }

  Index intervals_, next_row_ = 0;
  double distance_, speed_limit_, acceleration_limit_, initial_speed_, final_speed_;
  const TrajectoryOptimizerConfig& config_;
  std::vector<Entry> jacobian_;
};

struct GearPath {
  int direction;
  std::vector<Pose2d> poses;
  std::vector<double> distances;
};

Pose2d Interpolate(const GearPath& path, double s) {
  if (s <= 0.0) return path.poses.front();
  if (s >= path.distances.back()) return path.poses.back();
  const std::size_t k = std::upper_bound(path.distances.begin(), path.distances.end(), s) -
                        path.distances.begin() - 1;
  const double ratio = (s - path.distances[k]) / (path.distances[k + 1] - path.distances[k]);
  const auto& a = path.poses[k];
  const auto& b = path.poses[k + 1];
  return {a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y),
          a.theta + ratio * (b.theta - a.theta)};
}

std::vector<SpeedKnot> SolveTemporalProfile(const GearPath& path, const VehicleParameters& vehicle,
                                           const TrajectoryOptimizerConfig& config,
                                           double initial_speed, double final_speed,
                                           std::string& error, PlanningClock::time_point deadline) {
  if (PlanningClock::now() >= deadline) {
    error = "Planning deadline reached";
    return {};
  }
  const double s = path.distances.back();
  const double v = path.direction > 0 ? vehicle.max_velocity : config.reverse_speed_limit;
  const double a = vehicle.max_acceleration;
  const double h = config.time_step;

  // Section III-A. Round up on the common time grid used for all gear partitions.
  const double count = std::max(3.0, std::ceil(config.horizon_ratio * (v / a + s / v) / h));
  if (!std::isfinite(count) || count >= std::numeric_limits<Index>::max() / 12) {
    error = "TDR-OBCA temporal horizon exceeds the solver index range";
    return {};
  }
  Ipopt::SmartPtr<TemporalProblem> problem =
      new TemporalProblem(static_cast<Index>(count), s, v, a, initial_speed, final_speed, config);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  auto options = app->Options();
  options->SetIntegerValue("print_level", 0);
  options->SetStringValue("sb", "yes");
  options->SetIntegerValue("max_iter", config.max_iterations);
  options->SetNumericValue("tol", config.tolerance);
  options->SetNumericValue("constr_viol_tol", config.tolerance);
  options->SetNumericValue("bound_relax_factor", 0.0);
  options->SetStringValue("jac_c_constant", "yes");
  options->SetStringValue("jac_d_constant", "yes");
  options->SetStringValue("hessian_constant", "yes");
  const double remaining = RemainingPlanningSeconds(deadline);
  if (remaining <= 0.0) {
    error = "Planning deadline reached";
    return {};
  }
  options->SetNumericValue("max_wall_time", remaining);
  auto status = app->Initialize();
  if (status == Ipopt::Solve_Succeeded) status = app->OptimizeTNLP(problem);
  if (PlanningClock::now() >= deadline || status == Ipopt::Maximum_WallTime_Exceeded) {
    error = "Planning deadline reached";
    return {};
  }
  if (status != Ipopt::Solve_Succeeded && status != Ipopt::Solved_To_Acceptable_Level) {
    error = "TDR-OBCA temporal QP failed (IPOPT status " + std::to_string(status) + ")";
    return {};
  }
  return std::move(problem->profile);
}

}  // namespace

Trajectory BuildWarmStart(const PlanResult& guide, const TrajectoryPoint& start,
                          const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                          const TrajectoryOptimizerConfig& config, std::string& error,
                          PlanningClock::time_point deadline) {
  const double h = config.time_step;
  const Pose2d origin{start.x, start.y, std::remainder(start.theta, 2.0 * kPi)};
  const double target_heading = std::remainder(goal.theta, 2.0 * kPi);
  std::vector<GearPath> segments;
  Pose2d previous = origin;
  for (std::size_t k = 1; k < guide.path.size(); ++k) {
    if (PlanningClock::now() >= deadline) {
      error = "Planning deadline reached";
      return {};
    }
    auto p = k + 1 < guide.path.size() ? guide.path[k] : goal.pose();
    const double turn = std::remainder(std::remainder(p.theta, 2.0 * kPi) - previous.theta,
                                       2.0 * kPi);
    p.theta = previous.theta + turn;
    const double dx = p.x - previous.x, dy = p.y - previous.y;
    const double chord = std::hypot(dx, dy);
    if (chord <= 1e-10) {
      if (std::abs(turn) <= 1e-8) continue;
      error = "TDR-OBCA coarse path changes heading with no travel";
      return {};
    }
    const double middle = previous.theta + turn / 2.0;
    const int inferred_gear = dx * std::cos(middle) + dy * std::sin(middle) < 0.0 ? -1 : 1;
    const int direction = guide.directions.empty() ? inferred_gear : guide.directions[k];
    if (segments.empty() || segments.back().direction != direction)
      segments.push_back({direction, {previous}, {0.0}});
    auto& segment = segments.back();
    const double arc = std::abs(turn) < 1e-8 ? chord : chord * (turn / 2.0) / std::sin(turn / 2.0);
    segment.distances.push_back(segment.distances.back() + arc);
    segment.poses.push_back(p);
    previous = p;
  }

  Trajectory warm;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto& segment = segments[i];
    const double gear = segment.direction;
    const double v0 = i == 0 ? std::max(0.0, gear * start.v) : 0.0;
    const double v1 = i + 1 == segments.size() ? std::max(0.0, gear * goal.v) : 0.0;
    const auto speed = SolveTemporalProfile(segment, vehicle, config, v0, v1, error, deadline);
    if (speed.empty()) return {};
    for (std::size_t k = 0; k + 1 < speed.size(); ++k) {
      if (PlanningClock::now() >= deadline) {
        error = "Planning deadline reached";
        return {};
      }
      const auto pose = Interpolate(segment, speed[k].s);
      const auto next = Interpolate(segment, speed[k + 1].s);
      const double ds = speed[k + 1].s - speed[k].s;
      TrajectoryPoint p{pose.x, pose.y, pose.theta, gear * speed[k].speed};
      if (ds > 1e-8)
        p.phi = std::clamp(std::atan(vehicle.wheelbase * (next.theta - pose.theta) / (gear * ds)),
                           -vehicle.max_steering, vehicle.max_steering);
      p.a = gear * (speed[k].acceleration + speed[k + 1].acceleration) / 2.0;
      p.t = h * warm.size();
      warm.push_back(p);
    }
    if (i + 1 == segments.size())
      warm.push_back({goal.x, goal.y, previous.theta, gear * speed.back().speed});
  }
  if (warm.empty()) {
    warm.push_back({origin.x, origin.y, origin.theta, start.v});
    const double heading = origin.theta + std::remainder(target_heading - origin.theta, 2.0 * kPi);
    warm.push_back({goal.x, goal.y, heading, goal.v});
  }
  warm.front().v = start.v;
  warm.back().t = h * (warm.size() - 1);
  return warm;
}

}  // namespace planning_control::tdr_obca::detail
