#include "optimization_problem.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpTNLP.hpp>

#include <map>
#include <utility>

namespace planning_control::tpckc::detail {
namespace {

using Ipopt::Index;
using Ipopt::Number;

constexpr double kSeparation = 1e-6;
constexpr double kFeasibilityTolerance = 1e-8;

enum State { X, Y, Heading, Speed, Steering, StateSize };
enum Input { Acceleration, SteeringRate, InputSize };

std::array<double, StateSize> StateValues(const TrajectoryPoint& p) {
  return {p.x, p.y, p.theta, p.v, p.phi};
}

struct PointDerivatives {
  Point value;
  std::array<Point, 3> first;
  Point heading_heading;
  Point heading_x;
  Point heading_y;
};

PointDerivatives CollisionPoint(const Constraint& constraint, const double* state) {
  const double c = std::cos(state[Heading]), s = std::sin(state[Heading]);
  const Point position{state[X], state[Y]};
  if (constraint.key.type == Type::A) {
    const Point rotated = Rotate(constraint.vertex, c, s);
    return {position + rotated, {{{1.0, 0.0}, {0.0, 1.0}, LeftNormal(rotated)}},
            rotated * -1.0, {}, {}};
  }
  const Point local = Rotate(constraint.vertex - position, c, -s);
  const Point dx{-c, s}, dy{-s, -c};
  return {local, {{dx, dy, LeftNormal(local) * -1.0}}, local * -1.0,
          LeftNormal(dx) * -1.0, LeftNormal(dy) * -1.0};
}

class Problem final : public Ipopt::TNLP {
 public:
  Problem(const Trajectory& warm, const std::vector<Constraint>& constraints,
          const TrajectoryPoint& start, const TrajectoryPoint& goal,
          const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
          double trust_region)
      : warm_(warm), constraints_(constraints), start_(start), goal_(goal),
        vehicle_(vehicle), config_(config), trust_(trust_region), n_(warm.size() - 1),
        dynamic_rows_(StateSize * n_), rows_(dynamic_rows_ + 2 * constraints.size()) {
    scale_.push_back(1.0);
    for (Index k = 0; k <= n_; ++k)
      scale_.insert(scale_.end(), {trust_, trust_, kPi, vehicle_.max_velocity,
                                   vehicle_.max_steering});
    for (Index k = 0; k < n_; ++k)
      scale_.insert(scale_.end(), {vehicle_.max_acceleration, vehicle_.max_steering_rate});
    for (const auto& constraint : constraints_) {
      dual_columns_.push_back(scale_.size());
      scale_.resize(scale_.size() + constraint.sides.size(), 1.0);
    }
    physical_.resize(scale_.size());
    for (Index k = 0; k <= n_; ++k)
      center_.push_back({warm_[k].x, warm_[k].y});
    std::map<std::pair<Index, Index>, Index> hessian;
    ForEachHessianTerm(0.0, nullptr, [&](Index i, Index j, double) {
      if (i < j) std::swap(i, j);
      const auto [entry, inserted] = hessian.emplace(std::make_pair(i, j), hessian.size());
      if (inserted) hessian_pattern_.push_back(entry->first);
      hessian_terms_.push_back(entry->second);
    });
    ForEachJacobianEntry([&](Index i, Index j, double) {
      jacobian_pattern_.emplace_back(i, j);
    });
  }

  bool get_nlp_info(Index& n, Index& m, Index& jac_nnz, Index& hess_nnz,
                    IndexStyleEnum& style) override {
    n = scale_.size();
    m = rows_;
    jac_nnz = jacobian_pattern_.size();
    hess_nnz = hessian_pattern_.size();
    style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Index, Number* lb, Number* ub, Index, Number* g_lb, Number* g_ub) override {
    lb[0] = 0.0;
    ub[0] = kInfinity;
    const double heading_min = std::min(start_.theta, goal_.theta) - kPi;
    const double heading_max = std::max(start_.theta, goal_.theta) + kPi;
    for (Index k = 1; k < n_; ++k) {
      const Index i = state(k);
      // Centering and scaling (16) put the X,Y bounds at [-1,1].
      lb[i + X] = lb[i + Y] = lb[i + Speed] = lb[i + Steering] = -1.0;
      ub[i + X] = ub[i + Y] = ub[i + Speed] = ub[i + Steering] = 1.0;
      lb[i + Heading] = heading_min / scale_[i + Heading];
      ub[i + Heading] = heading_max / scale_[i + Heading];
    }
    const auto fix_state = [&](Index k, const TrajectoryPoint& point) {
      auto values = StateValues(point);
      values[X] -= center_[k].x;
      values[Y] -= center_[k].y;
      for (Index s = 0; s < StateSize; ++s)
        lb[state(k) + s] = ub[state(k) + s] = values[s] / scale_[state(k) + s];
    };
    fix_state(0, start_);
    fix_state(n_, goal_);
    for (Index i = input(0); i < input(n_); ++i) {
      lb[i] = -1.0;
      ub[i] = 1.0;
    }
    for (Index i = input(n_); i < static_cast<Index>(scale_.size()); ++i) {
      lb[i] = 0.0;
      ub[i] = kInfinity;
    }
    std::fill(g_lb, g_lb + dynamic_rows_, 0.0);
    std::fill(g_ub, g_ub + dynamic_rows_, 0.0);
    for (Index i = dynamic_rows_; i < rows_; i += 2) {
      g_lb[i] = kSeparation;
      g_ub[i] = kInfinity;
      g_lb[i + 1] = -kInfinity;
      g_ub[i + 1] = 1.0;
    }
    return true;
  }

  bool get_starting_point(Index, bool init_x, Number* x, bool init_z, Number*, Number*,
                          Index, bool init_lambda, Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    x[0] = warm_.back().t;
    for (Index k = 0; k <= n_; ++k) {
      const Index i = state(k);
      const auto values = StateValues(warm_[k]);
      x[i + X] = x[i + Y] = 0.0;
      for (Index j = Heading; j < StateSize; ++j) x[i + j] = values[j] / scale_[i + j];
      if (k == n_) break;
      x[input(k) + Acceleration] = warm_[k].a / vehicle_.max_acceleration;
      x[input(k) + SteeringRate] = warm_[k].omega / vehicle_.max_steering_rate;
    }
    for (std::size_t j = 0; j < constraints_.size(); ++j) {
      const auto& dual = constraints_[j].warm_dual;
      std::copy(dual.begin(), dual.end(), x + dual_columns_[j]);
    }
    return true;
  }

  bool eval_f(Index, const Number* x, bool new_x, Number& value) override {
    Decode(x, new_x);
    value = config_.time_weight * physical_[0];
    for (Index k = 0; k < n_; ++k) {
      const double v = physical_[state(k) + Speed], d = physical_[state(k) + Steering];
      const double a = physical_[input(k) + Acceleration], w = physical_[input(k) + SteeringRate];
      value += Step() * (config_.comfort_weight * (a * a + v * v * w * w) +
                         config_.steering_weight * d * d);
    }
    return true;
  }

  bool eval_grad_f(Index n, const Number* x, bool new_x, Number* grad) override {
    Decode(x, new_x);
    std::fill(grad, grad + n, 0.0);
    grad[0] = config_.time_weight;
    const double w2 = config_.comfort_weight, w3 = config_.steering_weight;
    for (Index k = 0; k < n_; ++k) {
      const Index vi = state(k) + Speed, di = state(k) + Steering;
      const Index ai = input(k) + Acceleration, wi = input(k) + SteeringRate;
      const double v = physical_[vi], d = physical_[di], a = physical_[ai], w = physical_[wi];
      grad[0] += (w2 * (a * a + v * v * w * w) + w3 * d * d) / n_;
      grad[vi] = scale_[vi] * Step() * 2.0 * w2 * v * w * w;
      grad[di] = scale_[di] * Step() * 2.0 * w3 * d;
      grad[ai] = scale_[ai] * Step() * 2.0 * w2 * a;
      grad[wi] = scale_[wi] * Step() * 2.0 * w2 * v * v * w;
    }
    return true;
  }

  bool eval_g(Index, const Number* x, bool new_x, Index, Number* g) override {
    Decode(x, new_x);
    const double h = Step();
    // (14): all three geometric derivatives use the NEXT state.
    for (Index k = 0; k < n_; ++k) {
      const auto* next = &physical_[state(k + 1)];
      const auto* prev = &physical_[state(k)];
      const auto* u = &physical_[input(k)];
      auto* defect = g + StateSize * k;
      defect[X] = next[X] - prev[X] - h * next[Speed] * std::cos(next[Heading]);
      defect[Y] = next[Y] - prev[Y] - h * next[Speed] * std::sin(next[Heading]);
      defect[Heading] = next[Heading] - prev[Heading] -
          h * next[Speed] * std::tan(next[Steering]) / vehicle_.wheelbase;
      defect[Speed] = next[Speed] - prev[Speed] - h * u[Acceleration];
      defect[Steering] = next[Steering] - prev[Steering] - h * u[SteeringRate];
    }
    for (std::size_t j = 0; j < constraints_.size(); ++j) {
      const auto& constraint = constraints_[j];
      const auto p = CollisionPoint(constraint, &physical_[state(constraint.key.knot)]).value;
      const auto* dual = &physical_[dual_columns_[j]];
      Point normal{};
      double distance = 0.0;
      for (std::size_t e = 0; e < constraint.sides.size(); ++e) {
        distance += dual[e] * constraint.sides[e].residual(p);
        normal = normal + constraint.sides[e].normal * dual[e];
      }
      g[dynamic_rows_ + 2 * j] = distance;
      g[dynamic_rows_ + 2 * j + 1] = Dot(normal, normal);
    }
    return true;
  }

  bool eval_jac_g(Index, const Number* x, bool new_x, Index, Index,
                  Index* rows, Index* columns, Number* values) override {
    if (values == nullptr) {
      CopyPattern(jacobian_pattern_, rows, columns);
    } else {
      Decode(x, new_x);
      ForEachJacobianEntry([&](Index, Index j, double value) {
        *values++ = value * scale_[j];
      });
    }
    return true;
  }

  bool eval_h(Index, const Number* x, bool new_x, Number objective_factor, Index,
              const Number* lambda, bool, Index count, Index* rows, Index* columns,
              Number* values) override {
    if (values == nullptr) {
      CopyPattern(hessian_pattern_, rows, columns);
    } else {
      Decode(x, new_x);
      std::fill(values, values + count, 0.0);
      auto term = hessian_terms_.begin();
      ForEachHessianTerm(objective_factor, lambda, [&](Index i, Index j, double value) {
        values[*term++] += value * scale_[i] * scale_[j];
      });
    }
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn, Index, const Number* x, const Number*, const Number*,
                         Index, const Number* g, const Number*, Number value,
                         const Ipopt::IpoptData*, Ipopt::IpoptCalculatedQuantities*) override {
    Decode(x, true);
    if (!(std::isfinite(value) && physical_[0] > 0.0) ||
        !std::all_of(physical_.begin(), physical_.end(), [](double v) { return std::isfinite(v); }))
      return;
    solution_.max_dynamic_defect = 0.0;
    for (Index i = 0; i < dynamic_rows_; ++i)
      solution_.max_dynamic_defect = std::max(solution_.max_dynamic_defect, std::abs(g[i]));
    if (solution_.max_dynamic_defect > kFeasibilityTolerance) return;
    for (Index row = dynamic_rows_; row < rows_; row += 2)
      if (!(g[row] >= kSeparation - kFeasibilityTolerance && g[row + 1] <= 1.0 + kFeasibilityTolerance))
        return;

    solution_.objective = value;
    solution_.trajectory.reserve(n_ + 1);
    for (Index k = 0; k <= n_; ++k) {
      const auto* q = &physical_[state(k)];
      const double a = k < n_ ? physical_[input(k) + Acceleration] : 0.0;
      const double w = k < n_ ? physical_[input(k) + SteeringRate] : 0.0;
      solution_.trajectory.push_back({q[X], q[Y], q[Heading], q[Speed], q[Steering], a, w, k * Step()});
    }
  }

  NlpSolution solution_;

 private:
  Index state(Index k) const { return 1 + StateSize * k; }
  Index input(Index k) const { return state(n_ + 1) + InputSize * k; }
  double Step() const { return physical_[0] / n_; }

  void Decode(const Number* scaled, bool new_x) {
    if (!new_x && decoded_) return;
    decoded_ = true;
    for (std::size_t i = 0; i < scale_.size(); ++i) physical_[i] = scaled[i] * scale_[i];
    for (Index k = 0; k <= n_; ++k) {
      physical_[state(k) + X] += center_[k].x;
      physical_[state(k) + Y] += center_[k].y;
    }
  }

  static void CopyPattern(const std::vector<std::pair<Index, Index>>& pattern,
                          Index* rows, Index* columns) {
    for (const auto& entry : pattern) {
      *rows++ = entry.first;
      *columns++ = entry.second;
    }
  }

  template <class Add>
  void ForEachJacobianEntry(Add add) const {
    const double h = Step(), inv_n = 1.0 / n_, inv_wheelbase = 1.0 / vehicle_.wheelbase;
    for (Index k = 0; k < n_; ++k) {
      const Index r = StateSize * k, i = state(k), j = state(k + 1), u = input(k);
      for (Index s = 0; s < StateSize; ++s) {
        add(r + s, i + s, -1.0);
        add(r + s, j + s, 1.0);
      }
      const double angle = physical_[j + Heading], v = physical_[j + Speed];
      const double c = std::cos(angle), s = std::sin(angle);
      const double tan_steer = std::tan(physical_[j + Steering]);
      const double sec2 = 1.0 + tan_steer * tan_steer;
      add(r + X, 0, -inv_n * v * c);
      add(r + X, j + Heading, h * v * s);
      add(r + X, j + Speed, -h * c);
      add(r + Y, 0, -inv_n * v * s);
      add(r + Y, j + Heading, -h * v * c);
      add(r + Y, j + Speed, -h * s);
      add(r + Heading, 0, -inv_n * v * tan_steer * inv_wheelbase);
      add(r + Heading, j + Speed, -h * tan_steer * inv_wheelbase);
      add(r + Heading, j + Steering, -h * v * sec2 * inv_wheelbase);
      add(r + Speed, 0, -inv_n * physical_[u + Acceleration]);
      add(r + Speed, u + Acceleration, -h);
      add(r + Steering, 0, -inv_n * physical_[u + SteeringRate]);
      add(r + Steering, u + SteeringRate, -h);
    }
    for (std::size_t j = 0; j < constraints_.size(); ++j) {
      const auto& constraint = constraints_[j];
      const Index i = state(constraint.key.knot), dual = dual_columns_[j];
      const Index r = dynamic_rows_ + 2 * j;
      const auto p = CollisionPoint(constraint, &physical_[i]);
      Point normal{};
      for (std::size_t e = 0; e < constraint.sides.size(); ++e)
        normal = normal + constraint.sides[e].normal * physical_[dual + e];
      for (Index s = X; s <= Heading; ++s) add(r, i + s, Dot(normal, p.first[s]));
      for (std::size_t e = 0; e < constraint.sides.size(); ++e) {
        add(r, dual + e, constraint.sides[e].residual(p.value));
        add(r + 1, dual + e, 2.0 * Dot(constraint.sides[e].normal, normal));
      }
    }
  }

  template <class Add>
  void ForEachHessianTerm(double objective_factor, const Number* lambda, Add add) const {
    const double h = Step(), inv_n = 1.0 / n_, inv_wheelbase = 1.0 / vehicle_.wheelbase;
    const double weight2 = 2.0 * config_.comfort_weight * objective_factor;
    const double weight3 = 2.0 * config_.steering_weight * objective_factor;
    const auto multiplier = [&](Index i) { return lambda ? lambda[i] : 0.0; };
    for (Index k = 0; k < n_; ++k) {
      const Index vi = state(k) + Speed, di = state(k) + Steering;
      const Index ai = input(k) + Acceleration, wi = input(k) + SteeringRate;
      const double v = physical_[vi], d = physical_[di], a = physical_[ai], w = physical_[wi];
      // The explicit Euler objective uses the PREVIOUS state (18).
      add(0, vi, inv_n * weight2 * v * w * w);
      add(0, di, inv_n * weight3 * d);
      add(0, ai, inv_n * weight2 * a);
      add(0, wi, inv_n * weight2 * v * v * w);
      add(vi, vi, h * weight2 * w * w);
      add(di, di, h * weight3);
      add(ai, ai, h * weight2);
      add(wi, wi, h * weight2 * v * v);
      add(vi, wi, h * weight2 * 2.0 * v * w);

      const Index r = StateSize * k, j = state(k + 1);
      const double angle = physical_[j + Heading], next_v = physical_[j + Speed];
      const double c = std::cos(angle), s = std::sin(angle);
      const double tan_steer = std::tan(physical_[j + Steering]);
      const double sec2 = 1.0 + tan_steer * tan_steer;
      const double xy_heading = multiplier(r + X) * s - multiplier(r + Y) * c;
      const double xy_speed = -multiplier(r + X) * c - multiplier(r + Y) * s;
      const double yaw = multiplier(r + Heading) * inv_wheelbase;
      add(0, j + Heading, inv_n * next_v * xy_heading);
      add(0, j + Speed, inv_n * (xy_speed - yaw * tan_steer));
      add(j + Heading, j + Heading, -h * next_v * xy_speed);
      add(j + Heading, j + Speed, h * xy_heading);
      add(0, j + Steering, -inv_n * yaw * next_v * sec2);
      add(j + Speed, j + Steering, -h * yaw * sec2);
      add(j + Steering, j + Steering, -h * yaw * next_v * 2.0 * sec2 * tan_steer);
      add(0, ai, -inv_n * multiplier(r + Speed));
      add(0, wi, -inv_n * multiplier(r + Steering));
    }

    for (std::size_t j = 0; j < constraints_.size(); ++j) {
      const auto& constraint = constraints_[j];
      const Index i = state(constraint.key.knot), dual = dual_columns_[j];
      const Index r = dynamic_rows_ + 2 * j;
      const auto p = CollisionPoint(constraint, &physical_[i]);
      Point normal{};
      for (std::size_t e = 0; e < constraint.sides.size(); ++e)
        normal = normal + constraint.sides[e].normal * physical_[dual + e];
      add(i + Heading, i + Heading, multiplier(r) * Dot(normal, p.heading_heading));
      if (constraint.key.type == Type::B) {
        add(i + Heading, i + X, multiplier(r) * Dot(normal, p.heading_x));
        add(i + Heading, i + Y, multiplier(r) * Dot(normal, p.heading_y));
      }
      for (std::size_t e = 0; e < constraint.sides.size(); ++e) {
        const Point face = constraint.sides[e].normal;
        for (Index s = X; s <= Heading; ++s)
          add(dual + e, i + s, multiplier(r) * Dot(face, p.first[s]));
        for (std::size_t f = 0; f <= e; ++f)
          add(dual + e, dual + f, 2.0 * multiplier(r + 1) * Dot(face, constraint.sides[f].normal));
      }
    }
  }

  const Trajectory& warm_;
  const std::vector<Constraint>& constraints_;
  const TrajectoryPoint& start_;
  const TrajectoryPoint& goal_;
  const VehicleParameters& vehicle_;
  const TrajectoryOptimizerConfig& config_;
  double trust_;
  Index n_, dynamic_rows_, rows_;
  std::vector<Index> dual_columns_, hessian_terms_;
  std::vector<std::pair<Index, Index>> jacobian_pattern_, hessian_pattern_;
  std::vector<Point> center_;
  std::vector<double> scale_, physical_;
  bool decoded_ = false;
};

}  // namespace

NlpSolution SolveProblem(const Trajectory& warm, const std::vector<Constraint>& constraints,
                         const TrajectoryPoint& start, const TrajectoryPoint& goal,
                         const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                         double trust_region, PlanningClock::time_point deadline) {
  if (PlanningClock::now() >= deadline) {
    NlpSolution solution;
    solution.status = Ipopt::Maximum_WallTime_Exceeded;
    return solution;
  }
  Ipopt::SmartPtr<Problem> problem = new Problem(warm, constraints, start, goal, vehicle, config,
                                                 trust_region);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  app->Options()->SetStringValue("linear_solver", config.ipopt_linear_solver);
  app->Options()->SetStringValue("sb", "yes");
  app->Options()->SetIntegerValue("print_level", config.ipopt_print_level);
  app->Options()->SetIntegerValue("max_iter", config.ipopt_max_iterations);
  app->Options()->SetNumericValue("tol", kFeasibilityTolerance);
  app->Options()->SetNumericValue("constr_viol_tol", kFeasibilityTolerance);
  app->Options()->SetNumericValue("acceptable_constr_viol_tol", kFeasibilityTolerance);
  app->Options()->SetNumericValue("bound_relax_factor", 0.0);
  app->Options()->SetStringValue("mu_strategy", "adaptive");
  app->Options()->SetStringValue("mu_oracle", "probing");
  const double remaining = RemainingPlanningSeconds(deadline);
  auto status = Ipopt::Maximum_WallTime_Exceeded;
  if (remaining > 0.0) {
    app->Options()->SetNumericValue("max_wall_time", remaining);
    status = app->Initialize();
    if (status == Ipopt::Solve_Succeeded) status = app->OptimizeTNLP(problem);
  }
  auto solution = std::move(problem->solution_);
  solution.status = PlanningClock::now() < deadline ? status : Ipopt::Maximum_WallTime_Exceeded;
  if (solution.status != Ipopt::Solve_Succeeded && solution.status != Ipopt::Solved_To_Acceptable_Level)
    solution.trajectory.clear();
  return solution;
}

}  // namespace planning_control::tpckc::detail
