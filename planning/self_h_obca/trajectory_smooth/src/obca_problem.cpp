#include "obca_internal.hpp"
#include "../../src/held_bicycle.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpTNLP.hpp>

#include <map>
#include <type_traits>
#include <utility>

namespace planning_control::self_h_obca::detail {
namespace {

using Ipopt::Index;
using Ipopt::Number;

constexpr int kLocalSize = 6;
using Gradient = Eigen::Matrix<double, kLocalSize, 1>;
using Hessian = Eigen::Matrix<double, kLocalSize, kLocalSize>;

// Each nonlinear expression depends on at most six local arguments. For the
// collision rows, the two entries of A' * lambda are linear local arguments.
struct Jet {
  double value;
  Gradient gradient = Gradient::Zero();
  Hessian hessian = Hessian::Zero();

  Jet(double v = 0.0) : value(v) {}
};

Jet operator+(const Jet& a, const Jet& b) {
  Jet y(a.value + b.value);
  y.gradient = a.gradient + b.gradient;
  y.hessian = a.hessian + b.hessian;
  return y;
}

Jet operator-(const Jet& a, const Jet& b) {
  Jet y(a.value - b.value);
  y.gradient = a.gradient - b.gradient;
  y.hessian = a.hessian - b.hessian;
  return y;
}

Jet operator*(const Jet& a, const Jet& b) {
  Jet y(a.value * b.value);
  y.gradient = b.value * a.gradient + a.value * b.gradient;
  y.hessian = b.value * a.hessian + a.value * b.hessian +
              a.gradient * b.gradient.transpose() + b.gradient * a.gradient.transpose();
  return y;
}

Jet Compose(const Jet& x, double value, double first, double second) {
  Jet y(value);
  y.gradient = first * x.gradient;
  y.hessian = first * x.hessian + second * x.gradient * x.gradient.transpose();
  return y;
}

double Sin(double x) { return std::sin(x); }
double Cos(double x) { return std::cos(x); }
double Tan(double x) { return std::tan(x); }
double Inverse(double x) { return 1.0 / x; }
double Sinc(double x) { return SincAt(x).value; }
Jet Sin(const Jet& x) { return Compose(x, Sin(x.value), Cos(x.value), -Sin(x.value)); }
Jet Cos(const Jet& x) { return Compose(x, Cos(x.value), -Sin(x.value), -Cos(x.value)); }
Jet Tan(const Jet& x) {
  const double t = Tan(x.value), d = 1.0 + t * t;
  return Compose(x, t, d, 2.0 * t * d);
}
Jet Inverse(const Jet& x) {
  const double q = Inverse(x.value);
  return Compose(x, q, -q * q, 2.0 * q * q * q);
}
Jet Sinc(const Jet& x) {
  const auto d = SincAt(x.value);
  return Compose(x, d.value, d.first, d.second);
}

template <class Scalar>
Scalar Square(const Scalar& x) { return x * x; }

struct Sparsity {
  std::vector<std::pair<Index, Index>> entries;
  std::map<std::pair<Index, Index>, Index> slots;

  Index add(Index row, Index column) {
    const auto [entry, inserted] = slots.try_emplace({row, column}, entries.size());
    if (inserted) entries.push_back(entry->first);
    return entry->second;
  }

  void copyTo(Index* rows, Index* columns) const {
    for (std::size_t i = 0; i < entries.size(); ++i) {
      rows[i] = entries[i].first;
      columns[i] = entries[i].second;
    }
  }
};

struct Block {
  struct Term { Index column; int local; double scale; };
  struct Scatter { Index slot; int i, j; double scale; };

  std::array<double, kLocalSize> constants{};
  std::vector<Term> terms;
  std::vector<Index> jacobian;
  std::vector<Scatter> hessian;

  void add(Index column, int local, double scale = 1.0) {
    if (scale != 0.0) terms.push_back({column, local, scale});
  }

  void prepare(Index first_row, Index rows, Sparsity& jac, Sparsity& hess) {
    for (Index r = first_row; r < first_row + rows; ++r) {
      for (const auto& term : terms) jacobian.push_back(jac.add(r, term.column));
    }
    for (const auto& a : terms) {
      for (const auto& b : terms) {
        if (a.column >= b.column)
          hessian.push_back({hess.add(a.column, b.column), a.local, b.local, a.scale * b.scale});
      }
    }
  }

  template <class Scalar>
  std::array<Scalar, kLocalSize> arguments(const double* x) const {
    auto values = constants;
    for (const auto& term : terms) values[term.local] += term.scale * x[term.column];
    if constexpr (std::is_same_v<Scalar, double>) {
      return values;
    } else {
      std::array<Jet, kLocalSize> args;
      for (int i = 0; i < kLocalSize; ++i) {
        args[i].value = values[i];
        args[i].gradient[i] = 1.0;
      }
      return args;
    }
  }

  void addGradient(const Jet& y, double* gradient) const {
    for (const auto& term : terms) gradient[term.column] += term.scale * y.gradient[term.local];
  }

  void addJacobian(Index row_offset, const Jet& y, double* values) const {
    for (std::size_t i = 0; i < terms.size(); ++i)
      values[jacobian[row_offset * terms.size() + i]] += terms[i].scale * y.gradient[terms[i].local];
  }

  void addHessian(const Jet& y, double weight, double* values) const {
    for (const auto& entry : hessian)
      values[entry.slot] += weight * entry.scale * y.hessian(entry.i, entry.j);
  }
};

struct Bounds {
  double lower = -kInfinity;
  double upper = kInfinity;

  double violation(double value) const { return std::max({0.0, lower - value, value - upper}); }
};

class Problem final : public Ipopt::TNLP {
 public:
  Problem(const Scene& scene, const Trajectory& warm, const TrajectoryPoint& previous_input,
          const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
          const ObstacleKeys& keys, const std::vector<double>& nominal_steps,
          const ObstacleKeys& refinement_keys,
          const std::vector<int>& gears, bool local_time,
          const Trajectory* trust_center, const NlpWarmStart* previous,
          PlanningClock::time_point deadline)
      : deadline_(deadline), warm_(warm), config_(config), intervals_(static_cast<Index>(warm.size()) - 1),
        wheelbase_(vehicle.wheelbase),
        soft_(config.collision_formulation == CollisionFormulation::MinimumPenetration),
        exact_(!nominal_steps.empty()),
        local_time_(exact_ && local_time),
        midpoint_fraction_(config.paper == ParkingPaper::Cdc2018 ? 0.5 : 0.0),
        time_cost_coefficient_(config.time_weight *
                               (config.paper == ParkingPaper::Tcst2021 ? intervals_ : 1)),
        separation_lower_(std::max(10.0 * config.tolerance,
                                   soft_ ? 0.0 : config.minimum_clearance)),
        body_g_{vehicle.wheelbase + vehicle.front_overhang, vehicle.width / 2.0,
                vehicle.rear_overhang, vehicle.width / 2.0} {
    if (exact_) {
      for (Index k = 0; k < timeColumns(); ++k) {
        const double nominal = nominal_steps[k];
        const double upper = nominal * (1.0 + config.time_variation);
        const double lower = std::min(upper, std::max(config.minimum_step,
                                                      nominal * (1.0 - config.time_variation)));
        guess_.push_back(std::clamp(warm[k + 1].t - warm[k].t, lower, upper));
        variables_.push_back({lower, upper});
      }
    } else {
      guess_ = {previous ? previous->step : config.nominal_step};
      variables_ = {{config.nominal_step * (1.0 - config.time_variation),
                     config.nominal_step * (1.0 + config.time_variation)}};
    }
    const auto& bounds = scene.bounds();
    for (Index k = 0; k <= intervals_; ++k) {
      if (PlanningClock::now() >= deadline_) return;
      const auto& p = warm[k];
      guess_.insert(guess_.end(), {p.x, p.y, p.theta, p.v});
      if (k == 0 || k == intervals_) {
        for (double v : {p.x, p.y, p.theta, p.v}) variables_.push_back({v, v});
      } else {
        Bounds x{bounds.xmin, bounds.xmax}, y{bounds.ymin, bounds.ymax}, yaw;
        if (trust_center) {
          const auto& center = (*trust_center)[k];
          const double r = config.trust_translation;
          x = {std::max(x.lower, center.x - r), std::min(x.upper, center.x + r)};
          y = {std::max(y.lower, center.y - r), std::min(y.upper, center.y + r)};
          yaw = {center.theta - config.trust_heading, center.theta + config.trust_heading};
        }
        Bounds speed{-config.reverse_speed_limit, vehicle.max_velocity};
        if (!gears.empty()) {
          if (gears[k-1] != gears[k]) speed = {0, 0};
          else if (gears[k] > 0) speed.lower = 0;
          else speed.upper = 0;
        }
        variables_.insert(variables_.end(), {x, y, yaw, speed});
      }
    }
    for (Index k = 0; k < intervals_; ++k) {
      if (PlanningClock::now() >= deadline_) return;
      guess_.insert(guess_.end(), {warm[k].phi, warm[k].a});
      variables_.insert(variables_.end(), {{-vehicle.max_steering, vehicle.max_steering},
                                           {-vehicle.max_acceleration, vehicle.max_acceleration}});
      const Index row = constraints_.size();
      constraints_.insert(constraints_.end(), {{0, 0}, {0, 0}, {0, 0}, {0, 0},
                                               {-vehicle.max_steering_rate, vehicle.max_steering_rate}});
      for (Index i = 0; i < 4; ++i) {
        linear(row + i, state(k + 1) + i, 1.0);
        linear(row + i, state(k) + i, -1.0);
      }
      auto& dynamics = dynamics_.emplace_back();
      dynamics.add(state(k) + 2, 0);  // heading
      dynamics.add(state(k) + 3, 1);  // speed
      dynamics.add(input(k), 2);      // steering
      dynamics.add(input(k) + 1, 3);  // acceleration
      dynamics.add(stepColumn(k), 4);
      dynamics.prepare(row, 4, jacobian_, hessian_);

      auto& control = controls_.emplace_back();
      control.add(input(k), 0);
      control.add(input(k) + 1, 1);
      if (k > 0) {
        control.add(input(k - 1), 2);
        control.add(input(k - 1) + 1, 3);
      } else {
        control.constants[2] = previous_input.phi;
        control.constants[3] = previous_input.a;
      }
      control.add(stepColumn(k), 4);
      if (exact_) control.add(stepColumn(std::max(k - 1, 0)), 5);
      control.prepare(row + 4, 1, jacobian_, hessian_);
    }

    // CDC (7) and TCST (15), (18) apply the dual constraints at the
    // interval starts. The separate fixed terminal state has no slack cost.
    physical_columns_ = variables_.size();
    physical_rows_ = constraints_.size();
    if (previous) start_multipliers_ = previous->physical;
    else {
      start_multipliers_.lower.resize(physical_columns_, 1.0);
      start_multipliers_.upper.resize(physical_columns_, 1.0);
      start_multipliers_.rows.resize(physical_rows_, 0.0);
    }
    for (const auto& key : keys) {
      if (PlanningClock::now() >= deadline_) return;
      const ObstacleWarmStart* saved = nullptr;
      if (previous) {
        const auto found = previous->obstacles.find(key);
        if (found != previous->obstacles.end()) saved = &found->second;
      }
      const double extra = refinement_keys.count(key) ? config.refinement_clearance_buffer : 0.0;
      addObstacle(key, scene.obstacles()[key.second], vehicle, saved, extra);
    }
  }

  bool get_nlp_info(Index& n, Index& m, Index& jac_nnz, Index& hess_nnz,
                    IndexStyleEnum& style) override {
    n = variables_.size();
    m = constraints_.size();
    jac_nnz = jacobian_.entries.size();
    hess_nnz = hessian_.entries.size();
    style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Index, Number* lower, Number* upper, Index, Number* g_lower,
                       Number* g_upper) override {
    for (std::size_t i = 0; i < variables_.size(); ++i) {
      lower[i] = variables_[i].lower;
      upper[i] = variables_[i].upper;
    }
    for (std::size_t i = 0; i < constraints_.size(); ++i) {
      g_lower[i] = constraints_[i].lower;
      g_upper[i] = constraints_[i].upper;
    }
    return true;
  }

  bool get_starting_point(Index, bool init_x, Number* x, bool init_z, Number* z_l, Number* z_u,
                          Index, bool init_lambda, Number* multipliers) override {
    if (init_x) std::copy(guess_.begin(), guess_.end(), x);
    if (init_z) {
      std::copy(start_multipliers_.lower.begin(), start_multipliers_.lower.end(), z_l);
      std::copy(start_multipliers_.upper.begin(), start_multipliers_.upper.end(), z_u);
    }
    if (init_lambda)
      std::copy(start_multipliers_.rows.begin(), start_multipliers_.rows.end(), multipliers);
    return true;
  }

  bool intermediate_callback(Ipopt::AlgorithmMode, Index iteration, Number, Number, Number, Number,
                             Number, Number, Number, Number, Index, const Ipopt::IpoptData*,
                             Ipopt::IpoptCalculatedQuantities*) override {
    iterations_ = iteration;
    return PlanningClock::now() < deadline_;
  }

  bool eval_f(Index, const Number* x, bool, Number& objective) override {
    objective = exact_ ? 0.0 : time_cost_coefficient_ * x[0];
    for (const auto& control : controls_) objective += effort(control.arguments<double>(x));
    for (Index slack : slack_columns_) objective += config_.penetration_weight * x[slack];
    return std::isfinite(objective);
  }

  bool eval_grad_f(Index n, const Number* x, bool, Number* gradient) override {
    std::fill_n(gradient, n, 0.0);
    if (!exact_) gradient[0] = time_cost_coefficient_;
    for (const auto& control : controls_) control.addGradient(effort(control.arguments<Jet>(x)), gradient);
    for (Index slack : slack_columns_) gradient[slack] = config_.penetration_weight;
    return true;
  }

  bool eval_g(Index, const Number* x, bool, Index m, Number* g) override {
    std::fill_n(g, m, 0.0);
    for (const auto& term : linear_) g[term.row] += term.scale * x[term.column];
    evaluateConstraints<double>(x, [&](const Block&, Index row, Index offset, double value) {
      g[row + offset] += value;
    });
    return true;
  }

  bool eval_jac_g(Index, const Number* x, bool, Index, Index nz, Index* rows,
                  Index* columns, Number* values) override {
    if (!values) {
      jacobian_.copyTo(rows, columns);
      return true;
    }
    std::fill_n(values, nz, 0.0);
    for (const auto& term : linear_) values[term.slot] += term.scale;
    evaluateConstraints<Jet>(x, [&](const Block& block, Index, Index offset, const Jet& y) {
      block.addJacobian(offset, y, values);
    });
    return true;
  }

  bool eval_h(Index, const Number* x, bool, Number obj_factor, Index, const Number* lambda,
              bool, Index nz, Index* rows, Index* columns, Number* values) override {
    if (!values) {
      hessian_.copyTo(rows, columns);
      return true;
    }
    std::fill_n(values, nz, 0.0);
    for (const auto& control : controls_)
      control.addHessian(effort(control.arguments<Jet>(x)), obj_factor, values);
    evaluateConstraints<Jet>(x, [&](const Block& block, Index row, Index offset, const Jet& y) {
      block.addHessian(y, lambda[row + offset], values);
    });
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn status, Index n, const Number* x, const Number* z_l,
                         const Number* z_u, Index m, const Number* g, const Number* multipliers,
                         Number objective,
                         const Ipopt::IpoptData*, Ipopt::IpoptCalculatedQuantities*) override {
    if (!std::isfinite(objective) ||
        !std::all_of(x, x + n, [](double v) { return std::isfinite(v); }) ||
        !std::all_of(g, g + m, [](double v) { return std::isfinite(v); }))
      return;

    solution_.objective = objective;
    solution_.max_constraint_violation = 0.0;
    for (Index i = 0; i < n; ++i)
      solution_.max_constraint_violation =
          std::max(solution_.max_constraint_violation, variables_[i].violation(x[i]));
    for (Index i = 0; i < m; ++i)
      solution_.max_constraint_violation =
          std::max(solution_.max_constraint_violation, constraints_[i].violation(g[i]));
    for (Index slack : slack_columns_) solution_.total_penetration_slack += x[slack];

    double time = 0.0;
    for (Index k = 0; k <= intervals_; ++k) {
      const double* s = x + state(k);
      TrajectoryPoint p{s[0], s[1], s[2], s[3]};
      p.t = exact_ ? time : k * x[0];
      if (k < intervals_) {
        p.phi = x[input(k)];
        p.a = x[input(k) + 1];
        const double previous_step = x[stepColumn(std::max(k - 1, 0))];
        p.omega = (p.phi - (k == 0 ? controls_[0].constants[2] : x[input(k - 1)])) / previous_step;
        time += x[stepColumn(k)];
      }
      solution_.trajectory.push_back(p);
    }
    solution_.final_time = solution_.trajectory.back().t;
    solution_.step = solution_.final_time / intervals_;
    if (status == Ipopt::SUCCESS || status == Ipopt::STOP_AT_ACCEPTABLE_POINT) {
      const auto copy = [&](Index col, Index cols, Index row, Index rows) {
        Multipliers values;
        values.lower.assign(z_l + col, z_l + col + cols);
        values.upper.assign(z_u + col, z_u + col + cols);
        values.rows.assign(multipliers + row, multipliers + row + rows);
        return values;
      };
      next_warm_.step = x[0];
      next_warm_.physical = copy(0, physical_columns_, 0, physical_rows_);
      for (const auto& collision : collisions_) {
        const auto col = collision.column;
        const auto cols = collision.variables;
        auto& saved = next_warm_.obstacles[collision.key];
        saved.pose = solution_.trajectory[collision.key.first].pose();
        saved.geometry.assign(x + col, x + col + cols);
        saved.ipopt = copy(col, cols, collision.row, 4);
      }
    }
  }

  NlpResult takeResult() {
    ObstacleRoundReport report;
    report.active_pairs = collisions_.size();
    report.geometric_dual_variables = physical_columns_ > 0
        ? variables_.size() - physical_columns_ - slack_columns_.size() : 0;
    report.jacobian_nonzeros = jacobian_.entries.size();
    report.hessian_nonzeros = hessian_.entries.size();
    report.iterations = iterations_;
    return {std::move(solution_), report, std::move(next_warm_)};
  }

 private:
  struct LinearEntry { Index row, column, slot; double scale; };
  struct CollisionBlock {
    Index row, column, variables;
    ObstacleKey key;
    Block block;
  };

  Index timeColumns() const { return local_time_ ? intervals_ : 1; }
  Index stepColumn(Index k) const { return local_time_ ? k : 0; }
  Index state(Index k) const { return timeColumns() + 4 * k; }
  Index input(Index k) const { return state(intervals_ + 1) + 2 * k; }

  void linear(Index row, Index column, double scale) {
    if (scale != 0.0) linear_.push_back({row, column, jacobian_.add(row, column), scale});
  }

  void addObstacle(const ObstacleKey& key, const ConvexObstacle& obstacle,
                   const VehicleParameters& vehicle, const ObstacleWarmStart* saved, double extra) {
    const Index k = key.first;
    const auto& faces = obstacle.faces();
    const Index lambda = variables_.size();
    const Index mu = lambda + faces.size();
    const auto pose = warm_[k].pose();
    const Index row = constraints_.size();
    // Since the next primal seed is the previous solution, its valid
    // geometric certificate stays associated with this (knot, obstacle).
    const bool reuse = saved && std::hypot(saved->pose.x - pose.x, saved->pose.y - pose.y) <= 1e-8 &&
                       std::abs(saved->pose.theta - pose.theta) <= 1e-8 &&
                       std::all_of(saved->geometry.begin(), saved->geometry.end(),
                                   [](double v) { return std::isfinite(v) && v >= -1e-8; }) &&
                       std::all_of(saved->ipopt.rows.begin(), saved->ipopt.rows.end(),
                                   [](double v) { return std::isfinite(v); });
    variables_.resize(mu + 4, {0.0, kInfinity});
    if (reuse) {
      guess_.insert(guess_.end(), saved->geometry.begin(), saved->geometry.end());
      start_multipliers_.lower.insert(start_multipliers_.lower.end(), saved->ipopt.lower.begin(),
                                      saved->ipopt.lower.end());
      start_multipliers_.upper.insert(start_multipliers_.upper.end(), saved->ipopt.upper.begin(),
                                      saved->ipopt.upper.end());
      start_multipliers_.rows.insert(start_multipliers_.rows.end(), saved->ipopt.rows.begin(),
                                     saved->ipopt.rows.end());
    } else {
      const auto dual = SignedDistance(pose, vehicle, obstacle);
      guess_.insert(guess_.end(), dual.lambda.begin(), dual.lambda.end());
      guess_.insert(guess_.end(), dual.mu.begin(), dual.mu.end());
      if (soft_) guess_.push_back(std::max(0.0, separation_lower_ - dual.signed_distance));
      start_multipliers_.lower.resize(mu + 4 + soft_, 1.0);
      start_multipliers_.upper.resize(mu + 4 + soft_, 1.0);
      start_multipliers_.rows.resize(row + 4, 0.0);
    }

    const double norm_lower = config_.collision_formulation == CollisionFormulation::Distance
                                  ? -kInfinity : 1.0;
    // IPOPT accepts closed bounds. Keep the separation residual positive
    // even after allowing the configured feasibility tolerance.
    constraints_.insert(constraints_.end(), {{norm_lower, 1.0}, {0, 0}, {0, 0},
                                             {separation_lower_ + extra, kInfinity}});
    if (soft_) {
      const Index slack = variables_.size();
      slack_columns_.push_back(slack);
      variables_.push_back({0.0, kInfinity});
      linear(row + 3, slack, 1.0);
    }
    linear(row + 1, mu, 1.0);
    linear(row + 1, mu + 2, -1.0);
    linear(row + 2, mu + 1, 1.0);
    linear(row + 2, mu + 3, -1.0);
    for (Index i = 0; i < 4; ++i) linear(row + 3, mu + i, -body_g_[i]);

    auto& collision = collisions_.emplace_back();
    collision.row = row;
    collision.column = lambda;
    collision.variables = variables_.size() - lambda;
    collision.key = key;
    auto& block = collision.block;
    block.add(state(k), 0);
    block.add(state(k) + 1, 1);
    block.add(state(k) + 2, 2);
    for (std::size_t i = 0; i < faces.size(); ++i) {
      block.add(lambda + i, 3, faces[i].normal.x());
      block.add(lambda + i, 4, faces[i].normal.y());
      linear(row + 3, lambda + i, -faces[i].offset);
    }
    block.prepare(row, 4, jacobian_, hessian_);
  }

  template <class Scalar>
  Scalar effort(const std::array<Scalar, kLocalSize>& p) const {
    const auto& [steer, acc, prev_steer, prev_acc, step, previous_step] = p;
    const auto quadratic = [](const Eigen::Matrix2d& q, const Scalar& a, const Scalar& b) {
      return q(0, 0) * Square(a) + (2.0 * q(0, 1)) * a * b + q(1, 1) * Square(b);
    };
    const auto input = quadratic(config_.input_weights, steer, acc);
    const auto change = quadratic(config_.input_rate_weights, steer - prev_steer, acc - prev_acc);
    if (exact_)
      return step * (config_.time_weight + input) + change * Inverse(previous_step);
    return input + change * Square(Inverse(step));
  }

  template <class Scalar, class Emit>
  void evaluateConstraints(const double* x, const Emit& emit) const {
    for (Index k = 0; k < intervals_; ++k) {
      const auto& dynamics = dynamics_[k];
      const auto args = dynamics.arguments<Scalar>(x);
      const auto& [heading, speed, steer, acc, step, unused] = args;
      const auto curvature = (1.0 / wheelbase_) * Tan(steer);
      const auto distance = step * (speed + (exact_ ? 0.5 : midpoint_fraction_) * step * acc);
      const auto turn = distance * curvature;
      const auto integration_heading = exact_ ? heading + 0.5 * turn
                                               : heading + midpoint_fraction_ * step * speed * curvature;
      const auto chord = exact_ ? distance * Sinc(0.5 * turn) : distance;
      const Index row = 5 * k;
      emit(dynamics, row, 0, -1.0 * chord * Cos(integration_heading));
      emit(dynamics, row, 1, -1.0 * chord * Sin(integration_heading));
      emit(dynamics, row, 2, -1.0 * turn);
      emit(dynamics, row, 3, -1.0 * step * acc);
      const auto& control = controls_[k];
      const auto p = control.arguments<Scalar>(x);
      emit(control, row + 4, 0, (p[0] - p[2]) * Inverse(p[exact_ ? 5 : 4]));
    }
    for (const auto& collision : collisions_) {
      const auto& block = collision.block;
      const auto [px, py, heading, nx, ny, unused] = block.arguments<Scalar>(x);
      const auto c = Cos(heading), s = Sin(heading);
      emit(block, collision.row, 0, Square(nx) + Square(ny));
      emit(block, collision.row, 1, c * nx + s * ny);
      emit(block, collision.row, 2, c * ny - s * nx);
      emit(block, collision.row, 3, px * nx + py * ny);
    }
  }

  const PlanningClock::time_point deadline_;
  const Trajectory& warm_;
  Index physical_columns_ = 0, physical_rows_ = 0;
  Index iterations_ = 0;
  Multipliers start_multipliers_;
  NlpWarmStart next_warm_;
  const TrajectoryOptimizerConfig& config_;
  Index intervals_;
  double wheelbase_;
  bool soft_, exact_, local_time_;
  double midpoint_fraction_;
  double time_cost_coefficient_;
  double separation_lower_;
  std::array<double, 4> body_g_;
  std::vector<double> guess_;
  std::vector<Bounds> variables_, constraints_;
  std::vector<Block> dynamics_, controls_;
  std::vector<CollisionBlock> collisions_;
  std::vector<LinearEntry> linear_;
  std::vector<Index> slack_columns_;
  Sparsity jacobian_, hessian_;
  OptimizationResult solution_;
};

}  // namespace

NlpResult SolveObca(const Scene& scene, const Trajectory& guess,
                    const TrajectoryPoint& start, const VehicleParameters& vehicle,
                    const TrajectoryOptimizerConfig& config, const ObstacleKeys& keys,
                    const std::vector<double>& nominal_steps, const ObstacleKeys& refinement_keys,
                    const std::vector<int>& gears, bool local_time,
                    const Trajectory* trust_center, const NlpWarmStart* previous,
                    PlanningClock::time_point deadline) {
  const auto assembly_start = PlanningClock::now();
  Ipopt::SmartPtr<Problem> problem =
      new Problem(scene, guess, start, vehicle, config, keys, nominal_steps, refinement_keys,
                  gears, local_time,
                  trust_center, previous, deadline);
  const auto assembly_end = PlanningClock::now();
  auto status = Ipopt::User_Requested_Stop;
  if (assembly_end < deadline) {
    Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
    auto options = app->Options();
    options->SetIntegerValue("print_level", 0);
    options->SetStringValue("sb", "yes");
    options->SetIntegerValue("max_iter", config.max_iterations);
    options->SetNumericValue("tol", config.tolerance);
    options->SetNumericValue("constr_viol_tol", config.tolerance);
    options->SetNumericValue("acceptable_tol", 10.0 * config.tolerance);
    options->SetNumericValue("acceptable_constr_viol_tol", config.tolerance);
    options->SetNumericValue("bound_relax_factor", 0.0);
    options->SetStringValue("mu_strategy", "adaptive");
    if (previous) {
      options->SetStringValue("warm_start_init_point", "yes");
      options->SetNumericValue("warm_start_bound_push", 1e-6);
      options->SetNumericValue("warm_start_mult_bound_push", 1e-6);
    }
    const double remaining = RemainingPlanningSeconds(deadline);
    if (remaining > 0.0) {
      options->SetNumericValue("max_wall_time", remaining);
      status = app->Initialize();
      if (status == Ipopt::Solve_Succeeded) status = app->OptimizeTNLP(problem);
    }
  }

  auto solved = problem->takeResult();
  solved.report.assembly_seconds = std::chrono::duration<double>(assembly_end - assembly_start).count();
  solved.report.ipopt_seconds = std::chrono::duration<double>(PlanningClock::now() - assembly_end).count();
  solved.report.solver_status = solved.result.solver_status = static_cast<int>(status);
  if (PlanningClock::now() >= deadline || status == Ipopt::Maximum_WallTime_Exceeded ||
      status == Ipopt::User_Requested_Stop) {
    solved.result.trajectory.clear();
    solved.result.message = "OBCA deadline reached";
  } else if (status != Ipopt::Solve_Succeeded && status != Ipopt::Solved_To_Acceptable_Level) {
    solved.result.trajectory.clear();
    solved.result.message = "IPOPT did not solve the OBCA nonlinear program";
  }
  return solved;
}

}  // namespace planning_control::self_h_obca::detail
