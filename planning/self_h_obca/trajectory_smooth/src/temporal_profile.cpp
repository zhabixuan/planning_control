#include "temporal_profile.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpTNLP.hpp>

namespace planning_control::self_h_obca::detail {
namespace {

using Ipopt::Index;
using Ipopt::Number;

// Fixed-time PJSO. Eliminate j = (b[k+1] - b[k])/h and retain
// the two exact integration equalities and the quadratic jerk cost.
class ProgressQp final : public Ipopt::TNLP {
 public:
  ProgressQp(const std::vector<ProgressKnot>& reference, double h, double vmax, double amax,
             PlanningClock::time_point deadline)
      : reference_(reference), intervals_(static_cast<Index>(reference.size()) - 1),
        vmax_(vmax), amax_(amax), jerk_weight_(1.0 / (h * h)), deadline_(deadline) {
    for (Index k = 0; k < intervals_; ++k) {
      const Index s = 3 * k, v = s + 1, a = s + 2;
      addRow({{s + 3, 1}, {s, -1}, {v, -h}, {a, -h * h / 3}, {a + 3, -h * h / 6}});
      addRow({{v + 3, 1}, {v, -1}, {a, -h / 2}, {a + 3, -h / 2}});
      // The middle Bernstein coefficient bounds the interior quadratic speed
      // together with its two endpoint coefficients.
      addRow({{v, 1}, {a, h / 2}});
    }
  }

  bool get_nlp_info(Index& n, Index& m, Index& jac, Index& hess, IndexStyleEnum& style) override {
    n = 3 * (intervals_ + 1);
    m = 3 * intervals_;
    jac = jacobian_.size();
    hess = 2 * (intervals_ + 1) + intervals_;
    style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Index, Number* lower, Number* upper, Index m, Number* gl, Number* gu) override {
    for (Index k = 0; k <= intervals_; ++k) {
      lower[3*k] = lower[3*k+1] = 0;
      upper[3*k] = reference_.back().s;
      upper[3*k+1] = vmax_;
      lower[3*k+2] = -amax_;
      upper[3*k+2] = amax_;
    }
    for (const Index k : {Index{0}, intervals_}) {
      lower[3*k] = upper[3*k] = reference_[k].s;
      lower[3*k+1] = upper[3*k+1] = reference_[k].speed;
    }
    for (Index i = 0; i < m; ++i) {
      gl[i] = 0;
      gu[i] = i % 3 == 2 ? vmax_ : 0;
    }
    return true;
  }

  bool get_starting_point(Index, bool init_x, Number* x, bool init_z, Number*, Number*,
                          Index, bool init_lambda, Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    for (const auto& p : reference_) {
      *x++ = p.s;
      *x++ = p.speed;
      *x++ = p.acceleration;
    }
    return true;
  }

  bool eval_f(Index, const Number* x, bool, Number& objective) override {
    objective = 0;
    for (Index k = 0; k <= intervals_; ++k) {
      const double error = x[3*k] - reference_[k].s;
      const double a = x[3*k+2];
      objective += 0.2 * error * error + 0.02 * a * a;
      if (k < intervals_) {
        const double change = x[3*k+5] - a;
        objective += jerk_weight_ * change * change;
      }
    }
    return true;
  }

  bool eval_grad_f(Index n, const Number* x, bool, Number* grad) override {
    std::fill_n(grad, n, 0.0);
    for (Index k = 0; k <= intervals_; ++k) {
      grad[3*k] = 0.4 * (x[3*k] - reference_[k].s);
      grad[3*k+2] += 0.04 * x[3*k+2];
      if (k == intervals_) break;
      const double derivative = 2 * jerk_weight_ * (x[3*k+5] - x[3*k+2]);
      grad[3*k+2] -= derivative;
      grad[3*k+5] += derivative;
    }
    return true;
  }

  bool eval_g(Index, const Number* x, bool, Index m, Number* g) override {
    std::fill_n(g, m, 0.0);
    for (const auto& e : jacobian_) g[e.row] += e.value * x[e.column];
    return true;
  }

  bool eval_jac_g(Index, const Number*, bool, Index, Index nz, Index* rows, Index* columns,
                  Number* values) override {
    for (Index i = 0; i < nz; ++i) {
      const auto& e = jacobian_[i];
      if (values) values[i] = e.value;
      else {
        rows[i] = e.row;
        columns[i] = e.column;
      }
    }
    return true;
  }

  bool eval_h(Index, const Number*, bool, Number factor, Index, const Number*, bool, Index,
              Index* rows, Index* columns, Number* values) override {
    Index entry = 0;
    const auto emit = [&](Index row, Index column, double value) {
      if (values) values[entry] = factor * value;
      else {
        rows[entry] = row;
        columns[entry] = column;
      }
      ++entry;
    };
    for (Index k = 0; k <= intervals_; ++k) {
      const Index a = 3*k+2;
      emit(3*k, 3*k, 0.4);
      emit(a, a, 0.04 + 2 * jerk_weight_ * ((k > 0) + (k < intervals_)));
      if (k > 0) emit(a, a-3, -2 * jerk_weight_);
    }
    return true;
  }

  bool intermediate_callback(Ipopt::AlgorithmMode, Index, Number, Number, Number, Number,
                             Number, Number, Number, Number, Index, const Ipopt::IpoptData*,
                             Ipopt::IpoptCalculatedQuantities*) override {
    return PlanningClock::now() < deadline_;
  }

  void finalize_solution(Ipopt::SolverReturn, Index, const Number* x, const Number*, const Number*,
                         Index, const Number*, const Number*, Number, const Ipopt::IpoptData*,
                         Ipopt::IpoptCalculatedQuantities*) override {
    for (Index k = 0; k <= intervals_; ++k)
      profile.push_back({x[3*k], x[3*k+1], x[3*k+2]});
  }

  std::vector<ProgressKnot> profile;

 private:
  struct Entry { Index row, column; double value; };

  void addRow(std::initializer_list<std::pair<Index, double>> terms) {
    for (const auto& [column, value] : terms) jacobian_.push_back({next_row_, column, value});
    ++next_row_;
  }

  const std::vector<ProgressKnot>& reference_;
  Index intervals_, next_row_ = 0;
  double vmax_, amax_, jerk_weight_;
  PlanningClock::time_point deadline_;
  std::vector<Entry> jacobian_;
};

}  // namespace

std::vector<ProgressKnot> TrapezoidalProfile(std::size_t intervals, double step, double distance,
                                            double vmax, double amax, double v0, double vf) {
  std::vector<ProgressKnot> profile(intervals + 1);
  std::vector<double> lower(intervals + 1), upper(intervals + 1);
  double minimum = 0, maximum = 0;
  for (std::size_t k = 0; k <= intervals; ++k) {
    const double from_start = amax * step * k, to_end = amax * step * (intervals - k);
    lower[k] = std::max({0.0, v0 - from_start, vf - to_end});
    upper[k] = std::min({vmax, v0 + from_start, vf + to_end});
    if (lower[k] > upper[k] + 1e-10) return {};
    const double weight = (k == 0 || k == intervals) ? step / 2 : step;
    minimum += weight * lower[k];
    maximum += weight * upper[k];
  }
  if (distance < minimum - 1e-10 || distance > maximum + 1e-10) return {};
  // Use the smallest speed cap whose acceleration-limited trapezoid travels
  // the required distance on this grid, including the specified endpoints.
  double lo = 0, hi = vmax;
  for (int i = 0; i < 45; ++i) {
    const double cap = (lo + hi) / 2;
    double integral = 0;
    for (std::size_t k = 0; k <= intervals; ++k) {
      const double weight = (k == 0 || k == intervals) ? step / 2 : step;
      integral += weight * std::clamp(cap, lower[k], std::max(lower[k], upper[k]));
    }
    if (integral < distance) lo = cap;
    else hi = cap;
  }
  for (std::size_t k = 0; k <= intervals; ++k) {
    auto& p = profile[k];
    p.speed = std::clamp(hi, lower[k], std::max(lower[k], upper[k]));
    if (k == 0) continue;
    auto& previous = profile[k-1];
    p.s = previous.s + step * (previous.speed + p.speed) / 2;
    previous.acceleration = (p.speed - previous.speed) / step;
  }
  profile.back().s = distance;
  return profile;
}

std::vector<ProgressKnot> SolveProgressQp(const std::vector<ProgressKnot>& reference,
                                         double step, double vmax, double amax,
                                         PlanningClock::time_point deadline) {
  const double remaining = RemainingPlanningSeconds(deadline);
  if (remaining <= 0.0) return {};
  Ipopt::SmartPtr<ProgressQp> problem = new ProgressQp(reference, step, vmax, amax, deadline);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  auto options = app->Options();
  options->SetIntegerValue("print_level", 0);
  options->SetStringValue("sb", "yes");
  options->SetIntegerValue("max_iter", 60);
  options->SetNumericValue("tol", 1e-7);
  options->SetNumericValue("bound_relax_factor", 0.0);
  options->SetStringValue("jac_c_constant", "yes");
  options->SetStringValue("jac_d_constant", "yes");
  options->SetStringValue("hessian_constant", "yes");
  options->SetNumericValue("max_wall_time", remaining);
  auto status = app->Initialize();
  if (status == Ipopt::Solve_Succeeded) status = app->OptimizeTNLP(problem);
  if (status != Ipopt::Solve_Succeeded && status != Ipopt::Solved_To_Acceptable_Level) return {};

  auto& profile = problem->profile;
  for (std::size_t k = 0; k + 1 < profile.size(); ++k) {
    const auto& p = profile[k];
    const auto& q = profile[k+1];
    const double change = q.acceleration - p.acceleration;
    if (std::abs(change) < 1e-12) continue;
    const double fraction = -p.acceleration / change;
    if (fraction > 0 && fraction < 1) {
      const double speed = p.speed + step * fraction * p.acceleration / 2;
      if (speed < -1e-7 || speed > vmax + 1e-7) return {};
    }
  }
  profile.front().s = 0;
  profile.front().speed = reference.front().speed;
  profile.back().s = reference.back().s;
  profile.back().speed = reference.back().speed;
  return std::move(profile);
}

}  // namespace planning_control::self_h_obca::detail
