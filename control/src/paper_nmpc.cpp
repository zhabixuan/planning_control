#include "planning_control/artificial_reference_nmpc.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpSolveStatistics.hpp>
#include <coin/IpTNLP.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace planning_control {
namespace {

constexpr double kLarge = 1.0e19;
constexpr double kEps = 1.0e-9;

struct HalfspacePolygon {
  std::vector<Pose2d> vertices;
  std::vector<std::array<double, 2>> a;
  std::vector<double> b;
};

double Cross(const Pose2d& o, const Pose2d& a, const Pose2d& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

std::vector<Pose2d> ConvexHull(std::vector<Pose2d> points) {
  std::sort(points.begin(), points.end(), [](const Pose2d& lhs, const Pose2d& rhs) {
    return lhs.x < rhs.x || (lhs.x == rhs.x && lhs.y < rhs.y);
  });
  points.erase(std::unique(points.begin(), points.end(), [](const Pose2d& lhs, const Pose2d& rhs) {
    return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y) < 1.0e-9;
  }), points.end());
  if (points.size() < 3) throw std::invalid_argument("an obstacle needs at least three vertices");
  std::vector<Pose2d> hull(2 * points.size());
  std::size_t k = 0;
  for (const auto& point : points) {
    while (k >= 2 && Cross(hull[k - 2], hull[k - 1], point) <= 0.0) --k;
    hull[k++] = point;
  }
  for (std::size_t i = points.size() - 1, lower = k + 1; i-- > 0;) {
    while (k >= lower && Cross(hull[k - 2], hull[k - 1], points[i]) <= 0.0) --k;
    hull[k++] = points[i];
  }
  hull.resize(k - 1);
  return hull;
}

HalfspacePolygon MakeHalfspace(const ConvexObstacle& obstacle) {
  HalfspacePolygon result;
  result.vertices = ConvexHull(obstacle.vertices);
  for (std::size_t i = 0; i < result.vertices.size(); ++i) {
    const auto& p = result.vertices[i];
    const auto& q = result.vertices[(i + 1) % result.vertices.size()];
    const double dx = q.x - p.x;
    const double dy = q.y - p.y;
    const double length = std::hypot(dx, dy);
    const std::array<double, 2> outward{{dy / length, -dx / length}};
    result.a.push_back(outward);
    result.b.push_back(outward[0] * p.x + outward[1] * p.y);
  }
  return result;
}

std::array<Pose2d, 4> VehiclePolygon(const Pose2d& state,
                                    const VehicleParameters& vehicle) {
  const double rear = -vehicle.rear_overhang;
  const double front = vehicle.wheelbase + vehicle.front_overhang;
  const double half = 0.5 * vehicle.width;
  const double c = std::cos(state.theta), s = std::sin(state.theta);
  const std::array<std::array<double, 2>, 4> local{{
      {{rear, -half}}, {{front, -half}}, {{front, half}}, {{rear, half}}}};
  std::array<Pose2d, 4> polygon{};
  for (std::size_t i = 0; i < local.size(); ++i) {
    polygon[i].x = state.x + c * local[i][0] - s * local[i][1];
    polygon[i].y = state.y + s * local[i][0] + c * local[i][1];
  }
  return polygon;
}

double PointSegmentDistance(const Pose2d& p, const Pose2d& a, const Pose2d& b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double length2 = dx * dx + dy * dy;
  const double t = length2 > 0.0
      ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length2, 0.0, 1.0)
      : 0.0;
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

bool PointInside(const Pose2d& p, const std::vector<Pose2d>& polygon) {
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto& a = polygon[j];
    const auto& b = polygon[i];
    if (((a.y > p.y) != (b.y > p.y)) &&
        p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

bool SegmentsIntersect(const Pose2d& a, const Pose2d& b,
                       const Pose2d& c, const Pose2d& d) {
  const double c1 = Cross(a, b, c), c2 = Cross(a, b, d);
  const double c3 = Cross(c, d, a), c4 = Cross(c, d, b);
  if (((c1 > kEps && c2 < -kEps) || (c1 < -kEps && c2 > kEps)) &&
      ((c3 > kEps && c4 < -kEps) || (c3 < -kEps && c4 > kEps))) return true;
  const auto on_segment = [](const Pose2d& p, const Pose2d& q, const Pose2d& r) {
    return std::abs(Cross(p, q, r)) <= kEps
        && r.x >= std::min(p.x, q.x) - kEps && r.x <= std::max(p.x, q.x) + kEps
        && r.y >= std::min(p.y, q.y) - kEps && r.y <= std::max(p.y, q.y) + kEps;
  };
  return on_segment(a, b, c) || on_segment(a, b, d)
      || on_segment(c, d, a) || on_segment(c, d, b);
}

double PolygonDistance(const std::array<Pose2d, 4>& vehicle,
                       const std::vector<Pose2d>& obstacle) {
  std::vector<Pose2d> vehicle_vector(vehicle.begin(), vehicle.end());
  for (const auto& p : vehicle) if (PointInside(p, obstacle)) return 0.0;
  for (const auto& p : obstacle) if (PointInside(p, vehicle_vector)) return 0.0;
  double distance = kInfinity;
  for (std::size_t i = 0; i < vehicle.size(); ++i) {
    const auto& a = vehicle[i];
    const auto& b = vehicle[(i + 1) % vehicle.size()];
    for (std::size_t j = 0; j < obstacle.size(); ++j) {
      const auto& c = obstacle[j];
      const auto& d = obstacle[(j + 1) % obstacle.size()];
      if (SegmentsIntersect(a, b, c, d)) return 0.0;
      distance = std::min({distance, PointSegmentDistance(a, c, d),
                           PointSegmentDistance(b, c, d),
                           PointSegmentDistance(c, a, b),
                           PointSegmentDistance(d, a, b)});
    }
  }
  return distance;
}

struct MotionTerms {
  double gx = 0.0, gy = 0.0;
  double gx_theta = 0.0, gy_theta = 0.0;
  double gx_omega = 0.0, gy_omega = 0.0;
};

MotionTerms IntegratorTerms(double theta, double omega, double period) {
  MotionTerms terms;
  if (std::abs(omega) < 1.0e-6) {
    terms.gx = period * std::cos(theta);
    terms.gy = period * std::sin(theta);
    terms.gx_theta = -period * std::sin(theta);
    terms.gy_theta = period * std::cos(theta);
    terms.gx_omega = -0.5 * period * period * std::sin(theta);
    terms.gy_omega = 0.5 * period * period * std::cos(theta);
    return terms;
  }
  const double future = theta + period * omega;
  const double sin_delta = std::sin(future) - std::sin(theta);
  const double cos_delta = std::cos(theta) - std::cos(future);
  terms.gx = sin_delta / omega;
  terms.gy = cos_delta / omega;
  terms.gx_theta = (std::cos(future) - std::cos(theta)) / omega;
  terms.gy_theta = (std::sin(future) - std::sin(theta)) / omega;
  terms.gx_omega = (period * std::cos(future) * omega - sin_delta) / (omega * omega);
  terms.gy_omega = (period * std::sin(future) * omega - cos_delta) / (omega * omega);
  return terms;
}

struct DualIndex { int nu = 0, mu = 0, count = 0; };
struct CollisionRows { int clearance = 0, stationarity_x = 0, stationarity_y = 0, norm = 0; };

class ArtificialReferenceNlp final : public Ipopt::TNLP {
 public:
  ArtificialReferenceNlp(const Pose2d& current, const Pose2d& artificial_initial,
                         std::vector<NmpcReference> reference,
                         const std::vector<HalfspacePolygon>& obstacles,
                         const VehicleParameters& vehicle,
                         const ArtificialReferenceNmpcConfig& config,
                         const std::vector<double>* warm)
      : current_(current), artificial_initial_(artificial_initial),
        reference_(std::move(reference)), obstacles_(obstacles),
        vehicle_(vehicle), config_(config) {
    horizon_ = config_.prediction_horizon;
    x_offset_ = 0;
    u_offset_ = x_offset_ + 3 * (horizon_ + 1);
    xa_offset_ = u_offset_ + 2 * horizon_;
    ua_offset_ = xa_offset_ + 3 * (horizon_ + 1);
    int variable = ua_offset_ + 2 * horizon_;
    dual_.resize(static_cast<std::size_t>(horizon_));
    for (int step = 0; step < horizon_; ++step) {
      dual_[static_cast<std::size_t>(step)].resize(obstacles_.size());
      for (std::size_t obstacle = 0; obstacle < obstacles_.size(); ++obstacle) {
        auto& index = dual_[static_cast<std::size_t>(step)][obstacle];
        index.nu = variable;
        index.count = static_cast<int>(obstacles_[obstacle].a.size());
        variable += index.count;
        index.mu = variable;
        variable += 4;
      }
    }
    n_ = variable;

    int row = 0;
    actual_dynamics_row_ = row; row += 3 * horizon_;
    artificial_dynamics_row_ = row; row += 3 * horizon_;
    collision_rows_.resize(static_cast<std::size_t>(horizon_));
    for (int step = 0; step < horizon_; ++step) {
      collision_rows_[static_cast<std::size_t>(step)].resize(obstacles_.size());
      for (std::size_t obstacle = 0; obstacle < obstacles_.size(); ++obstacle) {
        auto& rows = collision_rows_[static_cast<std::size_t>(step)][obstacle];
        rows.clearance = row++;
        rows.stationarity_x = row++;
        rows.stationarity_y = row++;
        rows.norm = row++;
      }
    }
    m_ = row;
    starting_point_.assign(static_cast<std::size_t>(n_), 0.0);
    makeStartingPoint(warm);
  }

  int xi(int step, int component) const { return x_offset_ + 3 * step + component; }
  int ui(int step, int component) const { return u_offset_ + 2 * step + component; }
  int xai(int step, int component) const { return xa_offset_ + 3 * step + component; }
  int uai(int step, int component) const { return ua_offset_ + 2 * step + component; }

  bool get_nlp_info(Ipopt::Index& n, Ipopt::Index& m, Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag, IndexStyleEnum& index_style) override {
    n = n_;
    m = m_;
    std::vector<Ipopt::Index> rows, columns;
    appendJacobian(nullptr, &rows, &columns, nullptr);
    nnz_jac_g = static_cast<Ipopt::Index>(rows.size());
    nnz_h_lag = 0;
    index_style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Ipopt::Index, Ipopt::Number* lower, Ipopt::Number* upper,
                       Ipopt::Index, Ipopt::Number* g_lower,
                       Ipopt::Number* g_upper) override {
    std::fill(lower, lower + n_, -kLarge);
    std::fill(upper, upper + n_, kLarge);
    for (int step = 0; step < horizon_; ++step) {
      for (int component = 0; component < 2; ++component) {
        const double limit = component == 0 ? config_.max_linear_velocity
                                            : config_.max_angular_velocity;
        lower[ui(step, component)] = -limit;
        upper[ui(step, component)] = limit;
        lower[uai(step, component)] = -limit;
        upper[uai(step, component)] = limit;
      }
      for (const auto& dual : dual_[static_cast<std::size_t>(step)]) {
        for (int i = 0; i < dual.count; ++i) lower[dual.nu + i] = 0.0;
        for (int i = 0; i < 4; ++i) lower[dual.mu + i] = 0.0;
      }
    }
    for (int component = 0; component < 3; ++component) {
      lower[xi(0, component)] = upper[xi(0, component)] =
          component == 0 ? current_.x : (component == 1 ? current_.y : current_.theta);
      lower[xai(0, component)] = upper[xai(0, component)] =
          component == 0 ? artificial_initial_.x
                         : (component == 1 ? artificial_initial_.y : artificial_initial_.theta);
    }

    std::fill(g_lower, g_lower + m_, 0.0);
    std::fill(g_upper, g_upper + m_, 0.0);
    for (const auto& stage : collision_rows_) {
      for (const auto& rows : stage) {
        g_lower[rows.clearance] = config_.safety_distance;
        g_upper[rows.clearance] = kLarge;
        g_lower[rows.norm] = -kLarge;
        g_upper[rows.norm] = 1.0;
      }
    }
    return true;
  }

  bool get_starting_point(Ipopt::Index, bool init_x, Ipopt::Number* x,
                          bool init_z, Ipopt::Number*, Ipopt::Number*,
                          Ipopt::Index, bool init_lambda, Ipopt::Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    std::copy(starting_point_.begin(), starting_point_.end(), x);
    return true;
  }

  bool eval_f(Ipopt::Index, const Ipopt::Number* x, bool,
              Ipopt::Number& objective) override {
    objective = 0.0;
    for (int step = 0; step < horizon_; ++step) {
      for (int component = 0; component < 3; ++component) {
        const double actual_artificial = x[xi(step, component)] - x[xai(step, component)];
        const double artificial_reference = x[xai(step, component)] -
            (component == 0 ? reference_[step].pose.x
                            : (component == 1 ? reference_[step].pose.y
                                              : reference_[step].pose.theta));
        objective += config_.q[component] * actual_artificial * actual_artificial;
        objective += config_.p[component] * artificial_reference * artificial_reference;
      }
      for (int component = 0; component < 2; ++component) {
        const double actual_artificial = x[ui(step, component)] - x[uai(step, component)];
        const double reference_control = component == 0
            ? reference_[step].linear_velocity : reference_[step].angular_velocity;
        const double artificial_reference = x[uai(step, component)] - reference_control;
        objective += config_.s[component] * actual_artificial * actual_artificial;
        objective += config_.h[component] * artificial_reference * artificial_reference;
      }
    }
    return std::isfinite(objective);
  }

  bool eval_grad_f(Ipopt::Index, const Ipopt::Number* x, bool,
                   Ipopt::Number* gradient) override {
    std::fill(gradient, gradient + n_, 0.0);
    for (int step = 0; step < horizon_; ++step) {
      for (int component = 0; component < 3; ++component) {
        const double e1 = x[xi(step, component)] - x[xai(step, component)];
        const double target = component == 0 ? reference_[step].pose.x
            : (component == 1 ? reference_[step].pose.y : reference_[step].pose.theta);
        const double e2 = x[xai(step, component)] - target;
        gradient[xi(step, component)] += 2.0 * config_.q[component] * e1;
        gradient[xai(step, component)] += -2.0 * config_.q[component] * e1
            + 2.0 * config_.p[component] * e2;
      }
      for (int component = 0; component < 2; ++component) {
        const double e1 = x[ui(step, component)] - x[uai(step, component)];
        const double target = component == 0 ? reference_[step].linear_velocity
                                             : reference_[step].angular_velocity;
        const double e2 = x[uai(step, component)] - target;
        gradient[ui(step, component)] += 2.0 * config_.s[component] * e1;
        gradient[uai(step, component)] += -2.0 * config_.s[component] * e1
            + 2.0 * config_.h[component] * e2;
      }
    }
    return true;
  }

  bool eval_g(Ipopt::Index, const Ipopt::Number* x, bool,
              Ipopt::Index, Ipopt::Number* g) override {
    evaluateDynamics(x, false, g);
    evaluateDynamics(x, true, g);
    const std::array<std::array<double, 2>, 4> ao{{
        {{1.0, 0.0}}, {{-1.0, 0.0}}, {{0.0, 1.0}}, {{0.0, -1.0}}}};
    const std::array<double, 4> bo{{
        vehicle_.wheelbase + vehicle_.front_overhang,
        vehicle_.rear_overhang, 0.5 * vehicle_.width, 0.5 * vehicle_.width}};
    for (int stage = 0; stage < horizon_; ++stage) {
      const int state_step = stage + 1;
      const double px = x[xi(state_step, 0)], py = x[xi(state_step, 1)];
      const double theta = x[xi(state_step, 2)];
      const double c = std::cos(theta), s = std::sin(theta);
      for (std::size_t obstacle_index = 0; obstacle_index < obstacles_.size(); ++obstacle_index) {
        const auto& obstacle = obstacles_[obstacle_index];
        const auto& dual = dual_[static_cast<std::size_t>(stage)][obstacle_index];
        const auto& rows = collision_rows_[static_cast<std::size_t>(stage)][obstacle_index];
        double clearance = 0.0, qx = 0.0, qy = 0.0;
        for (int i = 0; i < dual.count; ++i) {
          const double nu = x[dual.nu + i];
          clearance += (obstacle.a[static_cast<std::size_t>(i)][0] * px
                      + obstacle.a[static_cast<std::size_t>(i)][1] * py
                      - obstacle.b[static_cast<std::size_t>(i)]) * nu;
          qx += obstacle.a[static_cast<std::size_t>(i)][0] * nu;
          qy += obstacle.a[static_cast<std::size_t>(i)][1] * nu;
        }
        for (int i = 0; i < 4; ++i) clearance -= bo[static_cast<std::size_t>(i)] * x[dual.mu + i];
        g[rows.clearance] = clearance;
        g[rows.stationarity_x] = c * qx + s * qy;
        g[rows.stationarity_y] = -s * qx + c * qy;
        for (int i = 0; i < 4; ++i) {
          g[rows.stationarity_x] += ao[static_cast<std::size_t>(i)][0] * x[dual.mu + i];
          g[rows.stationarity_y] += ao[static_cast<std::size_t>(i)][1] * x[dual.mu + i];
        }
        g[rows.norm] = qx * qx + qy * qy;
      }
    }
    return true;
  }

  bool eval_jac_g(Ipopt::Index, const Ipopt::Number* x, bool,
                  Ipopt::Index, Ipopt::Index,
                  Ipopt::Index* rows, Ipopt::Index* columns,
                  Ipopt::Number* values) override {
    appendJacobian(x, nullptr, nullptr, values, rows, columns);
    return true;
  }

  bool eval_h(Ipopt::Index, const Ipopt::Number*, bool, Ipopt::Number,
              Ipopt::Index, const Ipopt::Number*, bool, Ipopt::Index,
              Ipopt::Index*, Ipopt::Index*, Ipopt::Number*) override {
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn status, Ipopt::Index n,
                         const Ipopt::Number* x, const Ipopt::Number*,
                         const Ipopt::Number*, Ipopt::Index,
                         const Ipopt::Number*, const Ipopt::Number*,
                         Ipopt::Number objective,
                         const Ipopt::IpoptData*,
                         Ipopt::IpoptCalculatedQuantities*) override {
    solver_return_ = static_cast<int>(status);
    objective_ = objective;
    solution_.assign(x, x + n);
  }

  const std::vector<double>& solution() const { return solution_; }
  double objective() const { return objective_; }
  int solverReturn() const { return solver_return_; }

 private:
  void makeStartingPoint(const std::vector<double>* warm) {
    if (warm && warm->size() == starting_point_.size()) {
      starting_point_ = *warm;
      for (int step = 0; step < horizon_; ++step) {
        const int source_state = std::min(step + 1, horizon_);
        const int source_control = std::min(step + 1, horizon_ - 1);
        for (int c = 0; c < 3; ++c) {
          starting_point_[xi(step, c)] = (*warm)[xi(source_state, c)];
          starting_point_[xai(step, c)] = (*warm)[xai(source_state, c)];
        }
        for (int c = 0; c < 2; ++c) {
          starting_point_[ui(step, c)] = (*warm)[ui(source_control, c)];
          starting_point_[uai(step, c)] = (*warm)[uai(source_control, c)];
        }
        const int source_dual_stage = std::min(step + 1, horizon_ - 1);
        for (std::size_t obstacle = 0; obstacle < obstacles_.size(); ++obstacle) {
          const auto& destination = dual_[static_cast<std::size_t>(step)][obstacle];
          const auto& source = dual_[static_cast<std::size_t>(source_dual_stage)][obstacle];
          for (int i = 0; i < destination.count; ++i)
            starting_point_[destination.nu + i] = (*warm)[source.nu + i];
          for (int i = 0; i < 4; ++i)
            starting_point_[destination.mu + i] = (*warm)[source.mu + i];
        }
      }
      for (int c = 0; c < 3; ++c) {
        starting_point_[xi(horizon_, c)] = (*warm)[xi(horizon_, c)];
        starting_point_[xai(horizon_, c)] = (*warm)[xai(horizon_, c)];
      }
    } else {
      Pose2d actual = current_;
      Pose2d artificial = artificial_initial_;
      for (int step = 0; step <= horizon_; ++step) {
        starting_point_[xi(step, 0)] = actual.x;
        starting_point_[xi(step, 1)] = actual.y;
        starting_point_[xi(step, 2)] = actual.theta;
        starting_point_[xai(step, 0)] = artificial.x;
        starting_point_[xai(step, 1)] = artificial.y;
        starting_point_[xai(step, 2)] = artificial.theta;
        if (step == horizon_) break;
        const double v = std::clamp(reference_[step].linear_velocity,
                                    -config_.max_linear_velocity, config_.max_linear_velocity);
        const double w = std::clamp(reference_[step].angular_velocity,
                                    -config_.max_angular_velocity, config_.max_angular_velocity);
        starting_point_[ui(step, 0)] = v;
        starting_point_[ui(step, 1)] = w;
        starting_point_[uai(step, 0)] = v;
        starting_point_[uai(step, 1)] = w;
        actual = ArtificialReferenceNmpc::propagate(actual, {v, w, 0.0}, config_.sampling_period);
        artificial = ArtificialReferenceNmpc::propagate(artificial, {v, w, 0.0}, config_.sampling_period);
      }
    }
    starting_point_[xi(0, 0)] = current_.x;
    starting_point_[xi(0, 1)] = current_.y;
    starting_point_[xi(0, 2)] = current_.theta;
    starting_point_[xai(0, 0)] = artificial_initial_.x;
    starting_point_[xai(0, 1)] = artificial_initial_.y;
    starting_point_[xai(0, 2)] = artificial_initial_.theta;
  }

  void evaluateDynamics(const double* x, bool artificial, double* g) const {
    const int base_row = artificial ? artificial_dynamics_row_ : actual_dynamics_row_;
    for (int step = 0; step < horizon_; ++step) {
      const auto state_index = [&](int knot, int component) {
        return artificial ? xai(knot, component) : xi(knot, component);
      };
      const auto control_index = [&](int knot, int component) {
        return artificial ? uai(knot, component) : ui(knot, component);
      };
      const double theta = x[state_index(step, 2)];
      const double v = x[control_index(step, 0)];
      const double w = x[control_index(step, 1)];
      const MotionTerms terms = IntegratorTerms(theta, w, config_.sampling_period);
      g[base_row + 3 * step] = x[state_index(step + 1, 0)]
          - x[state_index(step, 0)] - v * terms.gx;
      g[base_row + 3 * step + 1] = x[state_index(step + 1, 1)]
          - x[state_index(step, 1)] - v * terms.gy;
      g[base_row + 3 * step + 2] = x[state_index(step + 1, 2)]
          - theta - config_.sampling_period * w;
    }
  }

  void appendJacobian(const double* x,
                      std::vector<Ipopt::Index>* row_vector,
                      std::vector<Ipopt::Index>* column_vector,
                      double* values,
                      Ipopt::Index* row_array = nullptr,
                      Ipopt::Index* column_array = nullptr) const {
    std::size_t cursor = 0;
    auto add = [&](int row, int column, double value) {
      if (row_vector) { row_vector->push_back(row); column_vector->push_back(column); }
      if (row_array) { row_array[cursor] = row; column_array[cursor] = column; }
      if (values) values[cursor] = value;
      ++cursor;
    };
    const auto append_dynamics = [&](bool artificial) {
      const int base = artificial ? artificial_dynamics_row_ : actual_dynamics_row_;
      for (int step = 0; step < horizon_; ++step) {
        const auto state = [&](int knot, int component) {
          return artificial ? xai(knot, component) : xi(knot, component);
        };
        const auto control = [&](int knot, int component) {
          return artificial ? uai(knot, component) : ui(knot, component);
        };
        const double theta = x ? x[state(step, 2)] : 0.0;
        const double v = x ? x[control(step, 0)] : 0.0;
        const double w = x ? x[control(step, 1)] : 0.0;
        const MotionTerms terms = IntegratorTerms(theta, w, config_.sampling_period);
        add(base + 3 * step, state(step + 1, 0), 1.0);
        add(base + 3 * step, state(step, 0), -1.0);
        add(base + 3 * step, state(step, 2), -v * terms.gx_theta);
        add(base + 3 * step, control(step, 0), -terms.gx);
        add(base + 3 * step, control(step, 1), -v * terms.gx_omega);
        add(base + 3 * step + 1, state(step + 1, 1), 1.0);
        add(base + 3 * step + 1, state(step, 1), -1.0);
        add(base + 3 * step + 1, state(step, 2), -v * terms.gy_theta);
        add(base + 3 * step + 1, control(step, 0), -terms.gy);
        add(base + 3 * step + 1, control(step, 1), -v * terms.gy_omega);
        add(base + 3 * step + 2, state(step + 1, 2), 1.0);
        add(base + 3 * step + 2, state(step, 2), -1.0);
        add(base + 3 * step + 2, control(step, 1), -config_.sampling_period);
      }
    };
    append_dynamics(false);
    append_dynamics(true);

    const std::array<std::array<double, 2>, 4> ao{{
        {{1.0, 0.0}}, {{-1.0, 0.0}}, {{0.0, 1.0}}, {{0.0, -1.0}}}};
    const std::array<double, 4> bo{{
        vehicle_.wheelbase + vehicle_.front_overhang,
        vehicle_.rear_overhang, 0.5 * vehicle_.width, 0.5 * vehicle_.width}};
    for (int stage = 0; stage < horizon_; ++stage) {
      const int state_step = stage + 1;
      const double px = x ? x[xi(state_step, 0)] : 0.0;
      const double py = x ? x[xi(state_step, 1)] : 0.0;
      const double theta = x ? x[xi(state_step, 2)] : 0.0;
      const double c = std::cos(theta), s = std::sin(theta);
      for (std::size_t obstacle_index = 0; obstacle_index < obstacles_.size(); ++obstacle_index) {
        const auto& obstacle = obstacles_[obstacle_index];
        const auto& dual = dual_[static_cast<std::size_t>(stage)][obstacle_index];
        const auto& rows = collision_rows_[static_cast<std::size_t>(stage)][obstacle_index];
        double qx = 0.0, qy = 0.0;
        if (x) for (int i = 0; i < dual.count; ++i) {
          qx += obstacle.a[static_cast<std::size_t>(i)][0] * x[dual.nu + i];
          qy += obstacle.a[static_cast<std::size_t>(i)][1] * x[dual.nu + i];
        }
        add(rows.clearance, xi(state_step, 0), qx);
        add(rows.clearance, xi(state_step, 1), qy);
        for (int i = 0; i < dual.count; ++i) {
          add(rows.clearance, dual.nu + i,
              obstacle.a[static_cast<std::size_t>(i)][0] * px
            + obstacle.a[static_cast<std::size_t>(i)][1] * py
            - obstacle.b[static_cast<std::size_t>(i)]);
        }
        for (int i = 0; i < 4; ++i) add(rows.clearance, dual.mu + i, -bo[static_cast<std::size_t>(i)]);

        add(rows.stationarity_x, xi(state_step, 2), -s * qx + c * qy);
        add(rows.stationarity_y, xi(state_step, 2), -c * qx - s * qy);
        for (int i = 0; i < dual.count; ++i) {
          const double ax = obstacle.a[static_cast<std::size_t>(i)][0];
          const double ay = obstacle.a[static_cast<std::size_t>(i)][1];
          add(rows.stationarity_x, dual.nu + i, c * ax + s * ay);
          add(rows.stationarity_y, dual.nu + i, -s * ax + c * ay);
        }
        for (int i = 0; i < 4; ++i) {
          add(rows.stationarity_x, dual.mu + i, ao[static_cast<std::size_t>(i)][0]);
          add(rows.stationarity_y, dual.mu + i, ao[static_cast<std::size_t>(i)][1]);
        }
        for (int i = 0; i < dual.count; ++i) {
          const double derivative = 2.0 * (qx * obstacle.a[static_cast<std::size_t>(i)][0]
                                              + qy * obstacle.a[static_cast<std::size_t>(i)][1]);
          add(rows.norm, dual.nu + i, derivative);
        }
      }
    }
  }

  Pose2d current_;
  Pose2d artificial_initial_;
  std::vector<NmpcReference> reference_;
  const std::vector<HalfspacePolygon>& obstacles_;
  VehicleParameters vehicle_;
  ArtificialReferenceNmpcConfig config_;
  int horizon_ = 0, n_ = 0, m_ = 0;
  int x_offset_ = 0, u_offset_ = 0, xa_offset_ = 0, ua_offset_ = 0;
  int actual_dynamics_row_ = 0, artificial_dynamics_row_ = 0;
  std::vector<std::vector<DualIndex>> dual_;
  std::vector<std::vector<CollisionRows>> collision_rows_;
  std::vector<double> starting_point_;
  std::vector<double> solution_;
  double objective_ = kInfinity;
  int solver_return_ = -1;
};

}  // namespace

struct ArtificialReferenceNmpc::WarmStart {
  bool valid = false;
  std::vector<double> decision;
  Pose2d next_artificial;
};

ArtificialReferenceNmpc::ArtificialReferenceNmpc(
    std::vector<ConvexObstacle> obstacles, VehicleParameters vehicle,
    ArtificialReferenceNmpcConfig config)
    : obstacles_(std::move(obstacles)), vehicle_(vehicle), config_(config),
      warm_start_(std::make_unique<WarmStart>()) {
  if (config_.prediction_horizon < 2) throw std::invalid_argument("prediction horizon must be at least two");
  if (config_.sampling_period <= 0.0) throw std::invalid_argument("sampling period must be positive");
  for (auto& obstacle : obstacles_) obstacle.vertices = ConvexHull(std::move(obstacle.vertices));
}

ArtificialReferenceNmpc::~ArtificialReferenceNmpc() = default;
ArtificialReferenceNmpc::ArtificialReferenceNmpc(ArtificialReferenceNmpc&&) noexcept = default;
ArtificialReferenceNmpc& ArtificialReferenceNmpc::operator=(ArtificialReferenceNmpc&&) noexcept = default;

void ArtificialReferenceNmpc::reset() { *warm_start_ = WarmStart{}; }

Pose2d ArtificialReferenceNmpc::propagate(const Pose2d& state,
                                          const NmpcControl& control,
                                          double sampling_period) {
  const MotionTerms terms = IntegratorTerms(state.theta, control.angular_velocity,
                                             sampling_period);
  return {state.x + control.linear_velocity * terms.gx,
          state.y + control.linear_velocity * terms.gy,
          state.theta + sampling_period * control.angular_velocity};
}

double ArtificialReferenceNmpc::vehicleClearance(const Pose2d& state) const {
  if (obstacles_.empty()) return kInfinity;
  const auto vehicle_polygon = VehiclePolygon(state, vehicle_);
  double clearance = kInfinity;
  for (const auto& obstacle : obstacles_)
    clearance = std::min(clearance, PolygonDistance(vehicle_polygon, obstacle.vertices));
  return clearance;
}

NmpcSolution ArtificialReferenceNmpc::solve(
    const Pose2d& current_state,
    const std::vector<NmpcReference>& supplied_reference) {
  NmpcSolution output;
  if (supplied_reference.empty()) {
    output.message = "reference horizon is empty";
    return output;
  }
  std::vector<NmpcReference> reference = supplied_reference;
  reference.resize(static_cast<std::size_t>(config_.prediction_horizon + 1), reference.back());
  reference.resize(static_cast<std::size_t>(config_.prediction_horizon + 1));
  reference[0].pose.theta = current_state.theta
      + NormalizeAngle(reference[0].pose.theta - current_state.theta);
  for (std::size_t i = 1; i < reference.size(); ++i)
    reference[i].pose.theta = reference[i - 1].pose.theta
        + NormalizeAngle(reference[i].pose.theta - reference[i - 1].pose.theta);

  std::vector<HalfspacePolygon> halfspaces;
  halfspaces.reserve(obstacles_.size());
  for (const auto& obstacle : obstacles_) halfspaces.push_back(MakeHalfspace(obstacle));

  const bool had_warm_start = warm_start_->valid;
  Pose2d artificial_initial = warm_start_->valid
      ? warm_start_->next_artificial : reference.front().pose;
  artificial_initial.theta = current_state.theta
      + NormalizeAngle(artificial_initial.theta - current_state.theta);
  const std::vector<double>* warm = warm_start_->valid ? &warm_start_->decision : nullptr;
  Ipopt::SmartPtr<ArtificialReferenceNlp> problem = new ArtificialReferenceNlp(
      current_state, artificial_initial, reference, halfspaces, vehicle_, config_, warm);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> application = IpoptApplicationFactory();
  application->Options()->SetIntegerValue("print_level", config_.print_level);
  application->Options()->SetStringValue("sb", "yes");
  application->Options()->SetStringValue("hessian_approximation", "limited-memory");
  application->Options()->SetStringValue("mu_strategy", "adaptive");
  application->Options()->SetNumericValue("tol", config_.tolerance);
  application->Options()->SetNumericValue("acceptable_tol", 1.0e-4);
  application->Options()->SetIntegerValue("acceptable_iter", 3);
  application->Options()->SetIntegerValue("max_iter", config_.max_iterations);
  if (config_.derivative_test) {
    application->Options()->SetStringValue("derivative_test", "first-order");
    // IPOPT's checker is forward-difference based; a 2e-2 relative tolerance
    // avoids false positives for derivatives whose absolute magnitude is near
    // machine precision while still catching sign/indexing mistakes.
    application->Options()->SetNumericValue("derivative_test_tol", 2.0e-2);
  }
  if (application->Initialize() != Ipopt::Solve_Succeeded) {
    output.message = "IPOPT initialization failed";
    return output;
  }
  const auto begin = std::chrono::steady_clock::now();
  const auto status = application->OptimizeTNLP(problem);
  output.solve_time_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
  output.solver_status = static_cast<int>(status);
  output.objective = problem->objective();
  if (Ipopt::IsValid(application->Statistics()))
    output.iterations = application->Statistics()->IterationCount();
  output.success = status == Ipopt::Solve_Succeeded
      || status == Ipopt::Solved_To_Acceptable_Level;
  if (!output.success || problem->solution().empty()) {
    if (had_warm_start) {
      warm_start_->valid = false;
      return solve(current_state, supplied_reference);
    }
    output.message = "IPOPT did not find a feasible NMPC solution";
    warm_start_->valid = false;
    return output;
  }

  const auto& decision = problem->solution();
  const int n = config_.prediction_horizon;
  output.control.linear_velocity = decision[problem->ui(0, 0)];
  output.control.angular_velocity = decision[problem->ui(0, 1)];
  if (std::abs(output.control.linear_velocity) > 0.02) {
    output.control.steering_angle = std::atan(
        vehicle_.wheelbase * output.control.angular_velocity / output.control.linear_velocity);
  }
  for (int step = 0; step <= n; ++step) {
    const Pose2d actual{decision[problem->xi(step, 0)], decision[problem->xi(step, 1)],
                        decision[problem->xi(step, 2)]};
    const Pose2d artificial{decision[problem->xai(step, 0)], decision[problem->xai(step, 1)],
                            decision[problem->xai(step, 2)]};
    output.predicted_states.push_back(actual);
    output.artificial_references.push_back(artificial);
    output.minimum_predicted_clearance = std::min(output.minimum_predicted_clearance,
                                                   vehicleClearance(actual));
  }
  warm_start_->valid = true;
  warm_start_->decision = decision;
  warm_start_->next_artificial = output.artificial_references[1];
  output.message = "artificial-reference terminal-free NMPC solved";
  return output;
}

}  // namespace planning_control
