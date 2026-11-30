#include "planning_control/trajectory_optimizer.hpp"

#include <adolc/adolc.h>
#include <coin/IpIpoptApplication.hpp>
#include <coin/IpSolveStatistics.hpp>
#include <coin/IpTNLP.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace planning_control {
namespace {

constexpr int kVariablesPerKnot = 11;
enum Variable { kX, kY, kTheta, kV, kPhi, kA, kOmega, kXf, kYf, kXr, kYr };

enum class RectangleSide { kFront, kRear, kLeft, kRight };

struct RectangleHalfspace {
  int knot = 0;
  double obstacle_x = 0.0;
  double obstacle_y = 0.0;
  RectangleSide side = RectangleSide::kFront;
};

struct HybridCorridorResult {
  std::vector<CorridorPair> corridors;
  std::vector<RectangleHalfspace> halfspaces;
  std::size_t exact_knots = 0;
};

int Index(int knot, int variable) { return 1 + knot * kVariablesPerKnot + variable; }

double Lerp(double a, double b, double ratio) { return a + ratio * (b - a); }

double ContinuousHeading(double reference, double heading) {
  return reference + NormalizeAngle(heading - reference);
}

AxisAlignedBox GenerateLocalBox(const OccupancyGrid& map, double x, double y,
                                double dilation_radius, double step,
                                double limit) {
  AxisAlignedBox approved{x, x, y, y};
  std::array<double, 4> grown{0.0, 0.0, 0.0, 0.0};
  std::array<bool, 4> active{true, true, true, true};
  // Algorithm 1 order: pi/2, pi, 3pi/2, 0 (up, left, down, right).
  while (active[0] || active[1] || active[2] || active[3]) {
    for (int direction = 0; direction < 4; ++direction) {
      if (!active[direction]) continue;
      const double increment = std::min(step, limit - grown[direction]);
      if (increment <= 1e-12) { active[direction] = false; continue; }
      AxisAlignedBox trial = approved;
      if (direction == 0) trial.ymax += increment;
      if (direction == 1) trial.xmin -= increment;
      if (direction == 2) trial.ymin -= increment;
      if (direction == 3) trial.xmax += increment;
      if (map.inflatedBoxCollision(trial, dilation_radius)) {
        active[direction] = false;
      } else {
        approved = trial;
        grown[direction] += increment;
        if (grown[direction] + 1e-12 >= limit) active[direction] = false;
      }
    }
  }
  return approved;
}

double RectanglePointClearance(const Pose2d& pose,
                               const VehicleParameters& vehicle,
                               double obstacle_x, double obstacle_y) {
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const double dx = obstacle_x - pose.x, dy = obstacle_y - pose.y;
  const double longitudinal = dx * c + dy * s;
  const double lateral = -dx * s + dy * c;
  const double outside_x = std::max({-vehicle.rear_overhang - longitudinal,
                                     0.0,
                                     longitudinal - vehicle.wheelbase -
                                         vehicle.front_overhang});
  const double outside_y = std::max(0.0, std::abs(lateral) - vehicle.width * 0.5);
  return std::hypot(outside_x, outside_y);
}

double RectangleClearance(const OccupancyGrid& map, const Pose2d& pose,
                          const VehicleParameters& vehicle,
                          double search_range) {
  const double radius = std::hypot(
      std::max(vehicle.rear_overhang,
               vehicle.wheelbase + vehicle.front_overhang),
      vehicle.width * 0.5) + search_range;
  int ix0 = 0, iy0 = 0, ix1 = 0, iy1 = 0;
  map.worldToGrid(pose.x - radius, pose.y - radius, &ix0, &iy0);
  map.worldToGrid(pose.x + radius, pose.y + radius, &ix1, &iy1);
  ix0 = std::max(0, ix0); iy0 = std::max(0, iy0);
  ix1 = std::min(static_cast<int>(map.width()) - 1, ix1);
  iy1 = std::min(static_cast<int>(map.height()) - 1, iy1);
  double clearance = kInfinity;
  for (int iy = iy0; iy <= iy1; ++iy) {
    for (int ix = ix0; ix <= ix1; ++ix) {
      if (!map.occupied(ix, iy)) continue;
      const auto p = map.gridCenter(ix, iy);
      clearance = std::min(clearance,
                           RectanglePointClearance(pose, vehicle, p.x, p.y));
    }
  }
  return clearance;
}

std::vector<RectangleHalfspace> BuildRectangleHalfspaces(
    const OccupancyGrid& map, const Pose2d& pose,
    const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
    int knot) {
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const double radius = std::hypot(
      std::max(vehicle.rear_overhang,
               vehicle.wheelbase + vehicle.front_overhang),
      vehicle.width * 0.5) + config.exact_constraint_range;
  int ix0 = 0, iy0 = 0, ix1 = 0, iy1 = 0;
  map.worldToGrid(pose.x - radius, pose.y - radius, &ix0, &iy0);
  map.worldToGrid(pose.x + radius, pose.y + radius, &ix1, &iy1);
  ix0 = std::max(0, ix0); iy0 = std::max(0, iy0);
  ix1 = std::min(static_cast<int>(map.width()) - 1, ix1);
  iy1 = std::min(static_cast<int>(map.height()) - 1, iy1);

  std::vector<RectangleHalfspace> constraints;
  for (int iy = iy0; iy <= iy1; ++iy) {
    for (int ix = ix0; ix <= ix1; ++ix) {
      if (!map.occupied(ix, iy)) continue;
      const auto obstacle = map.gridCenter(ix, iy);
      const double dx = obstacle.x - pose.x, dy = obstacle.y - pose.y;
      const double longitudinal = dx * c + dy * s;
      const double lateral = -dx * s + dy * c;
      const std::array<double, 4> separation{
          longitudinal - vehicle.wheelbase - vehicle.front_overhang,
          -longitudinal - vehicle.rear_overhang,
          lateral - vehicle.width * 0.5,
          -lateral - vehicle.width * 0.5};
      const auto best = std::max_element(separation.begin(), separation.end());
      if (*best < -1e-9) {
        throw std::runtime_error(
            "reference rectangle intersects an occupied grid point");
      }
      if (*best > config.exact_constraint_range) continue;
      constraints.push_back({knot, obstacle.x, obstacle.y,
          static_cast<RectangleSide>(std::distance(separation.begin(), best))});
    }
  }
  return constraints;
}

HybridCorridorResult BuildHybridCorridors(
    const OccupancyGrid& map, const VehicleParameters& vehicle,
    const TrajectoryOptimizerConfig& config, const Trajectory& reference,
    const std::vector<bool>* forced_exact = nullptr) {
  if (reference.size() != static_cast<std::size_t>(config.finite_elements + 1)) {
    throw std::invalid_argument("reference must contain N_FE + 1 knots");
  }
  HybridCorridorResult result;
  result.corridors.reserve(static_cast<std::size_t>(config.finite_elements));
  const double disc_radius = vehicle.disc_radius();
  for (int k = 1; k <= config.finite_elements; ++k) {
    const auto& q = reference[static_cast<std::size_t>(k)];
    const Pose2d pose = q.pose();
    const double c = std::cos(q.theta), s = std::sin(q.theta);
    const double xr = q.x + vehicle.rear_disc_offset() * c;
    const double yr = q.y + vehicle.rear_disc_offset() * s;
    const double xf = q.x + vehicle.front_disc_offset() * c;
    const double yf = q.y + vehicle.front_disc_offset() * s;
    const bool disc_collision = map.vehicleCollision(pose, vehicle);
    const bool rectangle_collision = map.vehicleRectangleCollision(pose, vehicle);
    if (rectangle_collision) {
      throw std::runtime_error("reference rectangle lies in the obstacle map");
    }
    const double rectangle_clearance = RectangleClearance(
        map, pose, vehicle, config.exact_geometry_clearance);
    const bool forced = forced_exact &&
        static_cast<std::size_t>(k) < forced_exact->size() &&
        (*forced_exact)[static_cast<std::size_t>(k)];
    const bool exact = config.use_hybrid_geometry &&
        (forced || disc_collision ||
         rectangle_clearance < config.exact_geometry_clearance ||
         k == config.finite_elements);

    CorridorPair pair;
    pair.exact_geometry = exact;
    pair.exact_reference = pose;
    if (exact) {
      pair.rear = {xr, xr, yr, yr};
      pair.front = {xf, xf, yf, yf};
      auto halfspaces = BuildRectangleHalfspaces(map, pose, vehicle, config, k);
      result.halfspaces.insert(result.halfspaces.end(),
                               halfspaces.begin(), halfspaces.end());
      ++result.exact_knots;
    } else {
      pair.rear = GenerateLocalBox(map, xr, yr, disc_radius,
                                   config.corridor_step, config.corridor_limit);
      pair.front = GenerateLocalBox(map, xf, yf, disc_radius,
                                    config.corridor_step, config.corridor_limit);
      if (!pair.rear.valid() || !pair.front.valid() ||
          map.inflatedBoxCollision(pair.rear, disc_radius) ||
          map.inflatedBoxCollision(pair.front, disc_radius)) {
        throw std::runtime_error("corridor seed lies in the dilated obstacle map");
      }
    }
    result.corridors.push_back(pair);
  }
  return result;
}

class PaperBoxNlp final : public Ipopt::TNLP {
 public:
  PaperBoxNlp(const VehicleParameters& vehicle,
              const TrajectoryOptimizerConfig& config,
              const TrajectoryPoint& start, const TrajectoryPoint& goal,
              const std::vector<CorridorPair>& corridors,
              const std::vector<RectangleHalfspace>& halfspaces,
              const Trajectory& guess, double guess_time,
              double map_xmin, double map_xmax,
              double map_ymin, double map_ymax)
      : vehicle_(vehicle), config_(config), start_(start), goal_(goal),
        corridors_(corridors), halfspaces_(halfspaces), guess_(guess),
        guess_time_(guess_time),
        map_xmin_(map_xmin), map_xmax_(map_xmax),
        map_ymin_(map_ymin), map_ymax_(map_ymax) {
    knots_ = static_cast<int>(guess_.size());
    n_ = 1 + knots_ * kVariablesPerKnot;
    solution_.resize(static_cast<std::size_t>(n_));
    tape_tag_ = next_tag_.fetch_add(1);
  }

  ~PaperBoxNlp() override {
    // A benchmark process creates one ADOL-C tape for every outer iteration.
    // ADOL-C keeps completed tapes and their Taylor buffers in its global tape
    // cache unless they are explicitly removed; a long batch would therefore
    // exhaust maxNumberTaylorBuffers even though each IPOPT problem is done.
    if (tape_created_) removeTape(static_cast<short>(tape_tag_), ADOLC_REMOVE_COMPLETELY);
  }

  bool get_nlp_info(Ipopt::Index& n, Ipopt::Index& m, Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag, IndexStyleEnum& index_style) override {
    n = n_; m = static_cast<Ipopt::Index>(halfspaces_.size());
    nnz_jac_g = 3 * m; nnz_h_lag = 0; index_style = C_STYLE;
    std::vector<double> x0(static_cast<std::size_t>(n_));
    get_starting_point(n_, true, x0.data(), false, nullptr, nullptr, 0, false, nullptr);
    std::vector<adouble> ax(static_cast<std::size_t>(n_));
    trace_on(tape_tag_);
    for (int i = 0; i < n_; ++i) ax[static_cast<std::size_t>(i)] <<= x0[static_cast<std::size_t>(i)];
    adouble objective = objectiveFunction(ax.data());
    double dummy = 0.0;
    objective >>= dummy;
    trace_off();
    tape_created_ = true;
    return true;
  }

  bool get_bounds_info(Ipopt::Index, Ipopt::Number* lower, Ipopt::Number* upper,
                       Ipopt::Index m, Ipopt::Number* g_lower,
                       Ipopt::Number* g_upper) override {
    lower[0] = 0.1; upper[0] = kInfinity;
    for (int k = 0; k < knots_; ++k) {
      lower[Index(k, kX)] = map_xmin_; upper[Index(k, kX)] = map_xmax_;
      lower[Index(k, kY)] = map_ymin_; upper[Index(k, kY)] = map_ymax_;
      lower[Index(k, kTheta)] = -kInfinity; upper[Index(k, kTheta)] = kInfinity;
      lower[Index(k, kV)] = -vehicle_.max_velocity; upper[Index(k, kV)] = vehicle_.max_velocity;
      lower[Index(k, kPhi)] = -vehicle_.max_steering; upper[Index(k, kPhi)] = vehicle_.max_steering;
      lower[Index(k, kA)] = -vehicle_.max_acceleration; upper[Index(k, kA)] = vehicle_.max_acceleration;
      lower[Index(k, kOmega)] = -vehicle_.max_steering_rate; upper[Index(k, kOmega)] = vehicle_.max_steering_rate;
      for (int v : {kXf, kXr}) { lower[Index(k, v)] = map_xmin_; upper[Index(k, v)] = map_xmax_; }
      for (int v : {kYf, kYr}) { lower[Index(k, v)] = map_ymin_; upper[Index(k, v)] = map_ymax_; }
      if (k > 0 && !corridors_[static_cast<std::size_t>(k - 1)].exact_geometry) {
        const auto& box = corridors_[static_cast<std::size_t>(k - 1)];
        lower[Index(k, kXf)] = box.front.xmin; upper[Index(k, kXf)] = box.front.xmax;
        lower[Index(k, kYf)] = box.front.ymin; upper[Index(k, kYf)] = box.front.ymax;
        lower[Index(k, kXr)] = box.rear.xmin;  upper[Index(k, kXr)] = box.rear.xmax;
        lower[Index(k, kYr)] = box.rear.ymin;  upper[Index(k, kYr)] = box.rear.ymax;
      } else if (k > 0) {
        const auto& reference =
            corridors_[static_cast<std::size_t>(k - 1)].exact_reference;
        lower[Index(k, kX)] = std::max(
            lower[Index(k, kX)],
            reference.x - config_.exact_position_trust_region);
        upper[Index(k, kX)] = std::min(
            upper[Index(k, kX)],
            reference.x + config_.exact_position_trust_region);
        lower[Index(k, kY)] = std::max(
            lower[Index(k, kY)],
            reference.y - config_.exact_position_trust_region);
        upper[Index(k, kY)] = std::min(
            upper[Index(k, kY)],
            reference.y + config_.exact_position_trust_region);
        lower[Index(k, kTheta)] =
            reference.theta - config_.exact_heading_trust_region;
        upper[Index(k, kTheta)] =
            reference.theta + config_.exact_heading_trust_region;
      }
    }
    fixKnot(0, start_, true, lower, upper);
    fixKnot(knots_ - 1, goal_, false, lower, upper);
    for (Ipopt::Index i = 0; i < m; ++i) {
      g_lower[i] = config_.exact_constraint_margin;
      g_upper[i] = kInfinity;
    }
    return true;
  }

  bool get_starting_point(Ipopt::Index, bool init_x, Ipopt::Number* x,
                          bool init_z, Ipopt::Number*, Ipopt::Number*,
                          Ipopt::Index, bool init_lambda, Ipopt::Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    x[0] = guess_time_;
    for (int k = 0; k < knots_; ++k) {
      const auto& q = guess_[static_cast<std::size_t>(k)];
      x[Index(k, kX)] = q.x; x[Index(k, kY)] = q.y; x[Index(k, kTheta)] = q.theta;
      x[Index(k, kV)] = q.v; x[Index(k, kPhi)] = q.phi;
      x[Index(k, kA)] = q.a; x[Index(k, kOmega)] = q.omega;
      const double c = std::cos(q.theta), s = std::sin(q.theta);
      x[Index(k, kXf)] = q.x + vehicle_.front_disc_offset() * c;
      x[Index(k, kYf)] = q.y + vehicle_.front_disc_offset() * s;
      x[Index(k, kXr)] = q.x + vehicle_.rear_disc_offset() * c;
      x[Index(k, kYr)] = q.y + vehicle_.rear_disc_offset() * s;
      if (k > 0 && !corridors_[static_cast<std::size_t>(k - 1)].exact_geometry) {
        const auto& b = corridors_[static_cast<std::size_t>(k - 1)];
        x[Index(k, kXf)] = std::clamp(x[Index(k, kXf)], b.front.xmin, b.front.xmax);
        x[Index(k, kYf)] = std::clamp(x[Index(k, kYf)], b.front.ymin, b.front.ymax);
        x[Index(k, kXr)] = std::clamp(x[Index(k, kXr)], b.rear.xmin, b.rear.xmax);
        x[Index(k, kYr)] = std::clamp(x[Index(k, kYr)], b.rear.ymin, b.rear.ymax);
      }
    }
    return true;
  }

  bool eval_f(Ipopt::Index, const Ipopt::Number* x, bool,
              Ipopt::Number& value) override {
    value = objectiveFunction(x);
    return std::isfinite(value);
  }

  bool eval_grad_f(Ipopt::Index n, const Ipopt::Number* x, bool,
                   Ipopt::Number* gradient_values) override {
    // ADOL-C returns the highest Taylor degree on success (normally 3), not
    // a conventional zero success code.
    gradient(tape_tag_, n, x, gradient_values);
    return std::all_of(gradient_values, gradient_values + n,
                       [](double value) { return std::isfinite(value); });
  }

  bool eval_g(Ipopt::Index, const Ipopt::Number* x, bool,
              Ipopt::Index m, Ipopt::Number* values) override {
    for (Ipopt::Index i = 0; i < m; ++i) {
      values[i] = halfspaceValue(halfspaces_[static_cast<std::size_t>(i)], x);
    }
    return true;
  }
  bool eval_jac_g(Ipopt::Index, const Ipopt::Number* x, bool, Ipopt::Index m,
                  Ipopt::Index, Ipopt::Index* rows, Ipopt::Index* columns,
                  Ipopt::Number* values) override {
    for (Ipopt::Index i = 0; i < m; ++i) {
      const auto& h = halfspaces_[static_cast<std::size_t>(i)];
      const Ipopt::Index offset = 3 * i;
      if (!values) {
        rows[offset] = i; columns[offset] = Index(h.knot, kX);
        rows[offset + 1] = i; columns[offset + 1] = Index(h.knot, kY);
        rows[offset + 2] = i; columns[offset + 2] = Index(h.knot, kTheta);
        continue;
      }
      const double theta = x[Index(h.knot, kTheta)];
      const double c = std::cos(theta), s = std::sin(theta);
      const double dx = h.obstacle_x - x[Index(h.knot, kX)];
      const double dy = h.obstacle_y - x[Index(h.knot, kY)];
      if (h.side == RectangleSide::kFront) {
        values[offset] = -c; values[offset + 1] = -s;
        values[offset + 2] = -dx * s + dy * c;
      } else if (h.side == RectangleSide::kRear) {
        values[offset] = c; values[offset + 1] = s;
        values[offset + 2] = dx * s - dy * c;
      } else if (h.side == RectangleSide::kLeft) {
        values[offset] = s; values[offset + 1] = -c;
        values[offset + 2] = -dx * c - dy * s;
      } else {
        values[offset] = -s; values[offset + 1] = c;
        values[offset + 2] = dx * c + dy * s;
      }
    }
    return true;
  }
  bool eval_h(Ipopt::Index, const Ipopt::Number*, bool, Ipopt::Number,
              Ipopt::Index, const Ipopt::Number*, bool, Ipopt::Index,
              Ipopt::Index*, Ipopt::Index*, Ipopt::Number*) override {
    return false;  // IPOPT is configured for limited-memory BFGS.
  }

  void finalize_solution(Ipopt::SolverReturn status, Ipopt::Index n,
                         const Ipopt::Number* x, const Ipopt::Number*,
                         const Ipopt::Number*, Ipopt::Index,
                         const Ipopt::Number*, const Ipopt::Number*,
                         Ipopt::Number objective_value,
                         const Ipopt::IpoptData*,
                         Ipopt::IpoptCalculatedQuantities*) override {
    status_ = static_cast<int>(status);
    objective_ = objective_value;
    std::copy(x, x + n, solution_.begin());
  }

  double infeasibility() const { return infeasibilityFunction(solution_.data()); }
  double objective() const { return objective_; }
  int status() const { return status_; }
  double finalTime() const { return solution_.empty() ? 0.0 : solution_[0]; }

  Trajectory trajectory() const {
    Trajectory out(static_cast<std::size_t>(knots_));
    const double dt = finalTime() / (knots_ - 1);
    for (int k = 0; k < knots_; ++k) {
      auto& q = out[static_cast<std::size_t>(k)];
      q.x = solution_[Index(k, kX)]; q.y = solution_[Index(k, kY)];
      q.theta = solution_[Index(k, kTheta)]; q.v = solution_[Index(k, kV)];
      q.phi = solution_[Index(k, kPhi)]; q.a = solution_[Index(k, kA)];
      q.omega = solution_[Index(k, kOmega)]; q.t = k * dt;
    }
    return out;
  }

 private:
  double halfspaceValue(const RectangleHalfspace& h, const double* x) const {
    const double theta = x[Index(h.knot, kTheta)];
    const double c = std::cos(theta), s = std::sin(theta);
    const double dx = h.obstacle_x - x[Index(h.knot, kX)];
    const double dy = h.obstacle_y - x[Index(h.knot, kY)];
    if (h.side == RectangleSide::kFront)
      return dx * c + dy * s - vehicle_.wheelbase - vehicle_.front_overhang;
    if (h.side == RectangleSide::kRear)
      return -dx * c - dy * s - vehicle_.rear_overhang;
    if (h.side == RectangleSide::kLeft)
      return -dx * s + dy * c - vehicle_.width * 0.5;
    return dx * s - dy * c - vehicle_.width * 0.5;
  }

  void fixKnot(int knot, const TrajectoryPoint& q, bool fix_heading,
               double* lower, double* upper) const {
    const std::array<double, 7> values{q.x, q.y, q.theta, q.v, q.phi, q.a, q.omega};
    for (int variable = 0; variable < 7; ++variable) {
      if (variable == kTheta && !fix_heading) continue;  // Eq. (5b), not theta(T)=theta_F.
      lower[Index(knot, variable)] = values[static_cast<std::size_t>(variable)];
      upper[Index(knot, variable)] = values[static_cast<std::size_t>(variable)];
    }
  }

  template <class T>
  T infeasibilityFunction(const T* x) const {
    const T dt = x[0] / static_cast<double>(knots_ - 1);
    T dynamic_error = 0.0;
    T geometry_error = 0.0;
    for (int k = 0; k < knots_ - 1; ++k) {
      const T v = x[Index(k, kV)], theta = x[Index(k, kTheta)];
      const T dx = (x[Index(k + 1, kX)] - x[Index(k, kX)]) / dt - v * cos(theta);
      const T dy = (x[Index(k + 1, kY)] - x[Index(k, kY)]) / dt - v * sin(theta);
      const T dtheta = (x[Index(k + 1, kTheta)] - theta) / dt -
                       v * tan(x[Index(k, kPhi)]) / vehicle_.wheelbase;
      const T dv = (x[Index(k + 1, kV)] - v) / dt - x[Index(k, kA)];
      const T dphi = (x[Index(k + 1, kPhi)] - x[Index(k, kPhi)]) / dt - x[Index(k, kOmega)];
      dynamic_error += dt * (dx * dx + dy * dy + dtheta * dtheta + dv * dv + dphi * dphi);
    }
    for (int k = 0; k < knots_; ++k) {
      const T theta = x[Index(k, kTheta)];
      const T c = cos(theta), s = sin(theta);
      const T exf = x[Index(k, kXf)] - x[Index(k, kX)] - vehicle_.front_disc_offset() * c;
      const T eyf = x[Index(k, kYf)] - x[Index(k, kY)] - vehicle_.front_disc_offset() * s;
      const T exr = x[Index(k, kXr)] - x[Index(k, kX)] - vehicle_.rear_disc_offset() * c;
      const T eyr = x[Index(k, kYr)] - x[Index(k, kY)] - vehicle_.rear_disc_offset() * s;
      const T quadrature_weight = (k == 0 || k == knots_ - 1) ? dt * 0.5 : dt;
      geometry_error += quadrature_weight * (exf * exf + eyf * eyf + exr * exr + eyr * eyr);
    }
    const T sin_error = sin(x[Index(knots_ - 1, kTheta)]) - std::sin(goal_.theta);
    const T cos_error = cos(x[Index(knots_ - 1, kTheta)]) - std::cos(goal_.theta);
    return dynamic_error + geometry_error + sin_error * sin_error + cos_error * cos_error;
  }

  template <class T>
  T objectiveFunction(const T* x) const {
    const T dt = x[0] / static_cast<double>(knots_ - 1);
    T comfort = 0.0;
    for (int k = 0; k < knots_ - 1; ++k) {
      const T a = x[Index(k, kA)], v = x[Index(k, kV)], omega = x[Index(k, kOmega)];
      comfort += dt * (a * a + v * v * omega * omega);  // Eq. (10).
    }
    return x[0] + config_.comfort_weight * comfort +
           config_.penalty_weight * infeasibilityFunction(x);  // Eq. (21).
  }

  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
  TrajectoryPoint start_, goal_;
  const std::vector<CorridorPair>& corridors_;
  const std::vector<RectangleHalfspace>& halfspaces_;
  const Trajectory& guess_;
  double guess_time_;
  double map_xmin_, map_xmax_, map_ymin_, map_ymax_;
  int knots_ = 0, n_ = 0, tape_tag_ = 0, status_ = -1;
  bool tape_created_ = false;
  double objective_ = kInfinity;
  std::vector<double> solution_;
  static std::atomic<int> next_tag_;
};

std::atomic<int> PaperBoxNlp::next_tag_{101};

}  // namespace

TrajectoryOptimizer::TrajectoryOptimizer(const OccupancyGrid& map,
                                         VehicleParameters vehicle,
                                         TrajectoryOptimizerConfig config)
    : map_(map), vehicle_(vehicle), config_(config) {
  if (config_.finite_elements < 2 || config_.corridor_step <= 0.0 ||
      config_.corridor_limit <= 0.0 || config_.penalty_weight <= 0.0 ||
      config_.exact_geometry_clearance < 0.0 ||
      config_.exact_constraint_range <= 0.0 ||
      config_.exact_constraint_margin < 0.0 ||
      config_.exact_position_trust_region <= 0.0 ||
      config_.exact_heading_trust_region <= 0.0) {
    throw std::invalid_argument("invalid trajectory optimizer configuration");
  }
}

std::vector<CorridorPair> TrajectoryOptimizer::buildCorridors(
    const Trajectory& reference) const {
  return BuildHybridCorridors(map_, vehicle_, config_, reference).corridors;
}

Trajectory TrajectoryOptimizer::formInitialGuess(const PlanResult& path,
                                                 const TrajectoryPoint& start,
                                                 const TrajectoryPoint& goal,
                                                 double* final_time) const {
  if (!path.success || path.path.size() < 2) throw std::invalid_argument("coarse path is empty");
  const std::size_t count = path.path.size();
  std::vector<double> station(count, 0.0), heading(count), speed(count, 0.0), time(count, 0.0);
  std::vector<int> direction(count, 1);
  heading[0] = start.theta;
  for (std::size_t i = 1; i < count; ++i) {
    station[i] = station[i - 1] + std::hypot(path.path[i].x - path.path[i - 1].x,
                                             path.path[i].y - path.path[i - 1].y);
    heading[i] = ContinuousHeading(heading[i - 1], path.path[i].theta);
    if (i < path.directions.size()) direction[i] = path.directions[i];
    else direction[i] = direction[i - 1];
  }
  direction[0] = count > 1 ? direction[1] : 1;

  std::size_t segment_begin = 0;
  while (segment_begin + 1 < count) {
    std::size_t segment_end = segment_begin + 1;
    while (segment_end + 1 < count && direction[segment_end + 1] == direction[segment_begin]) ++segment_end;
    const double begin_s = station[segment_begin], end_s = station[segment_end];
    for (std::size_t i = segment_begin; i <= segment_end; ++i) {
      const double distance_to_end = std::max(0.0, std::min(station[i] - begin_s, end_s - station[i]));
      speed[i] = direction[segment_begin] * std::min(
          vehicle_.max_velocity, std::sqrt(2.0 * vehicle_.max_acceleration * distance_to_end));
    }
    speed[segment_begin] = 0.0; speed[segment_end] = 0.0;
    segment_begin = segment_end;
  }
  for (std::size_t i = 1; i < count; ++i) {
    const double ds = station[i] - station[i - 1];
    const double denominator = std::abs(speed[i]) + std::abs(speed[i - 1]);
    time[i] = time[i - 1] + (denominator > 1e-6
        ? 2.0 * ds / denominator
        : 2.0 * std::sqrt(std::max(0.0, ds) / vehicle_.max_acceleration));
  }
  if (time.back() <= 0.1) time.back() = 0.1;
  *final_time = time.back();

  const int n = config_.finite_elements;
  Trajectory guess(static_cast<std::size_t>(n + 1));
  std::size_t source = 0;
  for (int k = 0; k <= n; ++k) {
    const double target_time = *final_time * static_cast<double>(k) / n;
    while (source + 1 < count && time[source + 1] < target_time) ++source;
    const std::size_t next = std::min(source + 1, count - 1);
    const double duration = time[next] - time[source];
    const double ratio = duration > 1e-9 ? (target_time - time[source]) / duration : 0.0;
    auto& q = guess[static_cast<std::size_t>(k)];
    q.x = Lerp(path.path[source].x, path.path[next].x, ratio);
    q.y = Lerp(path.path[source].y, path.path[next].y, ratio);
    q.theta = Lerp(heading[source], heading[next], ratio);
    q.v = Lerp(speed[source], speed[next], ratio);
    q.t = target_time;
  }
  guess.front() = start; guess.front().t = 0.0;
  guess.back() = goal; guess.back().theta = ContinuousHeading(guess[guess.size() - 2].theta, goal.theta);
  guess.back().t = *final_time;
  const double dt = *final_time / n;
  for (int k = 0; k < n; ++k) {
    auto& q = guess[static_cast<std::size_t>(k)];
    const auto& next = guess[static_cast<std::size_t>(k + 1)];
    if (std::abs(q.v) > 1e-4) {
      q.phi = std::clamp(std::atan((next.theta - q.theta) * vehicle_.wheelbase / (q.v * dt)),
                         -vehicle_.max_steering, vehicle_.max_steering);
    }
  }
  for (int k = 0; k < n; ++k) {
    auto& q = guess[static_cast<std::size_t>(k)];
    const auto& next = guess[static_cast<std::size_t>(k + 1)];
    q.a = std::clamp((next.v - q.v) / dt,
                     -vehicle_.max_acceleration, vehicle_.max_acceleration);
    q.omega = std::clamp((next.phi - q.phi) / dt,
                         -vehicle_.max_steering_rate, vehicle_.max_steering_rate);
  }
  guess.front().a = start.a; guess.front().omega = start.omega; guess.front().phi = start.phi;
  guess.back().v = goal.v; guess.back().phi = goal.phi;
  guess.back().a = goal.a; guess.back().omega = goal.omega;
  return guess;
}

OptimizationResult TrajectoryOptimizer::optimize(const PlanResult& coarse_path,
                                                 const TrajectoryPoint& start,
                                                 const TrajectoryPoint& goal) const {
  OptimizationResult result;
  Trajectory guess;
  double guess_time = 0.0;
  try {
    guess = formInitialGuess(coarse_path, start, goal, &guess_time);
  } catch (const std::exception& e) {
    result.message = e.what(); return result;
  }

  std::vector<bool> forced_exact(
      static_cast<std::size_t>(config_.finite_elements + 1), false);
  for (int iteration = 1; iteration <= config_.max_outer_iterations; ++iteration) {
    HybridCorridorResult geometry;
    try {
      geometry = BuildHybridCorridors(
          map_, vehicle_, config_, guess, &forced_exact);
    }
    catch (const std::exception& e) { result.message = e.what(); return result; }

    Ipopt::SmartPtr<PaperBoxNlp> problem = new PaperBoxNlp(
        vehicle_, config_, start, goal, geometry.corridors,
        geometry.halfspaces, guess, guess_time,
        map_.origin_x(), map_.max_x(), map_.origin_y(), map_.max_y());
    Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
    app->Options()->SetIntegerValue("print_level", config_.ipopt_print_level);
    app->Options()->SetIntegerValue("max_iter", config_.max_inner_iterations);
    app->Options()->SetNumericValue("bound_relax_factor", 0.0);
    app->Options()->SetNumericValue("tol", 1e-8);
    app->Options()->SetStringValue("hessian_approximation", "limited-memory");
    app->Options()->SetStringValue("linear_solver", "mumps");
    app->Options()->SetStringValue("mu_strategy", "adaptive");
    if (app->Initialize() != Ipopt::Solve_Succeeded) {
      result.message = "IPOPT initialization failed"; return result;
    }
    const auto status = app->OptimizeTNLP(problem);
    const bool usable = status == Ipopt::Solve_Succeeded ||
        status == Ipopt::Solved_To_Acceptable_Level ||
        status == Ipopt::Search_Direction_Becomes_Too_Small ||
        status == Ipopt::Maximum_Iterations_Exceeded;
    if (!usable) {
      result.solver_status = static_cast<int>(status);
      result.message = "IPOPT failed to solve the box-constrained intermediate OCP";
      return result;
    }
    result.trajectory = problem->trajectory();
    result.final_time = problem->finalTime();
    result.infeasibility = problem->infeasibility();
    result.infeasibility_history.push_back(result.infeasibility);
    result.objective = problem->objective();
    result.solver_status = problem->status();
    result.outer_iterations = iteration;
    result.exact_geometry_knots = geometry.exact_knots;
    result.exact_geometry_constraints = geometry.halfspaces.size();
    result.success = true;
    bool rectangle_collision = false;
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
      if (!map_.vehicleRectangleCollision(result.trajectory[k].pose(), vehicle_))
        continue;
      forced_exact[k] = true;
      rectangle_collision = true;
    }
    if (rectangle_collision && iteration < config_.max_outer_iterations) {
      // The NLP moved a previously ordinary node outside its conservative
      // corridor model.  Keep the last safe reference and promote the failed
      // node to exact geometry on the next outer iteration.
      continue;
    }
    if (!rectangle_collision &&
        result.infeasibility < config_.infeasibility_tolerance) {
      result.converged = true;
      result.message = "Algorithm 3 converged";
      return result;
    }
    guess = result.trajectory;
    guess_time = result.final_time;
  }
  const bool final_collision = std::any_of(
      result.trajectory.begin(), result.trajectory.end(),
      [&](const TrajectoryPoint& q) {
        return map_.vehicleRectangleCollision(q.pose(), vehicle_);
      });
  result.message = final_collision
      ? "Algorithm 3 reached iter_max with exact-rectangle collision"
      : "Algorithm 3 reached iter_max before epsilon_tol";
  return result;
}

}  // namespace planning_control
