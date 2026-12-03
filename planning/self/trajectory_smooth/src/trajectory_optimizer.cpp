#include "planning_control/trajectory_optimizer.hpp"

#include <adolc/adolc.h>
#include <coin/IpIpoptApplication.hpp>
#include <coin/IpSolveStatistics.hpp>
#include <coin/IpTNLP.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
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
  std::vector<bool> exact_mask;
  std::size_t exact_knots = 0;
};

template <class T>
struct DifferentiableResiduals {
  T dynamic = 0.0;
  T disc_geometry = 0.0;
  T terminal = 0.0;
};

enum class MeshViolationKind { kCollision, kCurvature, kDynamicDefect };

struct MeshViolation {
  std::size_t interval = 0;
  double ratio = 0.5;
  double severity = 0.0;
  MeshViolationKind kind = MeshViolationKind::kCollision;
};

struct SweptValidationDetail {
  SweptValidationReport report;
  std::vector<MeshViolation> violations;
};

int Index(int knot, int variable) { return 1 + knot * kVariablesPerKnot + variable; }

double Lerp(double a, double b, double ratio) { return a + ratio * (b - a); }

double ContinuousHeading(double reference, double heading) {
  return reference + NormalizeAngle(heading - reference);
}

TrajectoryPoint InterpolatePoint(const TrajectoryPoint& from,
                                 const TrajectoryPoint& to, double ratio) {
  TrajectoryPoint q;
  q.x = Lerp(from.x, to.x, ratio);
  q.y = Lerp(from.y, to.y, ratio);
  q.theta = Lerp(from.theta, ContinuousHeading(from.theta, to.theta), ratio);
  q.v = Lerp(from.v, to.v, ratio);
  q.phi = Lerp(from.phi, to.phi, ratio);
  q.a = Lerp(from.a, to.a, ratio);
  q.omega = Lerp(from.omega, to.omega, ratio);
  q.t = Lerp(from.t, to.t, ratio);
  return q;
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

double IntervalDynamicDefect(const TrajectoryPoint& from,
                             const TrajectoryPoint& to,
                             const VehicleParameters& vehicle) {
  const double dt = to.t - from.t;
  if (dt <= 1e-9) return kInfinity;
  const double predicted_x = from.x + dt * from.v * std::cos(from.theta);
  const double predicted_y = from.y + dt * from.v * std::sin(from.theta);
  const double predicted_theta = from.theta +
      dt * from.v * std::tan(from.phi) / vehicle.wheelbase;
  const double predicted_v = from.v + dt * from.a;
  const double predicted_phi = from.phi + dt * from.omega;
  const double position_error = std::hypot(to.x - predicted_x,
                                           to.y - predicted_y);
  const double heading_error = std::abs(
      ContinuousHeading(predicted_theta, to.theta) - predicted_theta);
  return std::sqrt(position_error * position_error +
                   std::pow(vehicle.wheelbase * heading_error, 2) +
                   std::pow(to.v - predicted_v, 2) +
                   std::pow(to.phi - predicted_phi, 2));
}

SweptValidationDetail ValidateSweptTrajectory(
    const OccupancyGrid& map, const VehicleParameters& vehicle,
    const TrajectoryOptimizerConfig& config, const Trajectory& trajectory,
    bool collect_violations) {
  SweptValidationDetail detail;
  if (trajectory.size() < 2) {
    detail.report.collision_free = false;
    detail.report.curvature_feasible = false;
    return detail;
  }
  const double curvature_limit =
      std::tan(vehicle.max_steering) / vehicle.wheelbase;
  for (std::size_t interval = 0; interval + 1 < trajectory.size(); ++interval) {
    const auto& from = trajectory[interval];
    const auto& to = trajectory[interval + 1];
    const double distance = std::hypot(to.x - from.x, to.y - from.y);
    const double heading_change = std::abs(
        ContinuousHeading(from.theta, to.theta) - from.theta);
    const int samples = std::max({1,
        static_cast<int>(std::ceil(distance / config.swept_translation_step)),
        static_cast<int>(std::ceil(heading_change / config.swept_heading_step))});
    bool interval_collision = false;
    double first_collision_ratio = 0.5;
    for (int sample = 0; sample <= samples; ++sample) {
      if (interval > 0 && sample == 0) continue;
      const double ratio = static_cast<double>(sample) / samples;
      const auto q = InterpolatePoint(from, to, ratio);
      ++detail.report.checked_samples;
      const double curvature =
          std::abs(std::tan(q.phi) / vehicle.wheelbase);
      detail.report.maximum_curvature = std::max(
          detail.report.maximum_curvature, curvature);
      if (curvature > curvature_limit + config.curvature_tolerance) {
        detail.report.curvature_feasible = false;
        if (collect_violations) {
          detail.violations.push_back(
              {interval, ratio, curvature - curvature_limit,
               MeshViolationKind::kCurvature});
        }
      }
      const bool collision = map.vehicleRectangleCollision(q.pose(), vehicle);
      if (collision && !interval_collision) {
        interval_collision = true;
        first_collision_ratio = std::clamp(ratio, 0.05, 0.95);
      }
      const double clearance = RectangleClearance(
          map, q.pose(), vehicle, config.adaptive_clearance_threshold);
      detail.report.minimum_clearance = std::min(
          detail.report.minimum_clearance, collision ? 0.0 : clearance);
    }
    if (interval_collision) {
      detail.report.collision_free = false;
      ++detail.report.collision_intervals;
      if (collect_violations) {
        detail.violations.push_back({interval, first_collision_ratio,
                                     1.0e6, MeshViolationKind::kCollision});
      }
    }

    const double defect = IntervalDynamicDefect(from, to, vehicle);
    detail.report.maximum_dynamic_defect = std::max(
        detail.report.maximum_dynamic_defect, defect);
    if (collect_violations && std::isfinite(defect) &&
        defect > config.dynamic_defect_tolerance) {
      detail.violations.push_back(
          {interval, 0.5, defect, MeshViolationKind::kDynamicDefect});
    }
  }
  std::sort(detail.violations.begin(), detail.violations.end(),
            [](const MeshViolation& lhs, const MeshViolation& rhs) {
              if (lhs.severity != rhs.severity)
                return lhs.severity > rhs.severity;
              return lhs.interval < rhs.interval;
            });
  return detail;
}

std::vector<double> MeshFractions(const Trajectory& trajectory,
                                  double final_time) {
  std::vector<double> fractions(trajectory.size() - 1, 0.0);
  double sum = 0.0;
  for (std::size_t k = 0; k < fractions.size(); ++k) {
    fractions[k] = std::max(1.0e-6,
        (trajectory[k + 1].t - trajectory[k].t) / std::max(final_time, 0.1));
    sum += fractions[k];
  }
  for (double& fraction : fractions) fraction /= sum;
  return fractions;
}

double FindSafeInsertionRatio(const OccupancyGrid& map,
                              const VehicleParameters& vehicle,
                              const TrajectoryPoint& from,
                              const TrajectoryPoint& to,
                              double preferred_ratio) {
  std::vector<double> candidates;
  candidates.reserve(41);
  candidates.push_back(std::clamp(preferred_ratio, 0.02, 0.98));
  for (int i = 1; i < 20; ++i) {
    const double ratio = 0.05 * i;
    if (std::abs(ratio - preferred_ratio) > 1.0e-9)
      candidates.push_back(ratio);
  }
  candidates.push_back(0.01);
  candidates.push_back(0.99);
  std::sort(candidates.begin() + 1, candidates.end(),
            [preferred_ratio](double lhs, double rhs) {
              return std::abs(lhs - preferred_ratio) <
                     std::abs(rhs - preferred_ratio);
            });
  for (double ratio : candidates) {
    if (!map.vehicleRectangleCollision(
            InterpolatePoint(from, to, ratio).pose(), vehicle))
      return ratio;
  }
  return 0.01;
}

std::size_t RefineMesh(const OccupancyGrid& map,
                       const VehicleParameters& vehicle,
                       const TrajectoryOptimizerConfig& config,
                       const Trajectory& solution,
                       const Trajectory& safe_reference,
                       const std::vector<MeshViolation>& violations,
                       const std::vector<bool>& forced_exact,
                       Trajectory* refined,
                       std::vector<bool>* refined_forced_exact) {
  const std::size_t capacity = static_cast<std::size_t>(
      config.max_finite_elements - (static_cast<int>(solution.size()) - 1));
  const std::size_t limit = std::min(
      capacity, static_cast<std::size_t>(config.max_refinement_knots_per_iteration));
  std::vector<const MeshViolation*> selected(solution.size() - 1, nullptr);
  std::size_t selected_count = 0;
  for (const auto& violation : violations) {
    if (selected_count >= limit) break;
    if (violation.interval >= selected.size() || selected[violation.interval])
      continue;
    selected[violation.interval] = &violation;
    ++selected_count;
  }
  if (selected_count == 0) return 0;

  refined->clear();
  refined_forced_exact->clear();
  refined->reserve(solution.size() + selected_count);
  refined_forced_exact->reserve(solution.size() + selected_count);
  refined->push_back(solution.front());
  refined_forced_exact->push_back(
      !forced_exact.empty() && forced_exact.front());
  for (std::size_t interval = 0; interval + 1 < solution.size(); ++interval) {
    if (selected[interval]) {
      const auto& violation = *selected[interval];
      double ratio = violation.ratio;
      TrajectoryPoint inserted;
      if (violation.kind == MeshViolationKind::kCollision &&
          safe_reference.size() == solution.size()) {
        ratio = FindSafeInsertionRatio(
            map, vehicle, safe_reference[interval],
            safe_reference[interval + 1], ratio);
        inserted = InterpolatePoint(safe_reference[interval],
                                    safe_reference[interval + 1], ratio);
        inserted.t = Lerp(solution[interval].t,
                          solution[interval + 1].t, ratio);
      } else {
        ratio = FindSafeInsertionRatio(
            map, vehicle, solution[interval], solution[interval + 1], ratio);
        inserted = InterpolatePoint(solution[interval],
                                    solution[interval + 1], ratio);
      }
      refined->push_back(inserted);
      refined_forced_exact->push_back(config.use_hybrid_geometry);
    }
    refined->push_back(solution[interval + 1]);
    refined_forced_exact->push_back(
        interval + 1 < forced_exact.size() && forced_exact[interval + 1]);
  }
  return selected_count;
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
  if (reference.size() < 3)
    throw std::invalid_argument("reference must contain at least three knots");
  const int finite_elements = static_cast<int>(reference.size()) - 1;
  HybridCorridorResult result;
  result.corridors.reserve(static_cast<std::size_t>(finite_elements));
  result.exact_mask.assign(reference.size(), false);
  const double disc_radius = vehicle.disc_radius();
  for (int k = 1; k <= finite_elements; ++k) {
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
         k == finite_elements);

    CorridorPair pair;
    pair.exact_geometry = exact;
    pair.exact_reference = pose;
    if (exact) {
      result.exact_mask[static_cast<std::size_t>(k)] = true;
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
              std::vector<double> interval_fractions,
              OptimizationPenaltyWeights penalty_weights,
              std::vector<bool> geometry_change_trust_knots,
              double map_xmin, double map_xmax,
              double map_ymin, double map_ymax)
      : vehicle_(vehicle), config_(config), start_(start), goal_(goal),
        corridors_(corridors), halfspaces_(halfspaces), guess_(guess),
        guess_time_(guess_time), interval_fractions_(std::move(interval_fractions)),
        penalty_weights_(penalty_weights),
        geometry_change_trust_knots_(std::move(geometry_change_trust_knots)),
        map_xmin_(map_xmin), map_xmax_(map_xmax),
        map_ymin_(map_ymin), map_ymax_(map_ymax) {
    knots_ = static_cast<int>(guess_.size());
    if (interval_fractions_.size() + 1 != guess_.size())
      throw std::invalid_argument("time mesh must contain one fraction per interval");
    if (!geometry_change_trust_knots_.empty() &&
        geometry_change_trust_knots_.size() != guess_.size())
      throw std::invalid_argument("geometry trust mask must match the trajectory");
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
      if (k > 0 && k + 1 < knots_ &&
          !geometry_change_trust_knots_.empty() &&
          geometry_change_trust_knots_[static_cast<std::size_t>(k)]) {
        const auto& reference = guess_[static_cast<std::size_t>(k)];
        lower[Index(k, kX)] = std::max(
            lower[Index(k, kX)],
            reference.x - config_.geometry_change_position_trust_region);
        upper[Index(k, kX)] = std::min(
            upper[Index(k, kX)],
            reference.x + config_.geometry_change_position_trust_region);
        lower[Index(k, kY)] = std::max(
            lower[Index(k, kY)],
            reference.y - config_.geometry_change_position_trust_region);
        upper[Index(k, kY)] = std::min(
            upper[Index(k, kY)],
            reference.y + config_.geometry_change_position_trust_region);
        lower[Index(k, kTheta)] = std::max(
            lower[Index(k, kTheta)],
            reference.theta - config_.geometry_change_heading_trust_region);
        upper[Index(k, kTheta)] = std::min(
            upper[Index(k, kTheta)],
            reference.theta + config_.geometry_change_heading_trust_region);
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
  OptimizationResiduals residuals() const {
    const auto balanced = balancedResidualFunction(solution_.data());
    OptimizationResiduals result;
    result.dynamic = balanced.dynamic;
    result.disc_geometry = balanced.disc_geometry;
    result.terminal = balanced.terminal;
    result.exact_geometry = 0.0;
    const double exact_scale = std::max(config_.exact_constraint_margin, 0.01);
    for (const auto& halfspace : halfspaces_) {
      const double violation = std::max(
          0.0, config_.exact_constraint_margin -
                   halfspaceValue(halfspace, solution_.data()));
      result.exact_geometry +=
          (violation / exact_scale) * (violation / exact_scale);
    }
    return result;
  }
  double objective() const { return objective_; }
  double qualityObjective() const {
    return qualityObjectiveFunction(solution_.data());
  }
  int status() const { return status_; }
  double finalTime() const { return solution_.empty() ? 0.0 : solution_[0]; }

  Trajectory trajectory() const {
    Trajectory out(static_cast<std::size_t>(knots_));
    double time = 0.0;
    for (int k = 0; k < knots_; ++k) {
      auto& q = out[static_cast<std::size_t>(k)];
      q.x = solution_[Index(k, kX)]; q.y = solution_[Index(k, kY)];
      q.theta = solution_[Index(k, kTheta)]; q.v = solution_[Index(k, kV)];
      q.phi = solution_[Index(k, kPhi)]; q.a = solution_[Index(k, kA)];
      q.omega = solution_[Index(k, kOmega)]; q.t = time;
      if (k + 1 < knots_)
        time += finalTime() * interval_fractions_[static_cast<std::size_t>(k)];
    }
    out.back().t = finalTime();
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
    T dynamic_error = 0.0;
    T geometry_error = 0.0;
    for (int k = 0; k < knots_ - 1; ++k) {
      const T dt = x[0] * interval_fractions_[static_cast<std::size_t>(k)];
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
      T quadrature_weight = 0.0;
      if (k > 0)
        quadrature_weight += x[0] * interval_fractions_[static_cast<std::size_t>(k - 1)] * 0.5;
      if (k + 1 < knots_)
        quadrature_weight += x[0] * interval_fractions_[static_cast<std::size_t>(k)] * 0.5;
      geometry_error += quadrature_weight * (exf * exf + eyf * eyf + exr * exr + eyr * eyr);
    }
    const T sin_error = sin(x[Index(knots_ - 1, kTheta)]) - std::sin(goal_.theta);
    const T cos_error = cos(x[Index(knots_ - 1, kTheta)]) - std::cos(goal_.theta);
    return dynamic_error + geometry_error + sin_error * sin_error + cos_error * cos_error;
  }

  // Dimensionless residuals use fixed SI reference units (1 m, 1 s, 1 rad),
  // rather than solution-dependent vehicle limits.  Fixed references preserve
  // the conditioning of the paper's proven penalty while making every group
  // explicit and comparable across outer iterations.
  template <class T>
  DifferentiableResiduals<T> balancedResidualFunction(const T* x) const {
    DifferentiableResiduals<T> residuals;
    constexpr double kTimeScale = 1.0;
    constexpr double kLinearRateScale = 1.0;
    constexpr double kAngularRateScale = 1.0;
    constexpr double kLinearAccelerationScale = 1.0;
    constexpr double kSteeringRateScale = 1.0;
    constexpr double kGeometryScale = 1.0;
    for (int k = 0; k < knots_ - 1; ++k) {
      const T dt = x[0] * interval_fractions_[static_cast<std::size_t>(k)];
      const T weight = dt / kTimeScale;
      const T v = x[Index(k, kV)], theta = x[Index(k, kTheta)];
      const T dx = ((x[Index(k + 1, kX)] - x[Index(k, kX)]) / dt -
                    v * cos(theta)) / kLinearRateScale;
      const T dy = ((x[Index(k + 1, kY)] - x[Index(k, kY)]) / dt -
                    v * sin(theta)) / kLinearRateScale;
      const T dtheta = ((x[Index(k + 1, kTheta)] - theta) / dt -
                        v * tan(x[Index(k, kPhi)]) / vehicle_.wheelbase) /
                       kAngularRateScale;
      const T dv = ((x[Index(k + 1, kV)] - v) / dt -
                    x[Index(k, kA)]) / kLinearAccelerationScale;
      const T dphi = ((x[Index(k + 1, kPhi)] - x[Index(k, kPhi)]) / dt -
                      x[Index(k, kOmega)]) / kSteeringRateScale;
      residuals.dynamic +=
          weight * (dx * dx + dy * dy + dtheta * dtheta + dv * dv +
                    dphi * dphi);
    }
    for (int k = 0; k < knots_; ++k) {
      const T theta = x[Index(k, kTheta)];
      const T c = cos(theta), s = sin(theta);
      const T exf = (x[Index(k, kXf)] - x[Index(k, kX)] -
                     vehicle_.front_disc_offset() * c) / kGeometryScale;
      const T eyf = (x[Index(k, kYf)] - x[Index(k, kY)] -
                     vehicle_.front_disc_offset() * s) / kGeometryScale;
      const T exr = (x[Index(k, kXr)] - x[Index(k, kX)] -
                     vehicle_.rear_disc_offset() * c) / kGeometryScale;
      const T eyr = (x[Index(k, kYr)] - x[Index(k, kY)] -
                     vehicle_.rear_disc_offset() * s) / kGeometryScale;
      T weight = 0.0;
      if (k > 0)
        weight += x[0] * interval_fractions_[static_cast<std::size_t>(k - 1)] /
                  (2.0 * kTimeScale);
      if (k + 1 < knots_)
        weight += x[0] * interval_fractions_[static_cast<std::size_t>(k)] /
                  (2.0 * kTimeScale);
      residuals.disc_geometry +=
          weight * (exf * exf + eyf * eyf + exr * exr + eyr * eyr);
    }
    const T sin_error =
        sin(x[Index(knots_ - 1, kTheta)]) - std::sin(goal_.theta);
    const T cos_error =
        cos(x[Index(knots_ - 1, kTheta)]) - std::cos(goal_.theta);
    residuals.terminal = sin_error * sin_error + cos_error * cos_error;
    return residuals;
  }

  template <class T>
  T qualityObjectiveFunction(const T* x) const {
    T comfort = 0.0;
    for (int k = 0; k < knots_ - 1; ++k) {
      const T dt = x[0] * interval_fractions_[static_cast<std::size_t>(k)];
      const T a = x[Index(k, kA)], v = x[Index(k, kV)];
      const T omega = x[Index(k, kOmega)];
      comfort += dt * (a * a + v * v * omega * omega);
    }
    return x[0] + config_.comfort_weight * comfort;
  }

  template <class T>
  T objectiveFunction(const T* x) const {
    if (!config_.use_residual_balancing)
      return qualityObjectiveFunction(x) +
             config_.penalty_weight * infeasibilityFunction(x);  // Eq. (21).
    const auto residuals = balancedResidualFunction(x);
    return qualityObjectiveFunction(x) +
           penalty_weights_.dynamic * residuals.dynamic +
           penalty_weights_.disc_geometry * residuals.disc_geometry +
           penalty_weights_.terminal * residuals.terminal;
  }

  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
  TrajectoryPoint start_, goal_;
  const std::vector<CorridorPair>& corridors_;
  const std::vector<RectangleHalfspace>& halfspaces_;
  const Trajectory& guess_;
  double guess_time_;
  std::vector<double> interval_fractions_;
  OptimizationPenaltyWeights penalty_weights_;
  std::vector<bool> geometry_change_trust_knots_;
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
      config_.exact_heading_trust_region <= 0.0 ||
      config_.adaptive_clearance_threshold <= 0.0 ||
      config_.swept_translation_step <= 0.0 ||
      config_.swept_heading_step <= 0.0 ||
      config_.dynamic_defect_tolerance <= 0.0 ||
      config_.dynamic_refinement_activation <= 0.0 ||
      config_.curvature_tolerance < 0.0 ||
      config_.max_mesh_refinements < 0 ||
      config_.max_refinement_knots_per_iteration < 1 ||
      config_.max_finite_elements < config_.finite_elements ||
      config_.dynamic_penalty_initial <= 0.0 ||
      config_.disc_geometry_penalty_initial <= 0.0 ||
      config_.terminal_penalty_initial <= 0.0 ||
      config_.penalty_increase_factor <= 1.0 ||
      config_.penalty_sufficient_decrease <= 0.0 ||
      config_.penalty_sufficient_decrease >= 1.0 ||
      config_.maximum_balanced_penalty <= 0.0 ||
      config_.balanced_residual_tolerance <= 0.0 ||
      config_.geometry_change_position_trust_region <= 0.0 ||
      config_.geometry_change_heading_trust_region <= 0.0 ||
      config_.anytime_quality_iterations < 0 ||
      config_.anytime_time_limit <= 0.0 ||
      config_.max_solver_recoveries < 0) {
    throw std::invalid_argument("invalid trajectory optimizer configuration");
  }
}

std::vector<CorridorPair> TrajectoryOptimizer::buildCorridors(
    const Trajectory& reference) const {
  return BuildHybridCorridors(map_, vehicle_, config_, reference).corridors;
}

SweptValidationReport TrajectoryOptimizer::validateSweptTrajectory(
    const Trajectory& trajectory) const {
  return ValidateSweptTrajectory(
      map_, vehicle_, config_, trajectory, false).report;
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
  std::vector<double> mesh_coordinate(count, 0.0);
  if (config_.use_adaptive_mesh) {
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const double ds = std::max(1.0e-4, station[i + 1] - station[i]);
      const double source_dt = std::max(1.0e-4, time[i + 1] - time[i]);
      const double dtheta = std::abs(heading[i + 1] - heading[i]);
      const double curvature = dtheta / ds;
      const double clearance = RectangleClearance(
          map_, path.path[i], vehicle_, config_.adaptive_clearance_threshold);
      const double clearance_event = std::isfinite(clearance)
          ? std::clamp((config_.adaptive_clearance_threshold - clearance) /
                           std::max(config_.adaptive_clearance_threshold, 1.0e-6),
                       0.0, 1.0)
          : 0.0;
      const bool cusp = i + 1 < direction.size() &&
                        direction[i] != direction[i + 1];
      // Arc length supplies the base density.  Curvature, low clearance and
      // direction switches add event mass, concentrating the same initial
      // knot budget around the portions that are difficult for the NLP.
      const double importance = source_dt *
          (1.0 + std::min(curvature / 0.25, 2.0) +
           2.0 * clearance_event) +
          (cusp ? 0.5 * *final_time / n : 0.0);
      mesh_coordinate[i + 1] = mesh_coordinate[i] + importance;
    }
  } else {
    mesh_coordinate = time;
  }
  if (mesh_coordinate.back() <= 1.0e-9) mesh_coordinate = time;

  std::size_t source = 0;
  for (int k = 0; k <= n; ++k) {
    const double target_coordinate =
        mesh_coordinate.back() * static_cast<double>(k) / n;
    while (source + 1 < count &&
           mesh_coordinate[source + 1] < target_coordinate) ++source;
    const std::size_t next = std::min(source + 1, count - 1);
    const double coordinate_span =
        mesh_coordinate[next] - mesh_coordinate[source];
    const double ratio = coordinate_span > 1e-9
        ? (target_coordinate - mesh_coordinate[source]) / coordinate_span
        : 0.0;
    auto& q = guess[static_cast<std::size_t>(k)];
    q.x = Lerp(path.path[source].x, path.path[next].x, ratio);
    q.y = Lerp(path.path[source].y, path.path[next].y, ratio);
    q.theta = Lerp(heading[source], heading[next], ratio);
    q.v = Lerp(speed[source], speed[next], ratio);
    q.t = Lerp(time[source], time[next], ratio);
    if (map_.vehicleRectangleCollision(q.pose(), vehicle_)) {
      // Linear interpolation of two collision-free Hybrid A* samples can cut
      // a rotating corner.  Keep the event allocation but snap this initial
      // knot to the nearer verified coarse-path sample.
      const bool use_next = ratio >= 0.5;
      const std::size_t safe = use_next ? next : source;
      q.x = path.path[safe].x;
      q.y = path.path[safe].y;
      q.theta = heading[safe];
      q.v = speed[safe];
      q.t = time[safe];
    }
  }
  guess.front() = start; guess.front().t = 0.0;
  guess.back() = goal; guess.back().theta = ContinuousHeading(guess[guess.size() - 2].theta, goal.theta);
  guess.back().t = *final_time;
  for (int k = 0; k < n; ++k) {
    auto& q = guess[static_cast<std::size_t>(k)];
    const auto& next = guess[static_cast<std::size_t>(k + 1)];
    const double dt = std::max(1.0e-6, next.t - q.t);
    if (std::abs(q.v) > 1e-4 && dt > 1.0e-6) {
      q.phi = std::clamp(std::atan((next.theta - q.theta) * vehicle_.wheelbase / (q.v * dt)),
                         -vehicle_.max_steering, vehicle_.max_steering);
    }
  }
  for (int k = 0; k < n; ++k) {
    auto& q = guess[static_cast<std::size_t>(k)];
    const auto& next = guess[static_cast<std::size_t>(k + 1)];
    const double dt = std::max(1.0e-6, next.t - q.t);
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
                                                 const TrajectoryPoint& goal,
                                                 PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  OptimizationResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Planning deadline reached";
    return result;
  }
  const auto solve_begin = std::chrono::steady_clock::now();
  if (config_.use_residual_balancing && config_.anytime_time_limit < kPlanningBudget.count())
    deadline = std::min(deadline, solve_begin + std::chrono::duration_cast<PlanningClock::duration>(
        std::chrono::duration<double>(config_.anytime_time_limit)));
  const auto within_limits = [&](const TrajectoryPoint& state) {
    return std::abs(state.v) <= vehicle_.max_velocity &&
           std::abs(state.phi) <= vehicle_.max_steering &&
           std::abs(state.a) <= vehicle_.max_acceleration &&
           std::abs(state.omega) <= vehicle_.max_steering_rate;
  };
  if (!within_limits(start) || !within_limits(goal)) {
    result.message = "Endpoint exceeds the vehicle motion limits";
    return result;
  }
  Trajectory guess;
  double guess_time = 0.0;
  try {
    guess = formInitialGuess(coarse_path, start, goal, &guess_time);
  } catch (const std::exception& e) {
    result.message = e.what(); return result;
  }
  result.initial_knots = guess.size();
  result.final_knots = guess.size();
  OptimizationResult best_swept_safe;
  bool has_swept_safe_archive = false;
  OptimizationResult best_feasible;
  bool has_feasible_archive = false;
  OptimizationPenaltyWeights penalty_weights{
      config_.dynamic_penalty_initial,
      config_.disc_geometry_penalty_initial,
      config_.terminal_penalty_initial};
  OptimizationResiduals previous_residuals;
  std::vector<bool> previous_exact_mask;
  int solver_recoveries = 0;
  const auto restore_archive =
      [&](const OptimizationResult& archive, const std::string& message,
          bool strict_feasible) -> OptimizationResult {
    const int completed_iterations = result.outer_iterations;
    const int completed_refinements = result.mesh_refinements;
    const int completed_recoveries = result.solver_recoveries;
    const auto full_history = result.infeasibility_history;
    const auto full_residual_history = result.residual_history;
    const auto full_penalty_history = result.penalty_weight_history;
    const int archive_updates = result.feasible_archive_updates;
    const int first_feasible = result.first_feasible_iteration;
    result = archive;
    result.outer_iterations = completed_iterations;
    result.mesh_refinements = completed_refinements;
    result.solver_recoveries = completed_recoveries;
    result.infeasibility_history = full_history;
    result.residual_history = full_residual_history;
    result.penalty_weight_history = full_penalty_history;
    result.feasible_archive_updates = archive_updates;
    result.first_feasible_iteration = first_feasible;
    result.converged = strict_feasible;
    result.returned_feasible_archive = strict_feasible;
    result.message = message;
    return result;
  };

  const auto timed_out = [&]() -> OptimizationResult {
    if (has_feasible_archive)
      return restore_archive(best_feasible, "Planning deadline reached; returned feasible archive", true);
    result.success = false;
    result.trajectory.clear();
    result.message = "Planning deadline reached";
    return result;
  };
  const auto increase_stagnant_penalty =
      [&](double current, double previous, double* weight) {
    if (!config_.use_residual_balancing ||
        current <= config_.balanced_residual_tolerance ||
        !std::isfinite(previous) ||
        current <= config_.penalty_sufficient_decrease * previous)
      return;
    *weight = std::min(config_.maximum_balanced_penalty,
                       *weight * config_.penalty_increase_factor);
  };

  std::vector<bool> forced_exact(guess.size(), false);
  // A mesh-refinement solve is additional work introduced by improvement 3;
  // it must not consume one of Algorithm 3's original penalty iterations.
  // The dynamic upper bound grants exactly one replacement solve per actual
  // refinement, capped by max_mesh_refinements.
  for (int iteration = 1;
       iteration <= config_.max_outer_iterations + result.mesh_refinements;
       ++iteration) {
    if (PlanningClock::now() >= deadline) return timed_out();
    HybridCorridorResult geometry;
    try {
      geometry = BuildHybridCorridors(
          map_, vehicle_, config_, guess, &forced_exact);
    }
    catch (const std::exception& e) {
      if (has_feasible_archive)
        return restore_archive(
            best_feasible,
            std::string("Improvement 4 corridor update failed; returned best feasible archive: ") +
                e.what(),
            true);
      result.message = e.what(); return result;
    }

    std::vector<bool> geometry_change_trust_knots(guess.size(), false);
    if (config_.use_residual_balancing && !previous_exact_mask.empty()) {
      if (previous_exact_mask.size() == geometry.exact_mask.size()) {
        for (std::size_t k = 0; k < geometry.exact_mask.size(); ++k) {
          if (previous_exact_mask[k] == geometry.exact_mask[k]) continue;
          geometry_change_trust_knots[k] = true;
        }
      } else {
        // A refined mesh has different indices. Restrict only exact knots
        // rather than freezing their ordinary neighbours.
        for (std::size_t k = 0; k < geometry.exact_mask.size(); ++k) {
          if (!geometry.exact_mask[k]) continue;
          geometry_change_trust_knots[k] = true;
        }
      }
    }
    previous_exact_mask = geometry.exact_mask;

    Ipopt::SmartPtr<PaperBoxNlp> problem = new PaperBoxNlp(
        vehicle_, config_, start, goal, geometry.corridors,
        geometry.halfspaces, guess, guess_time,
        MeshFractions(guess, guess_time),
        penalty_weights, std::move(geometry_change_trust_knots),
        map_.origin_x(), map_.max_x(), map_.origin_y(), map_.max_y());
    Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
    app->Options()->SetIntegerValue("print_level", config_.ipopt_print_level);
    app->Options()->SetIntegerValue("max_iter", config_.max_inner_iterations);
    app->Options()->SetNumericValue("bound_relax_factor", 0.0);
    app->Options()->SetNumericValue("tol", 1e-8);
    app->Options()->SetStringValue("hessian_approximation", "limited-memory");
    app->Options()->SetStringValue("linear_solver", "mumps");
    app->Options()->SetStringValue("mu_strategy", "adaptive");
    const double remaining = RemainingPlanningSeconds(deadline);
    if (remaining <= 0.0) return timed_out();
    app->Options()->SetNumericValue("max_wall_time", remaining);
    if (app->Initialize() != Ipopt::Solve_Succeeded) {
      if (has_feasible_archive)
        return restore_archive(best_feasible,
            "Improvement 4 IPOPT initialization failed; returned best feasible archive",
            true);
      result.message = "IPOPT initialization failed"; return result;
    }
    const auto status = app->OptimizeTNLP(problem);
    if (PlanningClock::now() >= deadline || status == Ipopt::Maximum_WallTime_Exceeded) return timed_out();
    const bool usable = status == Ipopt::Solve_Succeeded ||
        status == Ipopt::Solved_To_Acceptable_Level ||
        status == Ipopt::Search_Direction_Becomes_Too_Small ||
        status == Ipopt::Maximum_Iterations_Exceeded ||
        status == Ipopt::Maximum_CpuTime_Exceeded ||
        status == Ipopt::Maximum_WallTime_Exceeded;
    if (!usable) {
      result.solver_status = static_cast<int>(status);
      if (has_feasible_archive)
        return restore_archive(
            best_feasible,
            "Improvement 4 NLP failed; returned best feasible archive",
            true);
      if (config_.use_residual_balancing && result.success &&
          solver_recoveries < config_.max_solver_recoveries &&
          iteration < config_.max_outer_iterations + result.mesh_refinements) {
        ++solver_recoveries;
        result.solver_recoveries = solver_recoveries;
        guess = result.trajectory;
        guess_time = result.final_time;
        if (result.residuals.dynamic > config_.balanced_residual_tolerance)
          penalty_weights.dynamic = config_.maximum_balanced_penalty;
        if (result.residuals.disc_geometry >
            config_.balanced_residual_tolerance)
          penalty_weights.disc_geometry = config_.maximum_balanced_penalty;
        if (result.residuals.terminal > config_.balanced_residual_tolerance)
          penalty_weights.terminal = config_.maximum_balanced_penalty;
        continue;
      }
      result.message = "IPOPT failed to solve the box-constrained intermediate OCP";
      return result;
    }
    result.trajectory = problem->trajectory();
    result.final_time = problem->finalTime();
    result.infeasibility = problem->infeasibility();
    result.infeasibility_history.push_back(result.infeasibility);
    result.objective = problem->objective();
    result.quality_objective = problem->qualityObjective();
    result.residuals = problem->residuals();
    result.penalty_weights = penalty_weights;
    result.penalty_weight_history.push_back(penalty_weights);
    result.solver_status = problem->status();
    result.outer_iterations = iteration;
    result.exact_geometry_knots = geometry.exact_knots;
    result.exact_geometry_constraints = geometry.halfspaces.size();
    result.final_knots = result.trajectory.size();
    result.success = true;
    bool rectangle_collision = false;
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
      if (!map_.vehicleRectangleCollision(result.trajectory[k].pose(), vehicle_))
        continue;
      forced_exact[k] = true;
      rectangle_collision = true;
    }

    auto swept = ValidateSweptTrajectory(
        map_, vehicle_, config_, result.trajectory, config_.use_adaptive_mesh);
    if (result.infeasibility > config_.dynamic_refinement_activation) {
      swept.violations.erase(
          std::remove_if(swept.violations.begin(), swept.violations.end(),
                         [](const MeshViolation& violation) {
                           return violation.kind ==
                                  MeshViolationKind::kDynamicDefect;
                         }),
          swept.violations.end());
    }
    result.continuous_collision_free = swept.report.collision_free;
    result.swept_curvature_feasible = swept.report.curvature_feasible;
    result.swept_checked_samples = swept.report.checked_samples;
    result.swept_collision_intervals = swept.report.collision_intervals;
    result.minimum_swept_clearance = swept.report.minimum_clearance;
    result.maximum_swept_curvature = swept.report.maximum_curvature;
    result.maximum_dynamic_defect = swept.report.maximum_dynamic_defect;
    const double curvature_limit =
        std::tan(vehicle_.max_steering) / vehicle_.wheelbase;
    const double curvature_excess = std::max(
        0.0, result.maximum_swept_curvature - curvature_limit -
                 config_.curvature_tolerance);
    result.residuals.swept =
        static_cast<double>(result.swept_collision_intervals) +
        (curvature_excess / std::max(curvature_limit, 1.0e-3)) *
            (curvature_excess / std::max(curvature_limit, 1.0e-3));
    if (rectangle_collision) result.residuals.swept += 1.0;
    result.residual_history.push_back(result.residuals);

    increase_stagnant_penalty(
        result.residuals.dynamic, previous_residuals.dynamic,
        &penalty_weights.dynamic);
    increase_stagnant_penalty(
        result.residuals.disc_geometry, previous_residuals.disc_geometry,
        &penalty_weights.disc_geometry);
    increase_stagnant_penalty(
        result.residuals.terminal, previous_residuals.terminal,
        &penalty_weights.terminal);
    previous_residuals = result.residuals;

    const bool balanced_residuals_feasible =
        result.residuals.dynamic < config_.balanced_residual_tolerance &&
        result.residuals.disc_geometry < config_.balanced_residual_tolerance &&
        result.residuals.terminal < config_.balanced_residual_tolerance &&
        result.residuals.exact_geometry < config_.balanced_residual_tolerance;
    if (PlanningClock::now() >= deadline) return timed_out();
    const bool strictly_feasible =
        !rectangle_collision && result.continuous_collision_free &&
        result.swept_curvature_feasible && result.residuals.swept == 0.0 &&
        (config_.use_residual_balancing
             ? balanced_residuals_feasible
             : result.infeasibility < config_.infeasibility_tolerance);

    // Mesh refinement and later penalty iterations may move an already safe
    // trajectory back across an obstacle corner.  Preserve the lowest-defect
    // continuously verified intermediate without changing the NLP or adding
    // solve time, and use it only if the final iterate is unsafe.
    if (!rectangle_collision && result.continuous_collision_free &&
        result.swept_curvature_feasible &&
        (!has_swept_safe_archive ||
         result.infeasibility < best_swept_safe.infeasibility)) {
      best_swept_safe = result;
      has_swept_safe_archive = true;
    }

    if (config_.use_residual_balancing && strictly_feasible &&
        (!has_feasible_archive ||
         result.quality_objective < best_feasible.quality_objective)) {
      ++result.feasible_archive_updates;
      if (result.first_feasible_iteration == 0)
        result.first_feasible_iteration = iteration;
      result.converged = true;
      best_feasible = result;
      has_feasible_archive = true;
    }

    if (config_.use_residual_balancing && has_feasible_archive &&
        iteration >= result.first_feasible_iteration +
                         config_.anytime_quality_iterations) {
      return restore_archive(
          best_feasible,
          "Improvement 4 returned the best strictly feasible anytime iterate",
          true);
    }

    if (rectangle_collision &&
        iteration < config_.max_outer_iterations + result.mesh_refinements) {
      // The NLP moved a previously ordinary node outside its conservative
      // corridor model.  Keep the last safe reference and promote the failed
      // node to exact geometry on the next outer iteration.
      continue;
    }

    const bool mesh_acceptable = !config_.use_adaptive_mesh ||
        (result.continuous_collision_free && result.swept_curvature_feasible);
    if (!config_.use_residual_balancing && !rectangle_collision &&
        mesh_acceptable && result.infeasibility < config_.infeasibility_tolerance) {
      result.converged = true;
      result.message = config_.use_adaptive_mesh
          ? "Algorithm 3 converged with continuous swept validation"
          : "Algorithm 3 converged";
      return result;
    }

    if (config_.use_adaptive_mesh && !rectangle_collision &&
        !swept.violations.empty() &&
        result.mesh_refinements < config_.max_mesh_refinements &&
        static_cast<int>(result.trajectory.size()) - 1 <
            config_.max_finite_elements) {
      Trajectory refined;
      std::vector<bool> refined_forced_exact;
      const std::size_t inserted = RefineMesh(
          map_, vehicle_, config_, result.trajectory, guess,
          swept.violations, forced_exact, &refined, &refined_forced_exact);
      if (inserted > 0) {
        guess = std::move(refined);
        forced_exact = std::move(refined_forced_exact);
        guess_time = result.final_time;
        ++result.mesh_refinements;
        result.final_knots = guess.size();
        continue;
      }
    }

    guess = result.trajectory;
    guess_time = result.final_time;
  }
  if (config_.use_residual_balancing && has_feasible_archive) {
    return restore_archive(
        best_feasible,
        "Improvement 4 reached its iteration limit; returned best feasible archive",
        true);
  }
  const bool final_collision = std::any_of(
      result.trajectory.begin(), result.trajectory.end(),
      [&](const TrajectoryPoint& q) {
        return map_.vehicleRectangleCollision(q.pose(), vehicle_);
      });
  if ((final_collision || !result.continuous_collision_free ||
       !result.swept_curvature_feasible) && has_swept_safe_archive) {
    return restore_archive(best_swept_safe,
        best_swept_safe.infeasibility < config_.infeasibility_tolerance
            ? "Algorithm 3 returned archived continuously safe converged iterate"
            : "Algorithm 3 returned best archived continuously safe iterate",
        best_swept_safe.infeasibility < config_.infeasibility_tolerance);
  }
  if (final_collision) {
    result.message = "Algorithm 3 reached iter_max with exact-rectangle collision";
  } else if (!result.continuous_collision_free) {
    result.message =
        "Algorithm 3 reached refinement limit with swept-rectangle collision";
  } else if (!result.swept_curvature_feasible) {
    result.message =
        "Algorithm 3 reached refinement limit with swept curvature violation";
  } else {
    result.message = "Algorithm 3 reached iter_max before epsilon_tol";
  }
  return result;
}

}  // namespace planning_control
