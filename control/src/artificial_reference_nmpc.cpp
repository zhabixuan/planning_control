#include "tracking_internal.hpp"

#include <coin/IpIpoptApplication.hpp>
#include <coin/IpTNLP.hpp>

#include <map>

namespace planning_control::control::detail {
namespace {

using Ipopt::Index;
using Ipopt::Number;

constexpr double kBound = 1e19;
constexpr double kResidual = 2e-5;

enum class RowKind { Other, Actual, Artificial, Collision, Jerk };

struct Row {
  double lower, upper;
  std::vector<Index> columns;
  RowKind kind;
};

struct Pair {
  Index state, lambda, mu;
  const obca::ConvexObstacle* obstacle;
};

struct Checkpoint {
  Index origin, state;
};

struct Plane {
  Index state;
  Eigen::Vector3d normal;
  double lower;
};

struct AffineDynamics {
  DynamicsJacobian jacobian;
  StateVector offset;
};

struct Corridor {
  Eigen::Vector2d along, lateral;
  double x, y, heading;
  bool gate;
};

class Problem final : public Ipopt::TNLP {
 public:
  explicit Problem(NmpcRequest request) : r_(std::move(request)), n_(static_cast<int>(r_.grid.times.size()) - 1),
      stride_(7 * n_ + 5), branches_(r_.config.mode == NmpcMode::ArtificialReference ? 2 : 1),
      linear_(r_.config.mode == NmpcMode::LtvQp), half_(r_.limits.vehicle.width / 2.0),
      front_(r_.limits.vehicle.wheelbase + r_.limits.vehicle.front_overhang),
      rear_(r_.limits.vehicle.rear_overhang) {}

  bool setup() {
    if (r_.config.collect_diagnostics) result.diagnostics.emplace();
    const auto& bounds = r_.env.scene->bounds();
    for (int b = 0; b < branches_; ++b) {
      const BicycleState initial = b == 0 ? r_.actual : r_.artificial;
      const auto& warm = b == 0 ? r_.warm_actual : r_.warm_artificial;
      BicycleState z = initial;
      BicycleInput previous = b == 0 ? r_.previous : r_.previous_artificial;
      const int g = Sign(r_.gear);
      for (int j = 0; j <= n_; ++j) {
        if (Clock::now() >= r_.deadline) return false;
        const auto& ref = r_.reference[j].state;
        const Eigen::Vector2d along{std::cos(ref.theta), std::sin(ref.theta)};
        const Eigen::Vector2d lateral{-along.y(), along.x()};
        const auto& start_ref = r_.reference.front().state;
        const Eigen::Vector2d error{initial.x - start_ref.x, initial.y - start_ref.y};
        const double ease = std::max(0.0, 1.0 - r_.grid.times[j] / 1.5);
        const double cx = r_.config.longitudinal_corridor + ease * std::abs(error.dot(along));
        const double cy = r_.config.lateral_corridor + ease * std::abs(error.dot(lateral));
        const double ct = r_.config.heading_corridor +
            ease * std::abs(Wrap(initial.theta - start_ref.theta));
        corridors_.push_back({along, lateral, cx, cy, ct,
            r_.gate && r_.gate->near(ref)});
        addVariable(bounds.xmin, bounds.xmax, z.x);
        addVariable(bounds.ymin, bounds.ymax, z.y);
        addVariable(ref.theta - ct, ref.theta + ct, z.theta);
        addVariable(g > 0 ? 0.0 : -r_.limits.speed(r_.gear),
                    g > 0 ? r_.limits.speed(r_.gear) : 0.0, z.v);
        addVariable(-r_.limits.steering, r_.limits.steering, z.phi);
        if (j == 0) {
          const auto initial_values = Vector(initial);
          for (int i = 0; i < 5; ++i) fixVariable(state(b, j) + i, initial_values[i]);
        }
        if (j == n_) continue;
        const auto shifted = r_.grid.shift(j);
        const double h = r_.grid.step(j);
        const double delta = r_.config.jerk * r_.grid.jerkInterval(j);
        BicycleInput input = warm.u.size() == static_cast<std::size_t>(n_) ?
            warm.u[shifted] : r_.reference[j].input;
        if (warm.u.empty()) {
          const auto& next = r_.reference[j + 1].state;
          input.a = (next.v - z.v) / h;
          input.eta = (next.phi - z.phi) / h;
        }
        const double speed = g * z.v, cap = r_.limits.speed(r_.gear);
        input.a = g * std::clamp(g * input.a, -speed / h, (cap - speed) / h);
        input.a = std::clamp(input.a, previous.a - delta,
                            previous.a + delta);
        input.a = std::clamp(input.a, -r_.limits.acceleration, r_.limits.acceleration);
        input.eta = std::clamp(input.eta, (-r_.limits.steering - z.phi) / h,
                               (r_.limits.steering - z.phi) / h);
        input.eta = std::clamp(input.eta, -r_.limits.rate, r_.limits.rate);
        addVariable(-r_.limits.acceleration, r_.limits.acceleration, input.a);
        addVariable(-r_.limits.rate, r_.limits.rate, input.eta);
        z = AdvanceBicycle(z, input, h, r_.limits.vehicle.wheelbase);
        // Bounding only the seed leaves the NLP to enforce its dynamics.
        z.v = g * std::clamp(g * z.v, 0.0, cap);
        previous = input;
      }
    }
    if (!addPairs() || !addCheckpoints()) return false;
    if (linear_) {
      for (int j = 0; j < n_; ++j) {
        affine_.push_back(linearize(r_.reference[j], r_.grid.step(j)));
        affine_half_.push_back(linearize(r_.reference[j], 0.5 * r_.grid.step(j)));
      }
    }
    describeRows();
    describeHessian();
    return Clock::now() < r_.deadline;
  }

  NmpcResult result;
  std::vector<double> solution;

 private:
  AffineDynamics linearize(const ReferenceSample& ref, double step) const {
    AffineDynamics model;
    Eigen::Matrix<double, 7, 1> center;
    center << Vector(ref.state), Vector(ref.input);
    const auto estimate = Rk4(Vector(ref.state), Vector(ref.input), step,
                              r_.limits.vehicle.wheelbase, &model.jacobian);
    model.offset = estimate - model.jacobian * center;
    return model;
  }

  StateVector dynamics(const Number* values, double step, const AffineDynamics* affine,
                       DynamicsJacobian* derivative) const {
    if (affine) {
      if (derivative) *derivative = affine->jacobian;
      return affine->jacobian * Eigen::Map<const Eigen::Matrix<double, 7, 1>>(values) + affine->offset;
    }
    return Rk4(Eigen::Map<const StateVector>(values), Eigen::Map<const InputVector>(values + 5),
               step, r_.limits.vehicle.wheelbase, derivative);
  }

  Index state(int branch, int j) const { return branch * stride_ + 7 * j; }
  Index input(int branch, int j) const { return state(branch, j) + 5; }
  const Corridor& corridor(int b, int j) const { return corridors_[b * (n_ + 1) + j]; }

  void addVariable(double lo, double hi, double seed) {
    lower_.push_back(lo);
    upper_.push_back(hi);
    seed_.push_back(std::clamp(seed, lo, hi));
  }

  void fixVariable(Index i, double value) { lower_[i] = upper_[i] = seed_[i] = value; }

  bool addPairs() {
    const auto& obstacles = r_.env.scene->obstacles();
    const double radius = Radius(r_.limits.vehicle);
    for (int b = 0; b < branches_; ++b) {
      const auto initial = b == 0 ? r_.actual : r_.artificial;
      for (int j = 1; j <= n_; ++j) {
        const auto& ref = r_.reference[j].state;
        const auto& c = corridor(b, j);
        const double trust = std::hypot(c.x, c.y) + 2.0 * radius * std::sin(std::min(kPi, c.heading) / 2.0);
        const double travel = std::min(r_.limits.speed(r_.gear) * r_.grid.times[j],
            std::abs(initial.v) * r_.grid.times[j] + 0.5 * r_.limits.acceleration * std::pow(r_.grid.times[j], 2));
        for (const auto& piece : obstacles) {
          if (Clock::now() >= r_.deadline) return false;
          if (piece.distanceTo({initial.x, initial.y}) > travel + radius + r_.env.required + 1e-5 ||
              piece.distanceTo({ref.x, ref.y}) > std::hypot(c.x, c.y) + radius + r_.env.required + 1e-5)
            continue;
          const auto anchor = obca::SignedDistance(ref.pose(), r_.limits.vehicle, piece);
          if (anchor.signed_distance > trust + r_.env.required + 1e-5) continue;
          addPair(state(b, j), piece, ref.pose());
        }
      }
    }
    return true;
  }

  void addPair(Index at, const obca::ConvexObstacle& piece, const Pose2d& anchor) {
    if (linear_) {
      addFixedPlanes(at, piece, anchor);
      return;
    }
    const Pose2d pose{seed_[at], seed_[at + 1], seed_[at + 2]};
    const auto cert = obca::SignedDistance(pose, r_.limits.vehicle, piece);
    const auto lambda = static_cast<Index>(seed_.size());
    for (double value : cert.lambda) addVariable(0.0, kBound, value);
    const auto mu = static_cast<Index>(seed_.size());
    for (double value : cert.mu) addVariable(0.0, kBound, value);
    pairs_.push_back({at, lambda, mu, &piece});
  }

  void addFixedPlanes(Index at, const obca::ConvexObstacle& piece, const Pose2d& anchor) {
    const auto cert = obca::SignedDistance(anchor, r_.limits.vehicle, piece);
    Eigen::Vector2d normal = Eigen::Vector2d::Zero();
    double support = 0.0;
    for (std::size_t i = 0; i < cert.lambda.size(); ++i) {
      normal += cert.lambda[i] * piece.faces()[i].normal;
      support += cert.lambda[i] * piece.faces()[i].offset;
    }
    const double norm = normal.norm();
    if (!std::isfinite(norm) || norm <= 1e-10) return;
    normal /= norm;
    support /= norm;
    // Use the same separating direction across the QP tick. Bound the
    // heading Taylor remainder for each corner over the constrained interval.
    const double window = 0.09;
    lower_[at + 2] = std::max(lower_[at + 2], anchor.theta - window);
    upper_[at + 2] = std::min(upper_[at + 2], anchor.theta + window);
    seed_[at + 2] = std::clamp(seed_[at + 2], lower_[at + 2], upper_[at + 2]);
    const double angle_range = std::max(std::abs(lower_[at + 2] - anchor.theta),
                                        std::abs(upper_[at + 2] - anchor.theta));
    const Eigen::Vector2d ex{std::cos(anchor.theta), std::sin(anchor.theta)}, ey{-ex.y(), ex.x()};
    for (double x : {-rear_, front_}) {
      for (double y : {-half_, half_}) {
        const Eigen::Vector2d corner = x * ex + y * ey;
        const double slope = normal.dot(Eigen::Vector2d{-corner.y(), corner.x()});
        const double error = 0.5 * corner.norm() * angle_range * angle_range;
        const double bound = support + r_.env.required + 3e-4 - normal.dot(corner) +
            slope * anchor.theta + error;
        planes_.push_back({at, {normal.x(), normal.y(), slope}, bound});
      }
    }
  }

  bool addCheckpoints() {
    const auto& pieces = r_.env.scene->obstacles();
    const auto& bounds = r_.env.scene->bounds();
    const double radius = Radius(r_.limits.vehicle);
    // Add within-step poses in narrow parts of the reference corridor.
    // The independent verifier still covers every interval and obstacle.
    for (int j = 0; j < n_; ++j) {
      const auto& a = r_.reference[j].state;
      const auto& b = r_.reference[j + 1].state;
      const Pose2d middle{0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.theta + b.theta)};
      std::vector<const obca::ConvexObstacle*> near;
      for (const auto& piece : pieces) {
        if (Clock::now() >= r_.deadline) return false;
        const double threshold = r_.env.required + 0.12;
        if (piece.distanceTo({middle.x, middle.y}) <= radius + threshold &&
            obca::SignedDistance(middle, r_.limits.vehicle, piece).signed_distance <= threshold)
          near.push_back(&piece);
      }
      if (near.empty()) continue;
      for (int branch = 0; branch < branches_; ++branch) {
        const Index origin = state(branch, j);
        const Index at = static_cast<Index>(seed_.size());
        const auto pose = Rk4(Eigen::Map<const StateVector>(seed_.data() + origin),
            Eigen::Map<const InputVector>(seed_.data() + origin + 5), 0.5 * r_.grid.step(j),
            r_.limits.vehicle.wheelbase);
        addVariable(bounds.xmin, bounds.xmax, pose[0]);
        addVariable(bounds.ymin, bounds.ymax, pose[1]);
        addVariable(-kBound, kBound, pose[2]);
        checkpoints_.push_back({origin, at});
        for (const auto* piece : near) addPair(at, *piece, middle);
      }
    }
    return true;
  }

  void describeRows() {
    const auto add = [&](double lo, double hi, std::vector<Index> columns, RowKind kind = RowKind::Other) {
      nnz_ += columns.size();
      rows_.push_back({lo, hi, std::move(columns), kind});
    };
    for (int b = 0; b < branches_; ++b) {
      for (int j = 0; j < n_; ++j) {
        const auto at = state(b, j);
        const auto dynamic = b == 0 ? RowKind::Actual : RowKind::Artificial;
        for (int k = 0; k < 5; ++k) {
          if (k < 2) add(0, 0, {at + k, at + 2, at + 3, at + 4, at + 5, at + 6, at + 7 + k}, dynamic);
          else if (k == 2) add(0, 0, {at + 2, at + 3, at + 4, at + 5, at + 6, at + 9}, dynamic);
          else add(0, 0, {at + k, at + k + 2, at + k + 7}, dynamic);
        }
        const double delta = r_.config.jerk * r_.grid.jerkInterval(j);
        add(-delta, delta, j == 0 ? std::vector<Index>{at + 5} : std::vector<Index>{at + 5, at - 2}, RowKind::Jerk);
        const auto& c = corridor(b, j + 1);
        add(-c.x, c.x, {at + 7, at + 8});
        add(-c.y, c.y, {at + 7, at + 8});
        if (c.gate) add(-kBound, r_.gate->overshoot, {at + 7, at + 8});
      }
    }
    for (const auto& point : checkpoints_) {
      const auto at = point.origin;
      const auto dynamic = at < stride_ ? RowKind::Actual : RowKind::Artificial;
      for (Index k = 0; k < 2; ++k)
        add(0, 0, {at + k, at + 2, at + 3, at + 4, at + 5, at + 6, point.state + k}, dynamic);
      add(0, 0, {at + 2, at + 3, at + 4, at + 5, at + 6, point.state + 2}, dynamic);
    }
    for (const auto& p : planes_) add(p.lower, kBound, {p.state, p.state + 1, p.state + 2}, RowKind::Collision);
    for (const auto& pair : pairs_) {
      std::vector<Index> gap{pair.state, pair.state + 1}, x{pair.state + 2, pair.mu, pair.mu + 2};
      std::vector<Index> y{pair.state + 2, pair.mu + 1, pair.mu + 3}, norm;
      for (std::size_t i = 0; i < pair.obstacle->faces().size(); ++i) {
        const auto col = pair.lambda + static_cast<Index>(i);
        gap.push_back(col);
        x.push_back(col);
        y.push_back(col);
        norm.push_back(col);
      }
      for (Index i = 0; i < 4; ++i) gap.push_back(pair.mu + i);
      add(r_.env.required + 3e-4, kBound, std::move(gap), RowKind::Collision);
      add(0, 0, std::move(x), RowKind::Collision);
      add(0, 0, std::move(y), RowKind::Collision);
      add(-kBound, 1.0, std::move(norm), RowKind::Collision);
    }
  }

  struct QuadraticTerm {
    std::vector<std::pair<Index, double>> factors;
    double target, weight;
  };

  void describeObjective() {
    const double near = std::clamp(1.0 - r_.remaining / r_.config.approach_distance, 0.0, 1.0);
    double stage_weight = 1.0;
    const auto term = [&](Index a, Index b, double target, double weight) {
      QuadraticTerm t{{{a, 1.0}}, target, weight * stage_weight};
      if (b >= 0) t.factors.emplace_back(b, -1.0);
      terms_.push_back(std::move(t));
    };
    const auto position = [&](Index a, Index b, const BicycleState& ref,
                              const Eigen::Vector2d& axis, double weight) {
      QuadraticTerm t{{{a, axis.x()}, {a + 1, axis.y()}}, 0.0, weight * stage_weight};
      if (b >= 0) {
        t.factors.emplace_back(b, -axis.x());
        t.factors.emplace_back(b + 1, -axis.y());
      } else t.target = ref.x * axis.x() + ref.y * axis.y();
      terms_.push_back(std::move(t));
    };
    const auto state_error = [&](Index a, Index b, const BicycleState& ref,
                                  const Corridor& c, bool tracking) {
      const auto ref_vec = Vector(ref);
      position(a, b, ref, c.along, (tracking ? 5.0 : 9.0) * (1.0 + near) / (0.25 * 0.25));
      position(a, b, ref, c.lateral, (tracking ? 15.0 : 25.0) * (1.0 + near) / (0.12 * 0.12));
      const std::array<double, 3> weights{
          (tracking ? 10.0 : 15.0) * (1.0 + near) / (0.12 * 0.12),
          (tracking ? 4.0 : 5.0) / (0.30 * 0.30),
          (tracking ? 1.0 : 2.0) / (0.25 * 0.25)};
      for (Index k = 2; k < 5; ++k)
        term(a + k, b < 0 ? -1 : b + k, b < 0 ? ref_vec[k] : 0.0, weights[k - 2]);
    };
    for (int j = 0; j < n_; ++j) {
      stage_weight = r_.grid.step(j) / r_.config.period;
      const auto& ref = r_.reference[j];
      const auto actual = state(0, j);
      const auto artificial = branches_ == 2 ? state(1, j) : actual;
      const auto& c = corridor(0, j);
      state_error(artificial, -1, ref.state, c, false);
      if (branches_ == 2) state_error(actual, artificial, ref.state, c, true);
      for (int k = 0; k < 2; ++k) {
        const double scale = k == 0 ? 0.36 : 0.25;
        const auto a = actual + 5 + k, b = artificial + 5 + k;
        term(b, -1, k == 0 ? ref.input.a : ref.input.eta, 0.8 / scale);
        if (branches_ == 2) term(a, b, 0.0, 1.0 / scale);
        term(a, j ? a - 7 : -1, j ? 0.0 : Vector(r_.previous)[k], (k == 0 ? 1.0 : 2.0) / scale);
        if (branches_ == 2)
          term(b, j ? b - 7 : -1, j ? 0.0 : Vector(r_.previous_artificial)[k],
               (k == 0 ? 0.4 : 0.6) / scale);
      }
    }
  }

  double objective(const Number* x, Number* grad) const {
    if (grad) std::fill_n(grad, seed_.size(), 0.0);
    double value = 0.0;
    for (const auto& term : terms_) {
      double error = -term.target;
      for (const auto& [col, coef] : term.factors) error += coef * x[col];
      value += term.weight * error * error;
      if (grad) {
        for (const auto& [col, coef] : term.factors)
          grad[col] += 2.0 * term.weight * error * coef;
      }
    }
    return value;
  }

  template <class Add>
  void constraintHessian(const Number* x, const Number* lambda, Add add) const {
    if (linear_) return;
    Index row = 0;
    const auto dynamics = [&](Index at, double step) {
      Eigen::Matrix<double, 5, 5> hess = Eigen::Matrix<double, 5, 5>::Zero();
      if (x) {
        const Eigen::Map<const StateVector> z(x + at);
        const Eigen::Map<const InputVector> u(x + at + 5);
        hess = WeightedRk4Hessian(z, u, step, r_.limits.vehicle.wheelbase,
                                  Eigen::Map<const Eigen::Vector3d>(lambda + row));
      }
      for (Index i = 0; i < 5; ++i)
        for (Index k = 0; k <= i; ++k) add(at + 2 + i, at + 2 + k, hess(i, k));
    };
    for (int b = 0; b < branches_; ++b) {
      for (int j = 0; j < n_; ++j) {
        dynamics(state(b, j), r_.grid.step(j));
        row += corridor(b, j + 1).gate ? 9 : 8;
      }
    }
    for (const auto& point : checkpoints_) {
      dynamics(point.origin, 0.5 * r_.grid.step((point.origin % stride_) / 7));
      row += 3;
    }
    for (const auto& pair : pairs_) {
      const auto& faces = pair.obstacle->faces();
      const double theta = x ? x[pair.state + 2] : 0.0;
      const Eigen::Vector2d forward{std::cos(theta), std::sin(theta)}, left{-forward.y(), forward.x()};
      const double gap = x ? lambda[row] : 0.0;
      const double balance_x = x ? lambda[row + 1] : 0.0;
      const double balance_y = x ? lambda[row + 2] : 0.0;
      const double norm = x ? lambda[row + 3] : 0.0;
      Eigen::Vector2d normal = Eigen::Vector2d::Zero();
      for (std::size_t i = 0; i < faces.size(); ++i) {
        const auto& n = faces[i].normal;
        if (x) normal += x[pair.lambda + i] * n;
        const Index li = pair.lambda + static_cast<Index>(i);
        add(li, pair.state, gap * n.x());
        add(li, pair.state + 1, gap * n.y());
        add(li, pair.state + 2, (balance_x * left - balance_y * forward).dot(n));
        for (std::size_t k = 0; k <= i; ++k)
          add(li, pair.lambda + static_cast<Index>(k), 2.0 * norm * n.dot(faces[k].normal));
      }
      add(pair.state + 2, pair.state + 2, -(balance_x * forward + balance_y * left).dot(normal));
      row += 4;
    }
  }

  void describeHessian() {
    describeObjective();
    std::map<std::pair<Index, Index>, Index> index;
    const auto slot = [&](Index a, Index b) {
      const std::pair<Index, Index> key{std::max(a, b), std::min(a, b)};
      const auto result = index.emplace(key, static_cast<Index>(hess_pattern_.size()));
      if (result.second) {
        hess_pattern_.push_back(key);
        objective_hessian_.push_back(0.0);
      }
      return result.first->second;
    };
    for (const auto& term : terms_) {
      for (std::size_t i = 0; i < term.factors.size(); ++i) {
        const auto [a, ca] = term.factors[i];
        for (std::size_t j = 0; j <= i; ++j) {
          const auto [b, cb] = term.factors[j];
          const auto k = slot(a, b);
          objective_hessian_[k] += 2.0 * term.weight * ca * cb;
        }
      }
    }
    constraintHessian(nullptr, nullptr, [&](Index a, Index b, double) {
      constraint_hessian_slots_.push_back(slot(a, b));
    });
  }

  bool eval_h(Index, const Number* x, bool, Number objective_factor, Index, const Number* lambda,
              bool, Index, Index* row, Index* col, Number* values) override {
    if (!values) {
      for (std::size_t i = 0; i < hess_pattern_.size(); ++i) {
        row[i] = hess_pattern_[i].first;
        col[i] = hess_pattern_[i].second;
      }
    } else {
      for (std::size_t i = 0; i < hess_pattern_.size(); ++i)
        values[i] = objective_factor * objective_hessian_[i];
      std::size_t k = 0;
      constraintHessian(x, lambda, [&](Index, Index, double value) {
        values[constraint_hessian_slots_[k++]] += value;
      });
    }
    return true;
  }

  void constraints(const Number* x, Number* g, Number* jac) const {
    Index row = 0, col = 0;
    const auto emit = [&](double value, std::initializer_list<double> derivatives) {
      if (g) g[row++] = value;
      if (jac) {
        std::copy(derivatives.begin(), derivatives.end(), jac + col);
        col += derivatives.size();
      }
    };
    for (int b = 0; b < branches_; ++b) {
      const auto prev = b == 0 ? r_.previous : r_.previous_artificial;
      for (int j = 0; j < n_; ++j) {
        const auto at = state(b, j);
        DynamicsJacobian d = DynamicsJacobian::Zero();
        const double h = r_.grid.step(j);
        const auto z = dynamics(x + at, h, linear_ ? &affine_[j] : nullptr, jac ? &d : nullptr);
        for (int k = 0; k < 2; ++k)
          emit(z[k] - x[at + 7 + k], {1, d(k, 2), d(k, 3), d(k, 4), d(k, 5), d(k, 6), -1});
        emit(z[2] - x[at + 9], {1, d(2, 3), d(2, 4), d(2, 5), d(2, 6), -1});
        emit(z[3] - x[at + 10], {1, h, -1});
        emit(z[4] - x[at + 11], {1, h, -1});
        if (j == 0) emit(x[at + 5] - prev.a, {1});
        else emit(x[at + 5] - x[at - 2], {1, -1});
        const auto& c = corridor(b, j + 1);
        const auto& ref = r_.reference[j + 1].state;
        const Eigen::Vector2d delta{x[at + 7] - ref.x, x[at + 8] - ref.y};
        emit(c.along.dot(delta), {c.along.x(), c.along.y()});
        emit(c.lateral.dot(delta), {c.lateral.x(), c.lateral.y()});
        if (c.gate) {
          const Eigen::Vector2d axis = Sign(r_.gear) *
              Eigen::Vector2d(std::cos(r_.gate->end.theta), std::sin(r_.gate->end.theta));
          emit(axis.dot(Eigen::Vector2d(x[at + 7] - r_.gate->end.x, x[at + 8] - r_.gate->end.y)),
               {axis.x(), axis.y()});
        }
      }
    }
    for (const auto& point : checkpoints_) {
      const auto at = point.origin;
      DynamicsJacobian d = DynamicsJacobian::Zero();
      const auto j = (at % stride_) / 7;
      const auto z = dynamics(x + at, 0.5 * r_.grid.step(j), linear_ ? &affine_half_[j] : nullptr,
                              jac ? &d : nullptr);
      for (int k = 0; k < 2; ++k)
        emit(z[k] - x[point.state + k], {1, d(k, 2), d(k, 3), d(k, 4), d(k, 5), d(k, 6), -1});
      emit(z[2] - x[point.state + 2], {1, d(2, 3), d(2, 4), d(2, 5), d(2, 6), -1});
    }
    for (const auto& p : planes_) {
      emit(p.normal.dot(Eigen::Map<const Eigen::Vector3d>(x + p.state)),
           {p.normal.x(), p.normal.y(), p.normal.z()});
    }
    const Eigen::Vector4d body{front_, half_, rear_, half_};
    for (const auto& pair : pairs_) {
      const auto& faces = pair.obstacle->faces();
      const Eigen::Vector2d p{x[pair.state], x[pair.state + 1]};
      const double theta = x[pair.state + 2];
      const Eigen::Vector2d forward{std::cos(theta), std::sin(theta)}, left{-forward.y(), forward.x()};
      const Eigen::Map<const Eigen::Vector4d> mu(x + pair.mu);
      Eigen::Vector2d normal = Eigen::Vector2d::Zero();
      double gap = -body.dot(mu);
      for (std::size_t i = 0; i < faces.size(); ++i) {
        normal += x[pair.lambda + i] * faces[i].normal;
        gap += x[pair.lambda + i] * (faces[i].normal.dot(p) - faces[i].offset);
      }
      if (g) {
        g[row++] = gap;
        g[row++] = mu[0] - mu[2] + forward.dot(normal);
        g[row++] = mu[1] - mu[3] + left.dot(normal);
        g[row++] = normal.squaredNorm();
      }
      if (jac) {
        jac[col++] = normal.x();
        jac[col++] = normal.y();
        for (const auto& face : faces) jac[col++] = face.normal.dot(p) - face.offset;
        for (const double value : body) jac[col++] = -value;
        jac[col++] = left.dot(normal);
        jac[col++] = 1;
        jac[col++] = -1;
        for (const auto& face : faces) jac[col++] = forward.dot(face.normal);
        jac[col++] = -forward.dot(normal);
        jac[col++] = 1;
        jac[col++] = -1;
        for (const auto& face : faces) jac[col++] = left.dot(face.normal);
        for (const auto& face : faces) jac[col++] = 2.0 * normal.dot(face.normal);
      }
    }
  }

  bool get_nlp_info(Index& n, Index& m, Index& nnz, Index& hess, IndexStyleEnum& style) override {
    n = seed_.size();
    m = rows_.size();
    nnz = nnz_;
    hess = hess_pattern_.size();
    style = C_STYLE;
    return true;
  }

  bool get_bounds_info(Index n, Number* xl, Number* xu, Index m, Number* gl, Number* gu) override {
    std::copy_n(lower_.begin(), n, xl);
    std::copy_n(upper_.begin(), n, xu);
    for (Index i = 0; i < m; ++i) {
      gl[i] = rows_[i].lower;
      gu[i] = rows_[i].upper;
    }
    return true;
  }

  bool get_starting_point(Index n, bool init_x, Number* x, bool init_z, Number*, Number*,
                          Index, bool init_lambda, Number*) override {
    if (!init_x || init_z || init_lambda) return false;
    std::copy_n(seed_.begin(), n, x);
    return true;
  }

  bool eval_f(Index, const Number* x, bool, Number& obj) override {
    obj = objective(x, nullptr);
    return std::isfinite(obj);
  }

  bool eval_grad_f(Index, const Number* x, bool, Number* grad) override {
    objective(x, grad);
    return true;
  }

  bool eval_g(Index, const Number* x, bool, Index, Number* g) override {
    constraints(x, g, nullptr);
    return true;
  }

  bool eval_jac_g(Index, const Number* x, bool, Index, Index, Index* row, Index* col,
                  Number* values) override {
    if (values) constraints(x, nullptr, values);
    else {
      Index at = 0;
      for (std::size_t i = 0; i < rows_.size(); ++i) {
        for (const auto j : rows_[i].columns) {
          row[at] = i;
          col[at++] = j;
        }
      }
    }
    return true;
  }

  bool intermediate_callback(Ipopt::AlgorithmMode, Index iter, Number, Number, Number, Number,
                           Number, Number, Number, Number, Index, const Ipopt::IpoptData*,
                           Ipopt::IpoptCalculatedQuantities*) override {
    result.iterations = iter;
    result.timed_out = Clock::now() >= r_.deadline;
    return !result.timed_out;
  }

  void finalize_solution(Ipopt::SolverReturn, Index n, const Number* x, const Number*, const Number*,
                         Index, const Number*, const Number*, Number, const Ipopt::IpoptData*,
                         Ipopt::IpoptCalculatedQuantities*) override {
    if (x) solution.assign(x, x + n);
  }

 public:
  void assess() {
    result.warm_started = !r_.warm_actual.u.empty();
    result.timed_out = result.timed_out || Clock::now() >= r_.deadline;
    if (result.timed_out || solution.size() != seed_.size()) return;
    const auto check = [](double x, double lo, double hi) {
      return std::isfinite(x) && x >= lo - kResidual && x <= hi + kResidual;
    };
    for (std::size_t i = 0; i < solution.size(); ++i)
      if (!check(solution[i], lower_[i], upper_[i])) return;
    std::vector<double> g(rows_.size());
    constraints(solution.data(), g.data(), nullptr);
    bool valid = true;
    for (std::size_t i = 0; i < g.size(); ++i) {
      const auto& row = rows_[i];
      valid = check(g[i], row.lower, row.upper) && valid;
      if (!result.diagnostics) continue;
      auto& d = *result.diagnostics;
      const double violation = std::isfinite(g[i]) ? std::max({0.0, row.lower - g[i], g[i] - row.upper}) :
          std::numeric_limits<double>::infinity();
      switch (row.kind) {
        case RowKind::Actual: d.actual_dynamics_residual = std::max(d.actual_dynamics_residual, violation); break;
        case RowKind::Artificial: d.artificial_dynamics_residual = std::max(d.artificial_dynamics_residual, violation); break;
        case RowKind::Collision:
          d.collision_constraint_violation = std::max(d.collision_constraint_violation, violation);
          ++d.collision_constraints;
          break;
        case RowKind::Jerk: d.jerk_violation = std::max(d.jerk_violation, violation); break;
        case RowKind::Other: break;
      }
    }
    if (!valid) return;
    for (int b = 0; b < branches_; ++b) {
      auto& branch = b == 0 ? result.actual : result.artificial;
      for (int j = 0; j <= n_; ++j) {
        const StateVector z = Eigen::Map<const StateVector>(solution.data() + state(b, j));
        branch.z.push_back(StateOf(z));
        if (j < n_) branch.u.push_back({solution[input(b, j)], solution[input(b, j) + 1]});
      }
    }
    if (linear_) {
      // The release gate always verifies the actual nonlinear plant rollout.
      auto& branch = result.actual;
      branch.z.front() = r_.actual;
      for (std::size_t j = 0; j < branch.u.size(); ++j)
        branch.z[j + 1] = AdvanceBicycle(branch.z[j], branch.u[j], r_.grid.step(j), r_.limits.vehicle.wheelbase);
    }
    result.feasible = true;
  }

 private:
  NmpcRequest r_;
  int n_, stride_, branches_;
  bool linear_;
  double half_, front_, rear_;
  std::vector<double> lower_, upper_, seed_;
  std::vector<Corridor> corridors_;
  std::vector<Row> rows_;
  std::vector<Pair> pairs_;
  std::vector<Plane> planes_;
  std::vector<AffineDynamics> affine_, affine_half_;
  std::vector<Checkpoint> checkpoints_;
  std::vector<QuadraticTerm> terms_;
  std::vector<std::pair<Index, Index>> hess_pattern_;
  std::vector<Index> constraint_hessian_slots_;
  std::vector<double> objective_hessian_;
  Index nnz_ = 0;
};

}  // namespace

NmpcResult SolveNmpc(NmpcRequest request) {
  const auto deadline = request.deadline;
  const int iterations = request.config.max_iterations;
  const bool qp = request.config.mode == NmpcMode::LtvQp;
  Ipopt::SmartPtr<Problem> problem = new Problem(std::move(request));
  const auto start = Clock::now();
  if (!problem->setup()) {
    problem->result.timed_out = Clock::now() >= deadline;
    return problem->result;
  }
  if (problem->result.diagnostics) problem->result.diagnostics->assembly_seconds = Seconds(Clock::now() - start);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  auto& opts = *app->Options();
  opts.SetIntegerValue("print_level", 0);
  opts.SetStringValue("sb", "yes");
  opts.SetStringValue("option_file_name", "");
  opts.SetStringValue("mu_strategy", "adaptive");
  if (qp) {
    opts.SetStringValue("jac_c_constant", "yes");
    opts.SetStringValue("jac_d_constant", "yes");
    opts.SetStringValue("hessian_constant", "yes");
  }
  opts.SetNumericValue("bound_relax_factor", 0.0);
  opts.SetNumericValue("tol", 5e-5);
  opts.SetNumericValue("acceptable_tol", 5e-3);
  opts.SetNumericValue("acceptable_constr_viol_tol", 1e-5);
  opts.SetIntegerValue("acceptable_iter", 2);
  opts.SetIntegerValue("max_iter", iterations);
  const double budget = Seconds(deadline - Clock::now());
  if (budget <= 0.0) {
    problem->result.timed_out = true;
    return problem->result;
  }
  opts.SetNumericValue("max_cpu_time", budget);
  if (Ipopt::IsValid(app->RegOptions()->GetOption("max_wall_time"))) opts.SetNumericValue("max_wall_time", budget);
  auto status = app->Initialize();
  if (status == Ipopt::Solve_Succeeded) status = app->OptimizeTNLP(problem);
  problem->result.status = static_cast<int>(status);
  problem->assess();
  return std::move(problem->result);
}

}  // namespace planning_control::control::detail
