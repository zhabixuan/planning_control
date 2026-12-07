#include "tracking_internal.hpp"

namespace planning_control::control::detail {
namespace {

StateVector Derivative(const StateVector& z, const InputVector& u, double wheelbase,
                       DynamicsJacobian* jacobian) {
  const double c = std::cos(z[2]), s = std::sin(z[2]), tangent = std::tan(z[4]);
  if (jacobian) {
    jacobian->setZero();
    (*jacobian)(0, 2) = -z[3] * s;
    (*jacobian)(0, 3) = c;
    (*jacobian)(1, 2) = z[3] * c;
    (*jacobian)(1, 3) = s;
    (*jacobian)(2, 3) = tangent / wheelbase;
    (*jacobian)(2, 4) = z[3] * (1.0 + tangent * tangent) / wheelbase;
    (*jacobian)(3, 5) = (*jacobian)(4, 6) = 1.0;
  }
  return {z[3] * c, z[3] * s, z[3] * tangent / wheelbase, u[0], u[1]};
}

}  // namespace

StateVector Rk4(const StateVector& z, const InputVector& u, double h, double wheelbase,
                DynamicsJacobian* jacobian) {
  DynamicsJacobian j1, j2, j3, j4;
  const auto k1 = Derivative(z, u, wheelbase, jacobian ? &j1 : nullptr);
  const auto k2 = Derivative(z + (0.5 * h) * k1, u, wheelbase, jacobian ? &j2 : nullptr);
  const auto k3 = Derivative(z + (0.5 * h) * k2, u, wheelbase, jacobian ? &j3 : nullptr);
  const auto k4 = Derivative(z + h * k3, u, wheelbase, jacobian ? &j4 : nullptr);
  if (jacobian) {
    j2 += (0.5 * h * j2.leftCols<5>() * j1).eval();
    j3 += (0.5 * h * j3.leftCols<5>() * j2).eval();
    j4 += (h * j4.leftCols<5>() * j3).eval();
    *jacobian = DynamicsJacobian::Identity() + (h / 6.0) * (j1 + 2 * j2 + 2 * j3 + j4);
  }
  StateVector next = z + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4);
  next[3] = z[3] + h * u[0];
  next[4] = z[4] + h * u[1];
  return next;
}

Eigen::Matrix<double, 5, 5> WeightedRk4Hessian(
    const StateVector& z, const InputVector& u, double h, double wheelbase,
    const Eigen::Vector3d& weights) {
  // Differentiate the same RK4 stage chain twice. Only theta, v, phi, a and
  // eta can enter the nonlinear terms, so the local Hessian is 5 by 5.
  using Matrix = Eigen::Matrix<double, 5, 5>;
  struct Stage {
    StateVector value;
    Matrix d;
    std::array<Matrix, 3> dd;
  };
  Matrix state_d = Matrix::Zero();
  state_d(2, 0) = state_d(3, 1) = state_d(4, 2) = 1.0;
  const auto stage = [&](double step, const Stage* from) {
    const StateVector state = from ? (z + step * from->value).eval() : z;
    Matrix sensitivity = state_d;
    if (from) sensitivity += step * from->d;
    DynamicsJacobian local;
    Stage out;
    out.value = Derivative(state, u, wheelbase, &local);
    out.d = local.leftCols<5>() * sensitivity;
    out.d.rightCols<2>() += local.rightCols<2>();
    const auto theta = sensitivity.row(2).transpose();
    const auto speed = sensitivity.row(3).transpose();
    const auto steer = sensitivity.row(4).transpose();
    const double c = std::cos(state[2]), s = std::sin(state[2]), tangent = std::tan(state[4]);
    const double curvature_rate = (1.0 + tangent * tangent) / wheelbase;
    const Matrix theta_speed = theta * speed.transpose() + speed * theta.transpose();
    out.dd[0] = -state[3] * c * (theta * theta.transpose()) - s * theta_speed;
    out.dd[1] = -state[3] * s * (theta * theta.transpose()) + c * theta_speed;
    out.dd[2] = curvature_rate * (speed * steer.transpose() + steer * speed.transpose()) +
        2.0 * state[3] * tangent * curvature_rate * (steer * steer.transpose());
    // The initial-state Hessian is zero and v, phi remain affine.
    if (from) {
      for (int i = 0; i < 3; ++i) out.dd[i] += step * local(i, 2) * from->dd[2];
    }
    return out;
  };
  const auto a = stage(0, nullptr);
  const auto b = stage(h / 2, &a);
  const auto c = stage(h / 2, &b);
  const auto d = stage(h, &c);
  Matrix weighted = Matrix::Zero();
  for (int i = 0; i < 3; ++i)
    weighted += (h / 6.0 * weights[i]) * (a.dd[i] + 2 * b.dd[i] + 2 * c.dd[i] + d.dd[i]);
  return weighted;
}

Limits MakeLimits(const TrackingConfig& c, const PlanContext& context) {
  const auto& v = context.vehicle;
  return {v, std::min(c.forward_speed, v.max_velocity),
          std::min(c.reverse_speed, context.options.reverse_speed_limit),
          std::min(c.acceleration, v.max_acceleration), std::min(c.steering, v.max_steering),
          std::min(c.steering_rate, v.max_steering_rate), c.braking};
}

double Radius(const VehicleParameters& v) {
  return std::hypot(std::max(v.rear_overhang, v.wheelbase + v.front_overhang), v.width / 2);
}

bool ValidBox(const AxisAlignedBox& b) {
  return std::isfinite(b.xmin) && std::isfinite(b.xmax) && std::isfinite(b.ymin) &&
      std::isfinite(b.ymax) && b.xmin < b.xmax && b.ymin < b.ymax;
}

}  // namespace planning_control::control::detail

namespace planning_control::control {

BicycleState AdvanceBicycle(BicycleState z, BicycleInput u, double duration, double wheelbase) {
  return detail::StateOf(detail::Rk4(detail::Vector(z), detail::Vector(u), duration, wheelbase));
}

}  // namespace planning_control::control
