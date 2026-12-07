#include "tracking_internal.hpp"

namespace planning_control::control::detail {
namespace {

constexpr double kSpacing = 0.04;
constexpr double kArcEpsilon = 1e-8;

const Arc& ArcAt(const Segment& segment, double progress) {
  const auto it = std::lower_bound(segment.arcs.begin(), segment.arcs.end(), progress,
      [](const Arc& arc, double s) { return arc.s1 < s; });
  return it == segment.arcs.end() ? segment.arcs.back() : *it;
}

Pose2d PoseAt(const Segment& segment, double progress) {
  const auto& arc = ArcAt(segment, progress);
  const double distance = Sign(segment.gear) * (progress - arc.s0);
  const double half_turn = 0.5 * arc.curvature * distance;
  const double chord = distance * (std::abs(half_turn) < 1e-8 ?
      1.0 - half_turn * half_turn / 6.0 : std::sin(half_turn) / half_turn);
  const double mid = arc.origin.theta + half_turn;
  return {arc.origin.x + chord * std::cos(mid), arc.origin.y + chord * std::sin(mid),
          arc.origin.theta + 2.0 * half_turn};
}

void RetimeSpeed(std::vector<ReferenceKnot>& knots, const TrackingConfig& c, const Limits& limits) {
  knots.front().t = 0.0;
  for (std::size_t i = 1; i < knots.size(); ++i) {
    const auto& a = knots[i - 1];
    auto& b = knots[i];
    b.q = std::min(b.q, std::sqrt(a.q * a.q +
        2.0 * std::min(c.reference_acceleration, limits.acceleration) * (b.s - a.s)));
  }
  for (std::size_t i = knots.size() - 1; i > 0; --i) {
    auto& a = knots[i - 1];
    const auto& b = knots[i];
    a.q = std::min(a.q, std::sqrt(b.q * b.q +
        2.0 * std::min(c.reference_braking, limits.acceleration) * (b.s - a.s)));
  }
  for (std::size_t i = 1; i < knots.size(); ++i) {
    const auto& a = knots[i - 1];
    auto& b = knots[i];
    if (a.q + b.q <= 0.0) throw std::invalid_argument("zero speed envelope inside a moving segment");
    b.t = a.t + 2.0 * (b.s - a.s) / (a.q + b.q);
    if (!std::isfinite(b.t) || b.t <= a.t)
      throw std::invalid_argument("invalid retimed interval");
  }
}

void Retime(Segment& segment, const TrackingConfig& c, const Limits& limits) {
  // Ramp between adjacent held controls in a local window on each side of a
  // moving knot. The windows never cross an explicit gear change.
  std::vector<std::pair<double, double>> steering;
  steering.emplace_back(0.0, segment.arcs.front().phi);
  std::vector<double> samples{0.0};
  for (std::size_t i = 0; i < segment.arcs.size(); ++i) {
    const auto& arc = segment.arcs[i];
    const double length = arc.s1 - arc.s0;
    const int count = std::max(2, static_cast<int>(std::ceil(length / kSpacing)));
    for (int j = 1; j < count; ++j) samples.push_back(arc.s0 + length * j / count);
    samples.push_back(arc.s1);
    if (i + 1 == segment.arcs.size() || arc.phi == segment.arcs[i + 1].phi) continue;
    const auto& next = segment.arcs[i + 1];
    const double left = arc.s1 - std::min(0.15, length * 0.45);
    const double right = arc.s1 + std::min(0.15, (next.s1 - next.s0) * 0.45);
    steering.emplace_back(left, arc.phi);
    steering.emplace_back(right, next.phi);
    samples.push_back(left);
    samples.push_back(right);
  }
  const double total = segment.arcs.back().s1;
  steering.emplace_back(total, segment.arcs.back().phi);
  std::sort(samples.begin(), samples.end());
  samples.erase(std::unique(samples.begin(), samples.end()), samples.end());
  std::size_t ramp = 0;
  for (const double s : samples) {
    while (ramp + 2 < steering.size() && steering[ramp + 1].first < s) ++ramp;
    const auto [sl, pl] = steering[ramp];
    const auto [sr, pr] = steering[ramp + 1];
    const auto& arc = ArcAt(segment, s);
    const double fraction = std::clamp((s - arc.s0) / (arc.s1 - arc.s0), 0.0, 1.0);
    const double plan_speed = std::sqrt((1.0 - fraction) * arc.q0 * arc.q0 + fraction * arc.q1 * arc.q1);
    const double phi = pl + (pr - pl) * (s - sl) / (sr - sl);
    double q = std::min(limits.speed(segment.gear), plan_speed);
    if (std::abs(arc.curvature) > 1e-12)
      q = std::min(q, std::sqrt(c.lateral_acceleration / std::abs(arc.curvature)));
    if (total - s < c.approach_distance) q = std::min(q, c.approach_speed);
    segment.knots.push_back({s, q, 0.0, phi, PoseAt(segment, s)});
  }
  auto& knots = segment.knots;
  knots.back().q = 0.0;
  for (std::size_t i = 1; i < knots.size(); ++i) {
    auto& a = knots[i - 1];
    auto& b = knots[i];
    const double delta = std::abs(b.phi - a.phi);
    if (delta > 1e-10) {
      const double limit = limits.rate * (b.s - a.s) / delta;
      a.q = std::min(a.q, limit);
      b.q = std::min(b.q, limit);
    }
  }
  RetimeSpeed(knots, c, limits);
  knots.back().pose = segment.end.pose();
}

}  // namespace

std::vector<Segment> BuildReference(const Trajectory& path, const std::vector<std::size_t>& switches,
                                    const TrackingConfig& config, const Limits& limits) {
  std::vector<double> heading;
  double theta = Wrap(path.front().theta);
  heading.push_back(theta);
  for (std::size_t i = 1; i < path.size(); ++i) {
    theta += Wrap(path[i].theta - theta);
    heading.push_back(theta);
  }
  std::vector<std::size_t> ends = switches;
  ends.push_back(path.size() - 1);
  std::vector<Segment> segments;
  std::size_t first = 0;
  for (const auto end : ends) {
    Segment segment;
    segment.end = StateOf(path[end]);
    segment.end.theta = heading[end];
    segment.end.v = 0.0;
    double progress = 0.0;
    for (std::size_t i = first; i < end; ++i) {
      const auto& p = path[i];
      const double h = path[i + 1].t - p.t;
      const double v1 = p.v + h * p.a;
      const double d = h * (p.v + 0.5 * h * p.a);
      const bool stationary = std::abs(d) < kArcEpsilon &&
          std::max(std::abs(p.v), std::abs(v1)) <= kNativeTolerance;
      if (stationary) continue;
      const Gear gear = d > 0.0 ? Gear::Forward : Gear::Reverse;
      const int g = Sign(gear);
      if ((segment.gear != Gear::Neutral && gear != segment.gear) ||
          (std::abs(d) < kArcEpsilon) || std::min({g * p.v, g * v1, g * path[i + 1].v}) < -kNativeTolerance)
        throw std::invalid_argument("velocity reverses outside a declared stop");
      segment.gear = gear;
      segment.arcs.push_back({progress, progress + std::abs(d),
          std::tan(p.phi) / limits.vehicle.wheelbase, std::max(0.0, g * p.v),
          std::max(0.0, g * v1), std::clamp(p.phi, -limits.steering, limits.steering),
          {p.x, p.y, heading[i]}});
      progress += std::abs(d);
    }
    if (segment.arcs.empty()) {
      if (!switches.empty() || PositionError(StateOf(path.front()), segment.end) > kNativeTolerance ||
          std::abs(Wrap(path.front().theta - segment.end.theta)) > kNativeTolerance)
        throw std::invalid_argument("declared gear segment has no motion");
      return {};
    }
    if (!segments.empty() && segments.back().gear == segment.gear)
      throw std::invalid_argument("gear does not change at declared stop");
    segment.entry_steer = segment.arcs.front().phi;
    segment.end.phi = segment.arcs.back().phi;
    Retime(segment, config, limits);
    segments.push_back(std::move(segment));
    first = end;
  }
  return segments;
}

bool ApplyStopEnvelope(Segment& segment, const Environment& environment, const Limits& limits,
                       const TrackingConfig& config, Clock::time_point deadline) {
  if (environment.scene->obstacles().empty()) return true;
  bool certified = true;
  const int g = Sign(segment.gear);
  for (auto& knot : segment.knots) {
    if (Clock::now() >= deadline) throw std::invalid_argument("stop envelope exceeded deadline");
    if (knot.q <= 1e-4) continue;
    const auto can_stop = [&](double q) {
      BicycleState start{knot.pose.x, knot.pose.y, knot.pose.theta, g * q, knot.phi};
      // Include a short intervention lead with held steering before braking.
      const std::vector<Motion> motions{{{}, config.period + 0.05},
          {{-g * limits.braking, 0.0}, q / limits.braking}};
      return VerifyMotion(environment, limits, start, motions, deadline).clear;
    };
    if (can_stop(knot.q)) continue;
    if (!can_stop(0.0)) {
      certified = false;
      knot.q = std::min(knot.q, 0.12);
      continue;
    }
    double lo = 0.0, hi = knot.q;
    for (int j = 0; j < 6; ++j) {
      const double mid = 0.5 * (lo + hi);
      if (can_stop(mid)) lo = mid;
      else hi = mid;
    }
    if (lo <= 1e-4) {
      certified = false;
      lo = std::min(knot.q, 0.04);
    }
    knot.q = lo;
  }
  RetimeSpeed(segment.knots, config, limits);
  return certified;
}

ReferenceSample Segment::atTime(double t) const {
  if (t >= duration()) return {end, {}, length()};
  t = std::max(0.0, t);
  const auto right = std::upper_bound(knots.begin(), knots.end(), t,
      [](double time, const ReferenceKnot& knot) { return time < knot.t; });
  const auto& b = *right;
  const auto& a = *(right - 1);
  const double h = b.t - a.t, dt = t - a.t, g = Sign(gear);
  const double rate = (b.phi - a.phi) / h;
  const double aq = (b.q - a.q) / h;
  const double s = std::clamp(a.s + dt * (a.q + 0.5 * dt * aq), a.s, b.s);
  const auto p = PoseAt(*this, s);
  return {{p.x, p.y, p.theta, g * (a.q + dt * aq), a.phi + dt * rate}, {g * aq, rate}, s};
}

double Segment::timeAt(double progress) const {
  if (progress <= 0.0) return 0.0;
  if (progress >= length()) return duration();
  const auto right = std::upper_bound(knots.begin(), knots.end(), progress,
      [](double s, const ReferenceKnot& knot) { return s < knot.s; });
  const auto& b = *right;
  const auto& a = *(right - 1);
  const double distance = progress - a.s;
  const double blend = distance / (b.s - a.s);
  const double q = std::sqrt((1.0 - blend) * a.q * a.q + blend * b.q * b.q);
  return a.t + 2.0 * distance / (a.q + q);
}

std::optional<double> Segment::project(const BicycleState& z, double progress,
                                       const TrackingConfig& c, bool capture) const {
  const double low = std::max(0.0, progress - 0.25);
  const double high = std::min(length(), progress + std::max(0.5, 2.0 * std::abs(z.v) * c.period));
  const double physical_high = capture ? high : std::min(high, progress + 0.025 +
      (std::abs(z.v) + c.acceleration * c.period) * c.period);
  const double expected = progress + std::abs(z.v) * c.period;
  auto first = std::lower_bound(knots.begin() + 1, knots.end(), low,
      [](const ReferenceKnot& knot, double s) { return knot.s < s; });
  double best = std::numeric_limits<double>::infinity();
  double match = progress;
  for (; first != knots.end() && (first - 1)->s <= high; ++first) {
    const auto& a = *(first - 1);
    const auto& b = *first;
    const double dx = b.pose.x - a.pose.x, dy = b.pose.y - a.pose.y;
    const double norm2 = dx * dx + dy * dy;
    if (norm2 == 0.0) continue;
    const double r = ((z.x - a.pose.x) * dx + (z.y - a.pose.y) * dy) / norm2;
    const double s = std::clamp(a.s + r * (b.s - a.s), std::max(a.s, low), std::min(b.s, high));
    const auto p = PoseAt(*this, s);
    const double xy = std::hypot(z.x - p.x, z.y - p.y);
    const double heading = std::abs(Wrap(z.theta - p.theta));
    if (xy > (capture ? 0.45 : 0.55) || heading > 0.50) continue;
    const double score = xy * xy + 0.20 * heading * heading + 0.03 * (s - expected) * (s - expected);
    if (score < best) {
      best = score;
      match = s;
    }
  }
  if (!std::isfinite(best) || match > physical_high + 0.06) return std::nullopt;
  // The chassis stop criterion is deliberately looser than the threshold
  // used to freeze progress. A legitimate crawl must still move the phase.
  if (!capture && std::abs(z.v) <= 1e-4 && match - progress <= 1e-4) return progress;
  return std::clamp(match, progress, physical_high);
}

}  // namespace planning_control::control::detail
