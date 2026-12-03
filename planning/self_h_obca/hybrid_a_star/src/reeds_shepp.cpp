// Reeds and Shepp (1990), Section 8. The sign conventions and corrections to
// formulas 8.3/8.4 and 8.11 follow OMPL's ReedsSheppStateSpace (Mark Moll).
//
// Copyright (c) 2010, Rice University. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * Neither the name of Rice University nor the names of its contributors may
//   be used to endorse or promote products derived from this software without
//   specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "reeds_shepp.hpp"

#include <string_view>

namespace planning_control::self_h_obca::detail {
namespace {

constexpr double kEpsilon = 1e-12;
constexpr double kQuarterTurn = kPi / 2.0;
using Lengths = std::array<double, 5>;

struct GoalFrame {
  double x, y, angle;

  GoalFrame inverse() const {
    const double c = std::cos(angle), s = std::sin(angle);
    return {-c * x - s * y, s * x - c * y, -angle};
  }
};

void AddFamilies(GoalFrame pose, bool reversed, double curvature,
                 std::vector<ReedsSheppPath>& paths) {
  for (double reflection : {1.0, -1.0}) {
    for (double time_flip : {1.0, -1.0}) {
      const double x = time_flip * pose.x;
      const double y = reflection * pose.y;
      const double phi = reflection * time_flip * pose.angle;
      const double s = std::sin(phi), c = std::cos(phi);
      const double lx = x - s, ly = y - 1.0 + c;
      const double rx = x + s, ry = y - 1.0 - c;
      const double lr = std::hypot(lx, ly), rr = std::hypot(rx, ry);
      const double lt = std::atan2(ly, lx), rt = std::atan2(ry, rx);
      const auto add = [&](std::string_view word, Lengths lengths) {
        ReedsSheppPath path;
        for (std::size_t i = 0; i < word.size(); ++i) {
          const std::size_t j = reversed ? word.size() - 1 - i : i;
          const int turn = (word[i] == 'L') - (word[i] == 'R');
          path.turns[j] = static_cast<int>(reflection) * turn;
          path.lengths[j] = (reversed ? -time_flip : time_flip) * lengths[i] / curvature;
        }
        paths.push_back(path);
      };

      if (!reversed) {
        // CSC (8.1, 8.2).
        const double last = NormalizeAngle(phi - lt);
        if (lt >= -kEpsilon && last >= -kEpsilon) add("LSL", {lt, lr, last});
        if (rr >= 2.0 - kEpsilon) {
          const double u = std::sqrt(std::max(0.0, rr * rr - 4.0));
          const double t = NormalizeAngle(rt + std::atan2(2.0, u));
          const double v = NormalizeAngle(t - phi);
          if (t >= -kEpsilon && v >= -kEpsilon) add("LSR", {t, u, v});
        }

        // CCCC (8.7, 8.8).
        const auto add_four_turns = [&](double u, double middle) {
          const double diff = NormalizeAngle(u - middle);
          const double a = std::sin(u) - std::sin(diff);
          const double b = std::cos(u) - std::cos(diff) - 1.0;
          const double sign = 2.0 * (std::cos(diff) - std::cos(middle) - std::cos(u)) + 3.0;
          const double t = NormalizeAngle(std::atan2(ry * a - rx * b, rx * a + ry * b) +
                                          (sign < 0.0 ? kPi : 0.0));
          const double v = NormalizeAngle(t - u + middle - phi);
          if (t >= -kEpsilon && (u > 0.0 ? v <= kEpsilon : v >= -kEpsilon))
            add("LRLR", {t, u, middle, v});
        };
        if (rr <= 2.0 + kEpsilon) {
          const double u = std::acos(std::min(1.0, (2.0 + rr) / 4.0));
          add_four_turns(u, -u);
        }
        const double rho = (20.0 - rr * rr) / 16.0;
        if (rho >= -kEpsilon && rho <= 1.0 + kEpsilon) {
          const double u = -std::acos(std::clamp(rho, 0.0, 1.0));
          add_four_turns(u, u);
        }

        // CCSCC (8.11).
        if (rr >= std::sqrt(20.0) - kEpsilon) {
          const double r = std::sqrt(rr * rr - 4.0);
          const double t = NormalizeAngle(std::atan2(r * rx - 2.0 * ry, -2.0 * rx - r * ry));
          const double v = NormalizeAngle(t - phi);
          if (t >= -kEpsilon && v >= -kEpsilon)
            add("LRSLR", {t, -kQuarterTurn, 4.0 - r, -kQuarterTurn, v});
        }
      }

      // CCC and CCSC, including their reversed words (8.3–8.6, 8.9–8.10).
      if (lr <= 4.0 + kEpsilon) {
        const double u = -2.0 * std::asin(std::min(1.0, lr / 4.0));
        const double t = NormalizeAngle(lt + u / 2.0 + kPi);
        if (t >= -kEpsilon) add("LRL", {t, u, NormalizeAngle(phi - t + u)});
      }
      if (lr >= std::sqrt(8.0) - kEpsilon) {
        const double r = std::sqrt(lr * lr - 4.0);
        const double t = NormalizeAngle(lt + std::atan2(r, -2.0));
        const double v = NormalizeAngle(phi - kQuarterTurn - t);
        if (t >= -kEpsilon && v <= kEpsilon) add("LRSL", {t, -kQuarterTurn, 2.0 - r, v});
      }
      if (rr >= 2.0 - kEpsilon) {
        const double t = std::atan2(rx, -ry);
        const double v = NormalizeAngle(t + kQuarterTurn - phi);
        if (t >= -kEpsilon && v <= kEpsilon) add("LRSR", {t, -kQuarterTurn, 2.0 - rr, v});
      }
    }
  }
}

}  // namespace

Pose2d Advance(Pose2d pose, double distance, double curvature) {
  const double turn = distance * curvature;
  const double half = turn / 2.0;
  const double chord = std::abs(half) < kEpsilon ? distance : distance * std::sin(half) / half;
  pose.x += chord * std::cos(pose.theta + half);
  pose.y += chord * std::sin(pose.theta + half);
  pose.theta += turn;
  return pose;
}

std::vector<ReedsSheppPath> ReedsSheppPaths(Pose2d from, Pose2d to, double curvature) {
  const double c = std::cos(from.theta), s = std::sin(from.theta);
  const double dx = to.x - from.x, dy = to.y - from.y;
  const GoalFrame pose{curvature * (c * dx + s * dy), curvature * (-s * dx + c * dy),
                       NormalizeAngle(to.theta - from.theta)};
  std::vector<ReedsSheppPath> paths;
  paths.reserve(48);
  if (std::abs(pose.y) <= kEpsilon && std::abs(pose.angle) <= kEpsilon)
    paths.push_back({{}, {pose.x / curvature}});
  AddFamilies(pose, false, curvature, paths);
  AddFamilies(pose.inverse(), true, curvature, paths);
  return paths;
}

}  // namespace planning_control::self_h_obca::detail
