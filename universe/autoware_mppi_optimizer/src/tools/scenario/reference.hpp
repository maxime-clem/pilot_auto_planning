// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SCENARIO__REFERENCE_HPP_
#define SCENARIO__REFERENCE_HPP_

#include "autoware/mppi_optimizer/detail/trajectory_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::mppi_optimizer::scenario
{
constexpr double dt = 0.1;
static_assert(static_cast<float>(dt) == detail::kMppiDt);

inline builtin_interfaces::msg::Duration duration(const int tick)
{
  builtin_interfaces::msg::Duration d;
  d.sec = tick / 10;
  d.nanosec = (tick % 10) * 100000000U;
  return d;
}

struct Pose
{
  double x{}, y{}, yaw{}, z{};
};

struct Projection
{
  double s{}, lateral{};
};

std::vector<Pose> centerline(const std::string & filename, const std::vector<int64_t> & ids);

struct Geometry
{
  std::string type{"straight"};
  double length{150}, radius{40}, amplitude{2}, wavelength{50}, transition{35};
  Pose origin;
  std::vector<Pose> center;
};

// Use arc length even for references defined as a graph y(x).
class Path
{
public:
  explicit Path(const Geometry & g)
  {
    if (g.type == "lanelet") {
      for (const auto & p : g.center) append(p);
      finish();
      return;
    }
    if (!(g.length > 0 && g.length <= 10000 && g.radius > 0 && g.wavelength > 0 &&
          g.transition > 0)) {
      throw std::invalid_argument("Invalid path length, radius, wavelength or transition");
    }
    double x = 0, y = 0;
    const int count = static_cast<int>(std::ceil(g.length / 0.1));
    const double ds = g.length / count;
    for (int i = 0; i <= count; ++i) {
      const double u = i * ds;
      if (g.type == "arc") {
        x = g.radius * std::sin(u / g.radius);
        y = g.radius * (1 - std::cos(u / g.radius));
      } else if (g.type == "clothoid") {
        if (i > 0) {
          const double yaw = std::pow(u - 0.5 * ds, 2) / (2 * g.radius * g.length);
          x += ds * std::cos(yaw);
          y += ds * std::sin(yaw);
        }
      } else {
        x = u;
        if (g.type == "s_curve") {
          y = g.amplitude * (1 - std::cos(2 * M_PI * u / g.wavelength));
        } else if (g.type == "lane_change" || g.type == "bypass") {
          const double t = g.type == "bypass" ? std::max(0.0, 1 - std::abs(1 - u / g.transition))
                                              : std::min(u / g.transition, 1.0);
          y = g.amplitude * t * t * t * (10 + t * (-15 + 6 * t));
        } else if (g.type != "straight" && g.type != "stop") {
          throw std::invalid_argument("Unknown reference type " + g.type);
        }
      }
      append(
        {g.origin.x + x * std::cos(g.origin.yaw) - y * std::sin(g.origin.yaw),
         g.origin.y + x * std::sin(g.origin.yaw) + y * std::cos(g.origin.yaw), 0, g.origin.z});
    }
    finish();
  }

  double length() const { return distance_.back(); }

  Pose at(double s) const
  {
    s = std::clamp(s, 0.0, length());
    const auto it = std::lower_bound(distance_.begin() + 1, distance_.end(), s);
    const size_t i = std::distance(distance_.begin(), it);
    const auto & a = points_[i - 1];
    const auto & b = points_[i];
    const double f = (s - distance_[i - 1]) / (*it - distance_[i - 1]);
    return {
      a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
      a.yaw + f * std::remainder(b.yaw - a.yaw, 2 * M_PI), a.z + f * (b.z - a.z)};
  }

  Projection project(double x, double y) const
  {
    double best = std::numeric_limits<double>::infinity();
    Projection result;
    for (size_t i = 1; i < points_.size(); ++i) {
      const auto & a = points_[i - 1];
      const auto & b = points_[i];
      const double ds = distance_[i] - distance_[i - 1];
      const double c = (b.x - a.x) / ds, sn = (b.y - a.y) / ds;
      const double along = std::clamp((x - a.x) * c + (y - a.y) * sn, 0.0, ds);
      const double dx = x - a.x - along * c, dy = y - a.y - along * sn;
      if (dx * dx + dy * dy < best) {
        best = dx * dx + dy * dy;
        result = {distance_[i - 1] + along, dy * c - dx * sn};
      }
    }
    return result;
  }

  Trajectory horizon(
    double s, double speed, bool stop = false, int count = detail::kMppiHorizon) const
  {
    if (!(speed > 0 && std::isfinite(speed)) || count < 2 || count > detail::kMppiHorizon) {
      throw std::invalid_argument("Invalid speed or reference point count");
    }
    Trajectory ref;
    ref.header.frame_id = "map";
    const double decel = stop ? speed * speed / (2 * length()) : 0;
    double v = stop ? std::sqrt(2 * decel * std::max(0.0, length() - s)) : speed;
    for (int k = 1; k <= count; ++k) {
      const double next = std::max(0.0, v - decel * dt);
      s = next == 0 ? length() : s + 0.5 * (v + next) * dt;
      if (s > length() + 1e-6 && !stop) {
        throw std::out_of_range(
          "Reference exhausted, increase length_m or use a stopping reference");
      }
      const auto p = at(s);
      auto & point = ref.points.emplace_back();
      point.pose.position.x = p.x;
      point.pose.position.y = p.y;
      point.pose.position.z = p.z;
      point.pose.orientation.z = std::sin(p.yaw / 2);
      point.pose.orientation.w = std::cos(p.yaw / 2);
      point.longitudinal_velocity_mps = next;
      point.acceleration_mps2 = (next - v) / dt;
      point.time_from_start = duration(k);
      v = next;
    }
    return ref;
  }

private:
  std::vector<Pose> points_;
  std::vector<double> distance_;

  void append(Pose p)
  {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      throw std::invalid_argument("Nonfinite path");
    }
    double s = 0;
    if (!points_.empty()) {
      const auto & last = points_.back();
      const double ds = std::hypot(p.x - last.x, p.y - last.y);
      if (ds < 1e-8) return;
      s = distance_.back() + ds;
    }
    points_.push_back(p);
    distance_.push_back(s);
  }

  void finish()
  {
    if (points_.size() < 2) throw std::invalid_argument("Empty path");
    for (size_t i = 0; i < points_.size(); ++i) {
      const auto & a = points_[i ? i - 1 : i];
      const auto & b = points_[std::min(i + 1, points_.size() - 1)];
      points_[i].yaw = std::atan2(b.y - a.y, b.x - a.x);
    }
  }
};
}  // namespace autoware::mppi_optimizer::scenario
#endif  // SCENARIO__REFERENCE_HPP_
