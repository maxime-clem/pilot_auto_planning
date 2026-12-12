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

#ifndef SCENARIO__METRICS_HPP_
#define SCENARIO__METRICS_HPP_

#include "scene.hpp"

#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/geometries/segment.hpp>
#include <boost/geometry/strategies/strategies.hpp>

#include <numeric>

namespace autoware::mppi_optimizer::scenario
{
namespace bg = boost::geometry;
using Point = bg::model::d2::point_xy<double>;
using Box = bg::model::polygon<Point>;

inline Box footprint(const Pose & p, double length, double width, double offset = 0)
{
  Box box;
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  auto add = [&](double x, double y) {
    box.outer().emplace_back(p.x + c * (x + offset) - s * y, p.y + s * (x + offset) + c * y);
  };
  add(length / 2, width / 2);
  add(length / 2, -width / 2);
  add(-length / 2, -width / 2);
  add(-length / 2, width / 2);
  add(length / 2, width / 2);
  return box;
}

struct Clearance
{
  double clearance = std::numeric_limits<double>::infinity();
  double border = std::numeric_limits<double>::infinity();

  void update(
    const Scene & scene, const FirstOrderDubinsMppiVehicleParams & v, const Pose & pose, double t)
  {
    if (scene.obstacles.empty() && scene.borders.empty()) return;
    const auto car = footprint(pose, v.ego_length, v.ego_width, v.ego_axle_to_box_center);
    for (const auto & o : scene.obstacles) {
      clearance = std::min(clearance, bg::distance(car, footprint(o.at(t), o.length, o.width)));
    }
    for (const auto & b : scene.borders) {
      border =
        std::min(border, bg::distance(car, bg::model::segment<Point>({b.x0, b.y0}, {b.x1, b.y1})));
    }
  }

  void horizon(
    const Scene & scene, const FirstOrderDubinsMppiVehicleParams & v, const Trajectory & trajectory,
    double t)
  {
    for (size_t i = 0; i < trajectory.points.size(); ++i) {
      const auto & pose = trajectory.points[i].pose;
      update(
        scene, v,
        {pose.position.x, pose.position.y, 2 * std::atan2(pose.orientation.z, pose.orientation.w)},
        t + (i + 1) * dt);
    }
  }
};

// The executed trace includes t=0. Use independent box geometry, without solver margins.
struct Metrics
{
  size_t samples = 0;
  double lateral_sq = 0, yaw_sq = 0, velocity_sq = 0, max_error = 0, final_error = 0, progress = 0;
  double max_jerk = 0, max_steer_rate = 0, max_lateral_accel = 0, max_accel = 0, overspeed = 0;
  Clearance actual, reference, optimized;
  double max_lateral_jerk = 0, previous_lateral_accel = 0, jerk_sq = 0;
  size_t collisions = 0;
  State previous;
  std::vector<double> times;

  void observe(
    const Scene & scene, const FirstOrderDubinsMppiVehicleParams & v, const State & ego, double t,
    double lateral, double heading, double distance, double target_speed)
  {
    for (double x :
         {ego.pose.x, ego.pose.y, ego.pose.yaw, ego.speed, ego.accel, ego.steer, lateral, heading,
          distance}) {
      if (!std::isfinite(x)) throw std::runtime_error("Nonfinite simulation state");
    }
    const double lateral_accel = ego.speed * ego.speed * std::tan(ego.steer) / v.wheel_base;
    if (samples > 0) {
      max_lateral_jerk =
        std::max(max_lateral_jerk, std::abs(lateral_accel - previous_lateral_accel) / dt);
      jerk_sq += std::pow((ego.accel - previous.accel) / dt, 2);
      max_jerk = std::max(max_jerk, std::abs(ego.accel - previous.accel) / dt);
      max_steer_rate = std::max(max_steer_rate, std::abs(ego.steer - previous.steer) / dt);
    }
    ++samples;
    previous = ego;
    progress = distance;
    final_error = std::abs(lateral);
    max_error = std::max(max_error, final_error);
    max_accel = std::max(max_accel, std::abs(ego.accel));
    previous_lateral_accel = lateral_accel;
    max_lateral_accel = std::max(max_lateral_accel, std::abs(lateral_accel));
    lateral_sq += lateral * lateral;
    yaw_sq += heading * heading;
    velocity_sq += std::pow(ego.speed - target_speed, 2);
    if (scene.limits.max_velocity)
      overspeed = std::max(overspeed, ego.speed - *scene.limits.max_velocity);
    Clearance sample;
    sample.update(scene, v, ego.pose, t);
    if (std::min(sample.clearance, sample.border) <= 0) ++collisions;
    actual.clearance = std::min(actual.clearance, sample.clearance);
    actual.border = std::min(actual.border, sample.border);
  }

  YAML::Node report(const YAML::Node & eval, const std::string & status, const std::string & reason)
  {
    keys(
      eval, {"expected_status", "reason", "min_progress_m", "max_rms_lateral_m",
             "max_final_lateral_m", "max_jerk_mps3", "min_clearance_m", "min_border_m",
             "max_overspeed_mps", "require_collision_free", "max_final_speed_mps",
             "min_horizon_clearance_m", "min_horizon_border_m", "max_lateral_jerk_mps3"});
    const std::string expected =
      eval && eval["expected_status"] ? eval["expected_status"].as<std::string>() : "accepted";
    const double rms = std::sqrt(lateral_sq / samples);
    YAML::Node out;
    out["status"] = status;
    out["reason"] = reason;
    out["cycles"] = times.size();
    out["executed_steps"] = samples - 1;
    const auto clearance = actual.clearance;
    const auto border = actual.border;
    out["collision_samples"] = collisions;
    out["final_speed_mps"] = previous.speed;
    out["max_lateral_jerk_mps3"] = max_lateral_jerk;
    out["rms_jerk_mps3"] = samples > 1 ? std::sqrt(jerk_sq / (samples - 1)) : 0.0;
    if (std::isfinite(reference.clearance)) out["reference_clearance_m"] = reference.clearance;
    if (std::isfinite(reference.border)) out["reference_border_m"] = reference.border;
    if (std::isfinite(optimized.clearance)) out["min_horizon_clearance_m"] = optimized.clearance;
    if (std::isfinite(optimized.border)) out["min_horizon_border_m"] = optimized.border;
    out["progress_m"] = progress;
    out["rms_lateral_m"] = rms;
    out["max_lateral_m"] = max_error;
    out["final_lateral_m"] = final_error;
    out["rms_heading_rad"] = std::sqrt(yaw_sq / samples);
    out["rms_speed_mps"] = std::sqrt(velocity_sq / samples);
    out["max_jerk_mps3"] = max_jerk;
    out["max_accel_mps2"] = max_accel;
    out["max_lateral_accel_mps2"] = max_lateral_accel;
    out["max_steer_rate_radps"] = max_steer_rate;
    out["max_overspeed_mps"] = overspeed;
    if (std::isfinite(clearance)) out["min_clearance_m"] = clearance;
    if (std::isfinite(border)) out["min_border_m"] = border;
    if (!times.empty()) {
      std::sort(times.begin(), times.end());
      out["mean_ms"] = std::accumulate(times.begin(), times.end(), 0.0) / times.size();
      out["p99_ms"] = times.at(static_cast<size_t>(std::ceil(0.99 * times.size())) - 1);
    }
    std::vector<std::string> failures;
    if (status != expected) failures.push_back("expected " + expected);
    if (eval && eval["reason"] && reason != eval["reason"].as<std::string>())
      failures.push_back("reason");
    auto check = [&](const std::string & key, double value, bool minimum = false) {
      if (!eval || !eval[key]) return;
      const double limit = number(eval, key, 0);
      if (!std::isfinite(value) || (minimum ? value < limit : value > limit))
        failures.push_back(key);
    };
    check("max_final_speed_mps", previous.speed);
    check("min_horizon_clearance_m", optimized.clearance, true);
    check("min_horizon_border_m", optimized.border, true);
    check("max_lateral_jerk_mps3", max_lateral_jerk);
    check("min_progress_m", progress, true);
    check("max_rms_lateral_m", rms);
    check("max_final_lateral_m", final_error);
    check("max_jerk_mps3", max_jerk);
    check("max_overspeed_mps", overspeed);
    check("min_clearance_m", clearance, true);
    check("min_border_m", border, true);
    if (
      (!eval || eval["require_collision_free"].as<bool>(true)) && std::min(clearance, border) <= 0)
      failures.push_back("collision");
    out["failures"] = failures;
    out["passed"] = failures.empty();
    return out;
  }
};
}  // namespace autoware::mppi_optimizer::scenario
#endif  // SCENARIO__METRICS_HPP_
