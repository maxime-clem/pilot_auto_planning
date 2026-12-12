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

#ifndef SCENARIO__SCENE_HPP_
#define SCENARIO__SCENE_HPP_

#include "reference.hpp"

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <yaml-cpp/yaml.h>

#include <initializer_list>
#include <optional>

namespace autoware::mppi_optimizer::scenario
{
inline void keys(const YAML::Node & node, std::initializer_list<std::string> allowed)
{
  if (!node) return;
  if (!node.IsMap()) throw std::invalid_argument("Expected a YAML mapping");
  for (const auto & entry : node) {
    const auto key = entry.first.as<std::string>();
    if (std::find(allowed.begin(), allowed.end(), key) == allowed.end()) {
      throw std::invalid_argument("Unknown scenario key " + key);
    }
  }
}

inline double number(const YAML::Node & node, const std::string & key, double fallback)
{
  const double value = node && node[key] ? node[key].as<double>() : fallback;
  if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite or missing " + key);
  return value;
}

struct State
{
  Pose pose;
  double speed{}, accel{}, steer{};
};

struct Object
{
  Pose initial;
  double length, width, speed;
  Pose at(double time) const
  {
    auto p = initial;
    p.x += speed * time * std::cos(p.yaw);
    p.y += speed * time * std::sin(p.yaw);
    return p;
  }
};

inline geometry_msgs::msg::Pose message(const Pose & p)
{
  geometry_msgs::msg::Pose out;
  out.position.x = p.x;
  out.position.y = p.y;
  out.position.z = p.z;
  out.orientation.z = std::sin(p.yaw / 2);
  out.orientation.w = std::cos(p.yaw / 2);
  return out;
}

struct Scene
{
  Geometry geometry;
  double speed;
  State initial;
  std::vector<Object> obstacles;
  std::vector<Segment> borders;
  FirstOrderDubinsMppiKinematicLimits limits;

  explicit Scene(const YAML::Node & root)
  {
    keys(
      root, {"reference", "ego", "road", "obstacles", "optimizer", "duration_s", "evaluation",
             "velocity_limit_mps"});
    const auto ref = root["reference"];
    keys(
      ref, {"type", "length_m", "radius_m", "amplitude_m", "wavelength_m", "transition_m",
            "velocity_mps", "x", "y", "yaw_deg"});
    if (!ref) throw std::invalid_argument("Missing reference");
    geometry.type = ref["type"].as<std::string>();
    geometry.length = number(ref, "length_m", 150);
    geometry.radius = number(ref, "radius_m", 40);
    geometry.amplitude = number(ref, "amplitude_m", 2);
    geometry.wavelength = number(ref, "wavelength_m", 50);
    geometry.transition = number(ref, "transition_m", 35);
    geometry.origin = {
      number(ref, "x", 0), number(ref, "y", 0), number(ref, "yaw_deg", 0) * M_PI / 180};
    speed = number(ref, "velocity_mps", 5);
    if (speed <= 0) throw std::invalid_argument("Reference speed must be positive");
    const auto ego = root["ego"];
    keys(ego, {"x", "y", "yaw_deg", "velocity_mps", "acceleration_mps2", "steering_rad"});
    initial = {
      {number(ego, "x", geometry.origin.x), number(ego, "y", geometry.origin.y),
       number(ego, "yaw_deg", geometry.origin.yaw * 180 / M_PI) * M_PI / 180},
      number(ego, "velocity_mps", speed),
      number(ego, "acceleration_mps2", 0),
      number(ego, "steering_rad", 0)};
    if (root["velocity_limit_mps"]) {
      limits.max_velocity = number(root, "velocity_limit_mps", 0);
      if (*limits.max_velocity < 0) throw std::invalid_argument("Negative velocity limit");
    }
    const auto road = root["road"];
    keys(road, {"left_border_m", "right_border_m", "segments"});
    if (road) {
      for (const auto & key : {"left_border_m", "right_border_m"}) {
        if (!road[key]) continue;
        const double y = number(road, key, 0);
        borders.push_back({geometry.origin.x - 10, y, geometry.origin.x + geometry.length + 10, y});
      }
      if (road["segments"] && !road["segments"].IsSequence())
        throw std::invalid_argument("Expected road segments");
      for (const auto & item : road["segments"]) {
        const auto v = item.as<std::vector<double>>();
        if (
          v.size() != 4 ||
          !std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); }) ||
          (v[0] == v[2] && v[1] == v[3]))
          throw std::invalid_argument("Invalid border segment");
        borders.push_back({v[0], v[1], v[2], v[3]});
      }
    }
    if (root["obstacles"] && !root["obstacles"].IsSequence())
      throw std::invalid_argument("Expected an obstacle list");
    for (const auto & item : root["obstacles"]) {
      keys(item, {"x", "y", "yaw_deg", "length_m", "width_m", "velocity_mps"});
      Object o{
        {number(item, "x", NAN), number(item, "y", NAN), number(item, "yaw_deg", 0) * M_PI / 180},
        number(item, "length_m", 4.5),
        number(item, "width_m", 1.8),
        number(item, "velocity_mps", 0)};
      if (o.length <= 0 || o.width <= 0) throw std::invalid_argument("Invalid obstacle size");
      obstacles.push_back(o);
    }
  }

  TrackedObjects objects(double time) const
  {
    TrackedObjects msg;
    msg.header.frame_id = "map";
    for (const auto & o : obstacles) {
      auto & obj = msg.objects.emplace_back();
      obj.object_id.uuid[0] = static_cast<uint8_t>(msg.objects.size());
      obj.existence_probability = 1;
      auto & cls = obj.classification.emplace_back();
      cls.label = autoware_perception_msgs::msg::ObjectClassification::CAR;
      cls.probability = 1;
      obj.kinematics.pose_with_covariance.pose = message(o.at(time));
      obj.kinematics.twist_with_covariance.twist.linear.x = o.speed;
      obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
      obj.shape.dimensions.x = o.length;
      obj.shape.dimensions.y = o.width;
      obj.shape.dimensions.z = 1.5;
    }
    return msg;
  }
};
}  // namespace autoware::mppi_optimizer::scenario
#endif  // SCENARIO__SCENE_HPP_
