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

#ifndef SCENARIO__PARAMETERS_HPP_
#define SCENARIO__PARAMETERS_HPP_

#include "autoware/mppi_optimizer/first_order_dubins_mppi_cost_params_ros.hpp"
#include "autoware/mppi_optimizer/first_order_dubins_mppi_runtime_options_ros.hpp"
#include "autoware/mppi_optimizer/first_order_dubins_mppi_vehicle_params_ros.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::mppi_optimizer::scenario
{
struct Parameters
{
  FirstOrderDubinsMppiCostParams cost;
  FirstOrderDubinsMppiRuntimeOptions runtime;
  FirstOrderDubinsMppiVehicleParams vehicle;
};

inline Parameters loadParameters(
  const std::string & path, const std::string & info, const std::string & simulator,
  const YAML::Node & overrides = YAML::Node(YAML::NodeType::Undefined))
{
  if (info.empty() != simulator.empty()) {
    throw std::invalid_argument("Supply vehicle-info and simulator YAML together");
  }
  Parameters p;
  if (!info.empty()) {
    rclcpp::NodeOptions options;
    options.use_global_arguments(false).automatically_declare_parameters_from_overrides(true);
    options.arguments({"--ros-args", "--params-file", info, "--params-file", simulator});
    rclcpp::Node vehicle("mppi_sim_vehicle", options);
    declare_first_order_dubins_mppi_vehicle_dynamics_params(vehicle);
    p.vehicle = get_first_order_dubins_mppi_vehicle_params(vehicle);
  } else {
    // Standalone synthetic vehicle. Never depend on an installed description for regression tests.
    p.vehicle.wheel_base = 2.7F;
    p.vehicle.ego_length = 4.6F;
    p.vehicle.ego_width = 1.8F;
    p.vehicle.ego_axle_to_box_center = 1.35F;
    p.vehicle.max_steer_angle = 0.6F;
  }

  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  if (!path.empty()) options.arguments({"--ros-args", "--params-file", path});
  rclcpp::Node node("mppi_sim_parameters", options);
  const std::string prefix = "mppi_optimizer.";
  declare_first_order_dubins_mppi_cost_params(node, prefix);
  declare_first_order_dubins_mppi_runtime_options(node, prefix);
  const std::pair<std::string, float *> limits[] = {
    {"max_lateral_jerk_mps3", &p.vehicle.max_lateral_jerk_mps3},
    {"standstill_steer_rate_lim", &p.vehicle.standstill_steer_rate_lim},
    {"restart_steer_command_rate_lim", &p.vehicle.restart_steer_command_rate_lim},
    {"restart_steer_command_acceleration_lim", &p.vehicle.restart_steer_command_acceleration_lim},
    {"restart_velocity_threshold_mps", &p.vehicle.restart_velocity_threshold_mps},
  };
  for (const auto & [name, value] : limits)
    node.declare_parameter<double>(prefix + name, *value);

  if (overrides) {
    if (!overrides.IsMap()) throw std::invalid_argument("Expected optimizer overrides");
    for (const auto & item : overrides) {
      const auto key = prefix + item.first.as<std::string>();
      if (!node.has_parameter(key)) throw std::invalid_argument("Unknown solver override " + key);
      switch (node.get_parameter(key).get_type()) {
        case rclcpp::ParameterType::PARAMETER_BOOL:
          node.set_parameter(rclcpp::Parameter(key, item.second.as<bool>()));
          break;
        case rclcpp::ParameterType::PARAMETER_INTEGER:
          node.set_parameter(rclcpp::Parameter(key, item.second.as<int64_t>()));
          break;
        case rclcpp::ParameterType::PARAMETER_DOUBLE:
          node.set_parameter(rclcpp::Parameter(key, item.second.as<double>()));
          break;
        default:
          throw std::invalid_argument("Unsupported solver override " + key);
      }
    }
  }
  p.cost = get_first_order_dubins_mppi_cost_params(node, prefix);
  p.runtime = get_first_order_dubins_mppi_runtime_options(node, prefix);
  for (const auto & [name, value] : limits)
    *value = node.get_parameter(prefix + name).as_double();
  return p;
}
}  // namespace autoware::mppi_optimizer::scenario
#endif  // SCENARIO__PARAMETERS_HPP_
