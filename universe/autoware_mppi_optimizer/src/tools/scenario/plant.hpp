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

#ifndef SCENARIO__PLANT_HPP_
#define SCENARIO__PLANT_HPP_

#include "scene.hpp"

#include <deque>

namespace autoware::mppi_optimizer::scenario
{
// Independent kinematic bicycle with zero-order held commands and 10 ms substeps.
// Delays deliberately belong to the simulated vehicle, independent of solver compensation.
class Plant
{
public:
  Plant(const YAML::Node & node, const FirstOrderDubinsMppiVehicleParams & v, const State & initial)
  : v_(v)
  {
    keys(
      node, {"type", "wheel_base", "steer_bias_rad", "steer_delay_s", "accel_delay_s",
             "steer_tau_s", "accel_tau_s"});
    if (!node) return;
    const auto type = node["type"].as<std::string>("");
    if (type == "internal" && node.size() == 1) return;
    if (type != "independent")
      throw std::invalid_argument("Plant overrides require type independent");
    independent_ = true;
    v_.wheel_base = number(node, "wheel_base", v.wheel_base);
    v_.steer_time_constant = number(node, "steer_tau_s", v.steer_time_constant);
    v_.acc_time_constant = number(node, "accel_tau_s", v.acc_time_constant);
    bias_ = number(node, "steer_bias_rad", 0);
    if (!(v_.wheel_base > 0 && v_.steer_time_constant > 0 && v_.acc_time_constant > 0)) {
      throw std::invalid_argument("Plant wheelbase and time constants must be positive");
    }
    auto queue = [&](const char * name, double fallback, double value) {
      const double delay = number(node, name, fallback);
      if (delay < 0 || delay > 10)
        throw std::invalid_argument("Plant delay outside [0,10] seconds");
      return std::deque<double>(static_cast<size_t>(std::lround(delay / h)), value);
    };
    steer_ = queue("steer_delay_s", v.steer_time_delay, initial.steer);
    accel_ = queue("accel_delay_s", v.acc_time_delay, initial.accel);
  }

  double wheelBase() const { return v_.wheel_base; }

  State advance(State state, const FirstOrderDubinsMppiAppliedPlantState & next)
  {
    if (!next.valid) throw std::invalid_argument("Missing accepted control");
    if (!independent_)
      return {{next.x, next.y, next.yaw}, next.velocity, next.acceleration, next.steering};
    auto lag = [](std::deque<double> & history, double input, double current, double tau) {
      history.push_back(input);
      const double delta = (history.front() - current) * (1 - std::exp(-h / tau));
      history.pop_front();
      return delta;
    };
    for (int i = 0; i < 10; ++i) {
      auto & p = state.pose;
      const double rate = v_.steer_rate_lim * h;
      const double limit = v_.max_steer_angle;
      const double target = std::clamp(next.applied_control.steer_cmd + bias_, -limit, limit);
      state.steer +=
        std::clamp(lag(steer_, target, state.steer, v_.steer_time_constant), -rate, rate);
      state.accel += lag(
        accel_, std::clamp(next.applied_control.accel_cmd, v_.min_accel(), v_.max_accel()),
        state.accel, v_.acc_time_constant);
      const double speed = std::max(0.0, state.speed + state.accel * h);
      const double ds = 0.5 * (state.speed + speed) * h;
      const double dyaw = ds * std::tan(state.steer) / v_.wheel_base;
      p.x += ds * std::cos(p.yaw + 0.5 * dyaw);
      p.y += ds * std::sin(p.yaw + 0.5 * dyaw);
      p.yaw += dyaw;
      state.speed = speed;
    }
    return state;
  }

private:
  static constexpr double h = dt / 10;
  FirstOrderDubinsMppiVehicleParams v_;
  bool independent_ = false;
  double bias_ = 0;
  std::deque<double> steer_, accel_;
};
}  // namespace autoware::mppi_optimizer::scenario
#endif  // SCENARIO__PLANT_HPP_
