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

#include "scenario/metrics.hpp"
#include "scenario/plant.hpp"

#include <gtest/gtest.h>

namespace autoware::mppi_optimizer::scenario
{
TEST(Scenario, ClearanceAndFailureThreshold)
{
  Scene scene(YAML::Load(R"(
reference: {type: straight}
road: {left_border_m: 3}
obstacles: [{x: 0, y: 4, length_m: 4, width_m: 2, yaw_deg: 90}]
)"));
  FirstOrderDubinsMppiVehicleParams v;
  v.ego_length = 4;
  v.ego_width = 2;
  Metrics metrics;
  metrics.observe(scene, v, scene.initial, 0, 0, 0, 0, 5);
  EXPECT_NEAR(metrics.actual.clearance, 1, 1e-8);
  EXPECT_NEAR(metrics.actual.border, 2, 1e-8);
  const auto eval = YAML::Load("min_clearance_m: 1.1");
  EXPECT_FALSE(metrics.report(eval, "accepted", "none")["passed"].as<bool>());
  const Path path(scene.geometry);
  auto ref = scene.reference(path, 0, 0);
  scene.obstacles.front().initial = {10, 0, 0};
  metrics.reference.horizon(scene, v, ref, 0);
  EXPECT_DOUBLE_EQ(metrics.reference.clearance, 0);
  EXPECT_NEAR(metrics.actual.clearance, 1, 1e-8);
  scene.obstacles.front().initial = {0, 4, M_PI / 2};
  scene.initial.pose.y = 2;
  metrics.observe(scene, v, scene.initial, dt, 2, 0, 0, 5);
  EXPECT_DOUBLE_EQ(metrics.actual.clearance, 0);
  EXPECT_DOUBLE_EQ(metrics.actual.border, 0);
}

TEST(Scenario, MissingFieldsAndTyposFail)
{
  EXPECT_THROW(
    Scene(YAML::Load("reference: {type: straight, velocity: 10}")), std::invalid_argument);
  EXPECT_THROW(
    Scene(YAML::Load("reference: {type: straight}\nobstacles: [{x: 1}]")), std::invalid_argument);
}
TEST(Scenario, RepeatablePerturbation)
{
  const Scene scene(YAML::Load(R"(
reference: {type: straight}
perturbation: {seed: 7, lateral_m: 0.05, jump_tick: 5, jump_m: -0.3, points: 40}
)"));
  const Path path(scene.geometry);
  const auto a = scene.reference(path, 0, 4);
  const auto b = scene.reference(path, 0, 5);
  EXPECT_EQ(a.points.size(), 40U);
  EXPECT_EQ(a, scene.reference(path, 0, 4));
  EXPECT_NE(a, b);
  for (const auto & p : b.points) EXPECT_NEAR(p.pose.position.y, -0.3, 0.050001);
}
TEST(Scenario, IndependentDelayDoesNotUsePredictedState)
{
  State ego{{0, 0, 0}, 2.0, 0, 0};
  Plant model(YAML::Load("{type: independent, steer_delay_s: 0.1}"), {}, ego);
  FirstOrderDubinsMppiAppliedPlantState next;
  next.x = 100;
  next.applied_control.steer_cmd = 0.2F;
  EXPECT_THROW(model.advance(ego, next), std::invalid_argument);
  next.valid = true;
  ego = model.advance(ego, next);
  EXPECT_NEAR(ego.pose.x, 0.2, 1e-8);
  EXPECT_DOUBLE_EQ(ego.steer, 0);
  ego = model.advance(ego, next);
  EXPECT_GT(ego.steer, 0);
  EXPECT_GT(ego.pose.y, 0);
}
}  // namespace autoware::mppi_optimizer::scenario
