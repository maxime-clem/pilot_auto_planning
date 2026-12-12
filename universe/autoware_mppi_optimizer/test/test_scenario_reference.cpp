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

#include "scenario/reference.hpp"

#include <gtest/gtest.h>

namespace autoware::mppi_optimizer::scenario
{
TEST(Scenario, PostStepTimeAndProjection)
{
  const Path path(Geometry{});
  const auto projection = path.project(11.25, -0.5);
  EXPECT_NEAR(projection.s, 11.25, 1e-9);
  EXPECT_NEAR(projection.lateral, -0.5, 1e-9);
  const auto ref = path.horizon(projection.s, 5);
  ASSERT_EQ(ref.points.size(), 80U);
  EXPECT_NEAR(ref.points.front().pose.position.x, 11.75, 1e-8);
  EXPECT_EQ(ref.points.front().time_from_start.nanosec, 100000000U);
  EXPECT_EQ(ref.points.back().time_from_start.sec, 8);
  EXPECT_TRUE(detail::hasMppiTimeStep(ref));
  EXPECT_THROW(path.horizon(145, 5), std::out_of_range);
}

TEST(Scenario, ArcAndStop)
{
  Geometry g;
  g.type = "arc";
  g.radius = 20;
  g.length = 40;
  const Path arc(g);
  const auto quarter = arc.at(10 * M_PI);
  EXPECT_NEAR(quarter.x, 20, 1e-4);
  EXPECT_NEAR(quarter.y, 20, 1e-4);
  EXPECT_NEAR(quarter.yaw, M_PI / 2, 1e-4);
  g.type = "stop";
  g.length = 10;
  const auto ref = Path(g).horizon(0, 5, true);
  EXPECT_NEAR(ref.points.back().pose.position.x, 10, 1e-6);
  EXPECT_FLOAT_EQ(ref.points.back().longitudinal_velocity_mps, 0.0F);
  EXPECT_TRUE(detail::hasMppiTimeStep(ref));
}
}  // namespace autoware::mppi_optimizer::scenario
