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

#include "reference.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>

#include <lanelet2_core/LaneletMap.h>

namespace autoware::mppi_optimizer::scenario
{
std::vector<Pose> centerline(const std::string & filename, const std::vector<int64_t> & ids)
{
  if (ids.empty()) throw std::invalid_argument("Specify ordered lanelet_ids");
  const auto map = autoware::experimental::lanelet2_utils::load_mgrs_coordinate_map(filename, 0.5);
  if (!map) throw std::runtime_error("Unable to load " + filename);
  std::vector<Pose> points;
  for (const auto id : ids) {
    const auto lane = map->laneletLayer.get(id);
    const auto line = lane.centerline();
    if (line.size() < 2) throw std::invalid_argument("Empty lanelet centerline");
    if (
      !points.empty() &&
      std::hypot(line.front().x() - points.back().x, line.front().y() - points.back().y) > 1.0) {
      throw std::invalid_argument("Disconnected lanelet " + std::to_string(id));
    }
    for (const auto & p : line) points.push_back({p.x(), p.y(), 0, p.z()});
  }
  return points;
}
}  // namespace autoware::mppi_optimizer::scenario
