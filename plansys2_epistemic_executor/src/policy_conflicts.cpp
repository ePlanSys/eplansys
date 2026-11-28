// Copyright 2026 Intelligent Robotics Lab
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

#include "plansys2_epistemic_executor/policy_conflicts.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

namespace plansys2
{

namespace
{

/// Whether `earlier` runs whenever `later` does. Every item lists all the
/// observations on its path in order, so an item is on another's path when its
/// own list is the beginning of the other's.
bool on_path(
  const plansys2_msgs::msg::PlanItem & earlier, const plansys2_msgs::msg::PlanItem & later)
{
  const auto count = earlier.given_items.size();
  return count <= later.given_items.size() &&
         std::equal(
    earlier.given_items.begin(), earlier.given_items.end(), later.given_items.begin()) &&
         std::equal(
    earlier.given_outcomes.begin(), earlier.given_outcomes.end(), later.given_outcomes.begin());
}

}  // namespace

std::vector<std::pair<std::uint32_t, std::uint32_t>> order_conflicts(
  plansys2_msgs::msg::Plan & plan, const Independence & independent)
{
  std::vector<std::pair<std::uint32_t, std::uint32_t>> ordered;
  if (!plan.temporal || !independent) {
    return ordered;
  }

  // Everything that has ended by the time an item starts, directly or through
  // another item. Items only name items written before them, so one pass in
  // order has every set it needs.
  std::vector<std::set<std::uint32_t>> ended(plan.items.size());

  for (std::uint32_t later = 0; later < plan.items.size(); ++later) {
    auto & item = plan.items[later];
    const auto wait_for = [&](std::uint32_t other) {
        ended[later].insert(other);
        ended[later].insert(ended[other].begin(), ended[other].end());
      };
    for (const auto other : item.starts_after) {
      wait_for(other);
    }
    for (const auto other : item.given_items) {
      wait_for(other);
    }

    // Latest first: waiting for one item often implies the ones before it.
    for (std::uint32_t earlier = later; earlier-- > 0; ) {
      if (ended[later].count(earlier) || !on_path(plan.items[earlier], item) ||
        independent(plan.items[earlier], item))
      {
        continue;
      }
      item.starts_after.push_back(earlier);
      wait_for(earlier);
      ordered.emplace_back(earlier, later);
    }
  }
  return ordered;
}

}  // namespace plansys2
