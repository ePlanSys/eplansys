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

#ifndef PLANSYS2_EPISTEMIC_EXECUTOR__POLICY_CONFLICTS_HPP_
#define PLANSYS2_EPISTEMIC_EXECUTOR__POLICY_CONFLICTS_HPP_

#include <cstdint>
#include <utility>
#include <vector>

#include "plansys2_epistemic_executor/policy_parallel.hpp"
#include "plansys2_msgs/msg/plan.hpp"

namespace plansys2
{

/**
 * @brief Make every pair of overlapping items that conflict classically wait
 * for each other.
 *
 * The planner overlaps two items of a temporal policy when their epistemic
 * updates commute. It plans over the epistemic task alone, so it cannot see a
 * conflict only the PDDL domain states: two actions that write one fact, or
 * one that removes what the other needs. For each pair that may run at once
 * and that `independent` refuses, the later item is made to wait for the
 * earlier one.
 *
 * Waiting longer keeps what the planner proved. The belief depends only on
 * which items have ended, and an added wait only removes some of the orders in
 * which items can end; it adds none.
 *
 * Two items on different branches never both run and are left alone. A plan
 * that is not temporal is not changed.
 *
 * @return The pairs that were ordered, as (earlier, later).
 */
std::vector<std::pair<std::uint32_t, std::uint32_t>> order_conflicts(
  plansys2_msgs::msg::Plan & plan, const Independence & independent);

}  // namespace plansys2

#endif  // PLANSYS2_EPISTEMIC_EXECUTOR__POLICY_CONFLICTS_HPP_
