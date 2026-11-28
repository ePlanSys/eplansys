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

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "plansys2_epistemic_executor/policy.hpp"
#include "plansys2_epistemic_executor/policy_conflicts.hpp"

using plansys2::order_conflicts;
using Pairs = std::vector<std::pair<std::uint32_t, std::uint32_t>>;
using Plan = plansys2_msgs::msg::Plan;
using PlanItem = plansys2_msgs::msg::PlanItem;

namespace
{

PlanItem item(
  const std::string & action, const std::vector<std::uint32_t> & starts_after = {},
  const std::vector<std::uint32_t> & given_items = {},
  const std::vector<std::string> & given_outcomes = {})
{
  PlanItem out;
  out.action = action;
  out.duration = 1.0f;
  out.starts_after = starts_after;
  out.given_items = given_items;
  out.given_outcomes = given_outcomes;
  return out;
}

Plan temporal(const std::vector<PlanItem> & items)
{
  Plan plan;
  plan.temporal = true;
  plan.items = items;
  return plan;
}

/// Two actions conflict when both names end in the same character: "a1", "b1".
bool independent(const PlanItem & a, const PlanItem & b)
{
  return a.action.back() != b.action.back();
}

}  // namespace

TEST(PolicyConflicts, an_overlapping_conflict_makes_the_later_item_wait)
{
  auto plan = temporal({item("a1"), item("b2"), item("c1")});

  EXPECT_EQ(order_conflicts(plan, independent), (Pairs{{0, 2}}));
  EXPECT_TRUE(plan.items[1].starts_after.empty());
  EXPECT_EQ(plan.items[2].starts_after, (std::vector<std::uint32_t>{0}));
  EXPECT_EQ(plansys2::Policy::validate(plan), "");
}

TEST(PolicyConflicts, items_already_ordered_are_left_alone)
{
  // c1 waits for a1 through b2, which is as good as waiting for it directly.
  auto plan = temporal({item("a1"), item("b2", {0}), item("c1", {1})});
  const auto before = plan;

  EXPECT_TRUE(order_conflicts(plan, independent).empty());
  EXPECT_EQ(plan, before);
}

TEST(PolicyConflicts, alternatives_do_not_wait_for_each_other)
{
  // Only one of the two reports runs. If one waited for the other, neither the
  // wait nor the mission would make sense: a skipped item skips its waiters.
  auto plan = temporal(
    {item("look"), item("a1", {0}, {0}, {"seen"}), item("b1", {0}, {0}, {"unseen"})});
  const auto before = plan;

  EXPECT_TRUE(order_conflicts(plan, independent).empty());
  EXPECT_EQ(plan, before);
}

TEST(PolicyConflicts, an_item_above_a_branch_conflicts_with_one_below_it)
{
  auto plan = temporal({item("look"), item("a1"), item("b1", {0}, {0}, {"seen"})});

  EXPECT_EQ(order_conflicts(plan, independent), (Pairs{{1, 2}}));
  EXPECT_EQ(plan.items[2].starts_after, (std::vector<std::uint32_t>{0, 1}));
}

TEST(PolicyConflicts, a_chain_of_conflicts_waits_only_for_the_last)
{
  auto plan = temporal({item("a1"), item("b1"), item("c1")});

  EXPECT_EQ(order_conflicts(plan, independent), (Pairs{{0, 1}, {1, 2}}));
  EXPECT_EQ(plan.items[2].starts_after, (std::vector<std::uint32_t>{1}));
}

TEST(PolicyConflicts, an_untimed_plan_is_not_changed)
{
  auto plan = temporal({item("a1"), item("b1")});
  plan.temporal = false;
  const auto before = plan;

  EXPECT_TRUE(order_conflicts(plan, independent).empty());
  EXPECT_EQ(plan, before);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
