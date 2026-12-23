#include <gtest/gtest.h>

#include <thread>

#include "manip_cell_interfaces/action/pick_place.hpp"
#include "manip_cell_skills/cycle_stats.hpp"

using manip_cell_skills::CycleStats;
using Result = manip_cell_interfaces::action::PickPlace::Result;

TEST(CycleStats, StartsEmpty)
{
  const auto stats = CycleStats().snapshot();
  EXPECT_EQ(stats.goals, 0);
  EXPECT_EQ(stats.count(Result::SUCCESS), 0);
  EXPECT_DOUBLE_EQ(stats.average_cycle_time, 0.0);
}

TEST(CycleStats, FailuresDoNotChangeTheAverageTime)
{
  CycleStats stats;
  stats.record(Result::SUCCESS, 8.0);
  stats.record(Result::PLANNING_FAILED, 1.0);
  stats.record(Result::SUCCESS, 10.0);
  stats.record(Result::GRASP_FAILED, 3.0);

  const auto snapshot = stats.snapshot();
  EXPECT_EQ(snapshot.goals, 4);
  EXPECT_EQ(snapshot.count(Result::SUCCESS), 2);
  EXPECT_EQ(snapshot.count(Result::PLANNING_FAILED), 1);
  EXPECT_EQ(snapshot.last_code, Result::GRASP_FAILED);
  EXPECT_DOUBLE_EQ(snapshot.last_cycle_time, 10.0);
  EXPECT_DOUBLE_EQ(snapshot.average_cycle_time, 9.0);
}

TEST(CycleStats, CountsCorrectlyFromTwoThreads)
{
  CycleStats stats;
  const auto record_many = [&stats]() {
      for (int i = 0; i < 10000; ++i) {
        stats.record(Result::SUCCESS, 1.0);
      }
    };
  std::thread first(record_many);
  std::thread second(record_many);
  first.join();
  second.join();
  EXPECT_EQ(stats.snapshot().goals, 20000);
}
