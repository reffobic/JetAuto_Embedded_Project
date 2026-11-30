#include <gtest/gtest.h>
#include <cmath>
#include "jetauto_ultrasonic/range_filter.h"

using namespace jetauto_ultrasonic;

TEST(MedianFilter, RejectsSingleSpike)
{
  MedianFilter f(5);
  for (double v : { 1.0, 1.0, 0.05, 1.0, 1.0 })
    f.add(v);
  EXPECT_DOUBLE_EQ(f.value(), 1.0);
}

TEST(MedianFilter, IgnoresNaNAndEmptyIsNaN)
{
  MedianFilter f(3);
  EXPECT_TRUE(std::isnan(f.value()));
  f.add(std::nan(""));
  EXPECT_EQ(f.size(), 0u);
  f.add(0.5);
  EXPECT_DOUBLE_EQ(f.value(), 0.5);
}

TEST(Hysteresis, NeedsConfirmAndHasDeadband)
{
  Hysteresis h(0.25, 0.35, 2);
  EXPECT_FALSE(h.update(0.20));  // first close sample: not yet
  EXPECT_TRUE(h.update(0.20));   // confirmed
  EXPECT_TRUE(h.update(0.30));   // inside dead band: stays blocked
  EXPECT_TRUE(h.update(0.40));   // first clear sample
  EXPECT_FALSE(h.update(0.40));  // confirmed clear
  EXPECT_FALSE(h.update(0.30));  // dead band: stays clear
}

TEST(Hysteresis, StreakResetsOnInterruption)
{
  Hysteresis h(0.25, 0.35, 3);
  h.update(0.1);
  h.update(0.1);
  h.update(1.0);  // interrupts streak
  EXPECT_FALSE(h.update(0.1));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
