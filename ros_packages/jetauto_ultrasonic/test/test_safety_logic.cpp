#include <gtest/gtest.h>
#include <vector>
#include "jetauto_ultrasonic/safety_logic.h"

using namespace jetauto_ultrasonic;

static Cmd mk(double vx, double vy, double wz)
{
  Cmd c;
  c.vx = vx;
  c.vy = vy;
  c.wz = wz;
  return c;
}

TEST(Gate, ClearPassesEverything)
{
  bool ch;
  Cmd o = applyGate(mk(0.3, 0.1, 0.5), GateLevel::CLEAR, ch);
  EXPECT_FALSE(ch);
  EXPECT_DOUBLE_EQ(o.vx, 0.3);
}

TEST(Gate, ForwardBlockedKillsOnlyForward)
{
  bool ch;
  Cmd o = applyGate(mk(0.3, 0.1, 0.5), GateLevel::FORWARD_BLOCKED, ch);
  EXPECT_TRUE(ch);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
  EXPECT_DOUBLE_EQ(o.vy, 0.1);
  EXPECT_DOUBLE_EQ(o.wz, 0.5);
  o = applyGate(mk(-0.2, 0.0, 0.0), GateLevel::FORWARD_BLOCKED, ch);  // reversing away is allowed
  EXPECT_FALSE(ch);
  EXPECT_DOUBLE_EQ(o.vx, -0.2);
}

TEST(Gate, StopKillsAll)
{
  bool ch;
  Cmd o = applyGate(mk(-0.2, 0.1, 0.5), GateLevel::STOPPED, ch);
  EXPECT_TRUE(ch);
  EXPECT_DOUBLE_EQ(o.vx + o.vy + o.wz, 0.0);
  applyGate(mk(0, 0, 0), GateLevel::STOPPED, ch);
  EXPECT_FALSE(ch);
}

TEST(Store, MergesNearbyAndPrunes)
{
  VirtualObstacleStore s(0.05);
  s.add(1.0, 1.0, 0.0);
  s.add(1.02, 1.0, 5.0);  // merged, refreshes stamp
  s.add(2.0, 1.0, 0.0);
  EXPECT_EQ(s.points().size(), 2u);
  s.prune(20.0, 16.0);  // first refreshed at t=5 survives, second (t=0) expires
  ASSERT_EQ(s.points().size(), 1u);
  EXPECT_DOUBLE_EQ(s.points()[0].x, 1.0);
}

TEST(Store, PaintsDiscInGrid)
{
  VirtualObstacleStore s;
  s.add(0.525, 0.525, 0.0);  // centre of cell (10,10) at 5 cm resolution
  std::vector<int8_t> grid(20 * 20, 0);
  size_t n = s.paint(grid, 20, 20, 0.05, 0.0, 0.0, 0.05);
  EXPECT_EQ(n, 5u);  // centre + 4-neighbours
  EXPECT_EQ(grid[10 * 20 + 10], 100);
  EXPECT_EQ(grid[10 * 20 + 11], 100);
  EXPECT_EQ(grid[11 * 20 + 11], 0);
  // Out-of-map point must not crash or paint
  VirtualObstacleStore far;
  far.add(-5.0, -5.0, 0.0);
  EXPECT_EQ(far.paint(grid, 20, 20, 0.05, 0.0, 0.0, 0.1), 0u);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
