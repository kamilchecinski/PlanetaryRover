#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_slope_layer/elevation_slope_grid.hpp"

namespace rover_slope_layer
{
namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// Helper: populate a rectangular region with points lying on an analytical plane
void populatePlanarPatch(
  ElevationSlopeGrid & grid,
  double x_min, double x_max,
  double y_min, double y_max,
  double step,
  double slope_x, double slope_y,
  double z_offset,
  double stamp)
{
  for (double y = y_min; y <= y_max + 1e-6; y += step) {
    for (double x = x_min; x <= x_max + 1e-6; x += step) {
      const double z = slope_x * x + slope_y * y + z_offset;
      grid.addPoint(x, y, z, stamp);
    }
  }
}

TEST(ElevationSlopeGridTest, FlatGroundIsFreeSpace)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, 0.0, 0.0, 0.0, 1.0);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.0, 2.0, mx, my));

  EXPECT_NEAR(grid.computeSlopeDeg(mx, my, 1.0), 0.0, 1e-3);
  EXPECT_EQ(grid.computeCost(mx, my, 1.0), kFreeSpace);
}

TEST(ElevationSlopeGridTest, TenDegreeRampGetsGradedTraversableCost)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  const double tan_10 = std::tan(10.0 * kDegToRad);
  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, tan_10, 0.0, 0.0, 1.0);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.0, 2.0, mx, my));

  EXPECT_NEAR(grid.computeSlopeDeg(mx, my, 1.0), 10.0, 0.1);

  // Default config: safe=5 deg, lethal=20 deg, max_traversable_cost=150
  // 10 deg is 1/3 of the way across [5, 20] -> expected cost ~51
  const uint8_t cost = grid.computeCost(mx, my, 1.0);
  EXPECT_GT(cost, kFreeSpace);
  EXPECT_LT(cost, grid.config().max_traversable_cost);
  EXPECT_NEAR(static_cast<double>(cost), 51.0, 2.0);
}

TEST(ElevationSlopeGridTest, DiagonalFifteenDegreeRampComputesFull2DGradient)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  // Equal X and Y slope components whose combined magnitude equals tan(15 deg)
  const double comp = std::tan(15.0 * kDegToRad) / std::sqrt(2.0);
  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, comp, comp, 0.5, 1.0);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.0, 2.0, mx, my));

  EXPECT_NEAR(grid.computeSlopeDeg(mx, my, 1.0), 15.0, 0.1);
  const uint8_t cost = grid.computeCost(mx, my, 1.0);
  EXPECT_NEAR(static_cast<double>(cost), 100.0, 2.0);
}

TEST(ElevationSlopeGridTest, TwentyEightDegreeHazardRidgeIsLethal)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  const double tan_28 = std::tan(28.0 * kDegToRad);
  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, tan_28, 0.0, 0.0, 1.0);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.0, 2.0, mx, my));

  EXPECT_NEAR(grid.computeSlopeDeg(mx, my, 1.0), 28.0, 0.1);
  EXPECT_EQ(grid.computeCost(mx, my, 1.0), kLethalObstacle);
}

TEST(ElevationSlopeGridTest, VerticalBoulderStepIsLethal)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  // Start with flat ground
  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, 0.0, 0.0, 0.0, 1.0);

  // Case A: Intra-cell vertical jump (ground + boulder side in the same cell at the same scan)
  grid.addPoint(2.05, 2.05, 0.35, 1.0);
  unsigned int mx_a = 0;
  unsigned int my_a = 0;
  ASSERT_TRUE(grid.worldToMap(2.05, 2.05, mx_a, my_a));
  EXPECT_EQ(grid.computeCost(mx_a, my_a, 1.0), kLethalObstacle);

  // Case B: Sharp cliff/step between neighboring cells (0.0 m -> 0.40 m)
  grid.addPoint(2.55, 2.55, 0.40, 2.0);
  // Push enough scans or check a fresh cell adjacent to flat ground
  ElevationSlopeGrid cliff_grid;
  cliff_grid.resize(40, 40, 0.10, 0.0, 0.0);
  populatePlanarPatch(cliff_grid, 1.0, 2.0, 1.0, 3.0, 0.10, 0.0, 0.0, 0.0, 1.0);
  populatePlanarPatch(cliff_grid, 2.1, 3.0, 1.0, 3.0, 0.10, 0.0, 0.0, 0.50, 1.0);

  unsigned int mx_cliff = 0;
  unsigned int my_cliff = 0;
  ASSERT_TRUE(cliff_grid.worldToMap(2.05, 2.05, mx_cliff, my_cliff));
  EXPECT_EQ(cliff_grid.computeCost(mx_cliff, my_cliff, 1.0), kLethalObstacle);
}

TEST(ElevationSlopeGridTest, RollingWindowShiftPreservesWorldTerrain)
{
  ElevationSlopeGrid grid;
  grid.resize(40, 40, 0.10, 0.0, 0.0);

  const double tan_10 = std::tan(10.0 * kDegToRad);
  populatePlanarPatch(grid, 1.5, 3.5, 1.5, 3.5, 0.10, tan_10, 0.0, 0.0, 1.0);

  // Shift rolling window origin forward by (+1.0 m, +0.5 m)
  grid.updateOrigin(1.0, 0.5);

  // World point (2.5, 2.5) should still map into the grid with its 10 deg ramp intact
  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.5, 2.5, mx, my));
  EXPECT_NEAR(grid.computeSlopeDeg(mx, my, 1.0), 10.0, 0.1);

  // Newly exposed region at (4.5, 4.0) should have no observations yet
  unsigned int mx_new = 0;
  unsigned int my_new = 0;
  ASSERT_TRUE(grid.worldToMap(4.5, 4.0, mx_new, my_new));
  EXPECT_EQ(grid.computeCost(mx_new, my_new, 1.0), kNoInformation);
}

TEST(ElevationSlopeGridTest, ObservationPersistenceExpiresStaleCells)
{
  SlopeGridConfig cfg;
  cfg.observation_persistence = 5.0;  // expire after 5 seconds

  ElevationSlopeGrid grid(cfg);
  grid.resize(40, 40, 0.10, 0.0, 0.0);
  populatePlanarPatch(grid, 1.0, 3.0, 1.0, 3.0, 0.10, 0.0, 0.0, 0.0, 10.0);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(grid.worldToMap(2.0, 2.0, mx, my));

  EXPECT_EQ(grid.computeCost(mx, my, 14.0), kFreeSpace);
  EXPECT_EQ(grid.computeCost(mx, my, 16.0), kNoInformation);
}

TEST(ElevationSlopeGridTest, RejectsNaNAndOutOfBoundsPoints)
{
  ElevationSlopeGrid grid;
  grid.resize(20, 20, 0.10, 0.0, 0.0);  // covers [0.0, 2.0)

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  EXPECT_FALSE(grid.addPoint(nan, 1.0, 0.0, 1.0));
  EXPECT_FALSE(grid.addPoint(1.0, inf, 0.0, 1.0));
  EXPECT_FALSE(grid.addPoint(-0.5, 1.0, 0.0, 1.0));
  EXPECT_FALSE(grid.addPoint(2.5, 1.0, 0.0, 1.0));
}

}  // namespace
}  // namespace rover_slope_layer