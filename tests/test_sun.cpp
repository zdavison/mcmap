#include "../src/sun.h"
#include <gtest/gtest.h>
#include <set>

using mcmap::sun::Angles;
using mcmap::sun::Field;

namespace {

// A flat field over [-20, 20] on both axes, at ground level 0.
Field flat() {
  Field f;
  f.resize(-20, -20, 41, 41);
  std::fill(f.terrain.begin(), f.terrain.end(), 0);
  return f;
}

} // namespace

TEST(TestSunDirection, PointsNorthAtAzimuthZero) {
  const auto d = mcmap::sun::horizontal({0.f, 45.f});

  EXPECT_NEAR(d.x, 0.f, 1e-5);
  EXPECT_NEAR(d.z, -1.f, 1e-5);
}

TEST(TestSunDirection, PointsEastAtAzimuthNinety) {
  const auto d = mcmap::sun::horizontal({90.f, 45.f});

  EXPECT_NEAR(d.x, 1.f, 1e-5);
  EXPECT_NEAR(d.z, 0.f, 1e-5);
}

TEST(TestSunFaces, TopIsSineOfElevation) {
  const auto f = mcmap::sun::faces({135.f, 30.f}, Map::NW);

  EXPECT_NEAR(f.top, 0.5f, 1e-5);
}

TEST(TestSunFaces, SouthWallIsBrighterUnderASouthernSun) {
  // In NW, `dark` faces south and `light` faces east. An azimuth of 170
  // degrees puts the sun almost due south.
  const auto f = mcmap::sun::faces({170.f, 30.f}, Map::NW);

  EXPECT_GT(f.left, f.right);
}

TEST(TestSunFaces, WallsTurnedAwayGetNoDirectLight) {
  // An azimuth of 350 degrees puts the sun almost due north, so neither the
  // south wall nor the east wall of an NW render sees it.
  const auto f = mcmap::sun::faces({350.f, 30.f}, Map::NW);

  EXPECT_FLOAT_EQ(f.left, 0.f);
  EXPECT_FLOAT_EQ(f.right, 0.f);
}

TEST(TestSunFaces, EveryTermStaysInTheUnitRange) {
  for (const auto orientation : {Map::NW, Map::NE, Map::SE, Map::SW}) {
    for (float azimuth = 0.f; azimuth < 360.f; azimuth += 7.f) {
      for (float elevation = -90.f; elevation <= 90.f; elevation += 11.f) {
        const auto f = mcmap::sun::faces({azimuth, elevation}, orientation);

        for (const float term : {f.top, f.left, f.right}) {
          EXPECT_GE(term, 0.f);
          EXPECT_LE(term, 1.f);
        }
      }
    }
  }
}

TEST(TestSunSweep, FlatGroundIsLitEverywhere) {
  Field f = flat();
  mcmap::sun::sweep(f, {90.f, 45.f});

  for (int32_t x = -20; x <= 20; x++)
    for (int32_t z = -20; z <= 20; z++)
      EXPECT_TRUE(f.lit(x, z, 0)) << "at " << x << ", " << z;
}

TEST(TestSunSweep, ATowerShadowsTheGroundAwayFromTheSun) {
  Field f = flat();
  f.terrain[f.index(10, 0)] = 20;

  // The sun sits due east at 45 degrees, so the shadow falls west.
  mcmap::sun::sweep(f, {90.f, 45.f});

  EXPECT_FALSE(f.lit(9, 0, 0));
  EXPECT_FALSE(f.lit(0, 0, 0));
  EXPECT_TRUE(f.lit(11, 0, 0)) << "the column upwind of the tower is lit";
  EXPECT_TRUE(f.lit(-11, 0, 0)) << "the shadow ends after 20 blocks";
}

TEST(TestSunSweep, ATowerShadowEndsAtTheRayHeight) {
  Field f = flat();
  f.terrain[f.index(10, 0)] = 20;

  mcmap::sun::sweep(f, {90.f, 45.f});

  // One block west of a tower of height 20, under a 45 degree sun, the ray
  // sits at height 19.
  EXPECT_TRUE(f.lit(9, 0, 19));
  EXPECT_FALSE(f.lit(9, 0, 18));
}

TEST(TestSunSweep, OppositeAzimuthsMirrorTheShadow) {
  Field east = flat(), west = flat();
  east.terrain[east.index(0, 0)] = 20;
  west.terrain[west.index(0, 0)] = 20;

  mcmap::sun::sweep(east, {90.f, 45.f});
  mcmap::sun::sweep(west, {270.f, 45.f});

  for (int32_t x = 1; x <= 15; x++) {
    EXPECT_EQ(east.horizon[east.index(-x, 0)], west.horizon[west.index(x, 0)])
        << "at offset " << x;
    EXPECT_GT(east.horizon[east.index(-x, 0)], 0)
        << "the shadow must be above ground at offset " << x;
  }
}

TEST(TestSunSweep, ADiagonalShadowHasNoGaps) {
  Field f = flat();
  f.terrain[f.index(0, 0)] = 20;

  // The sun sits north-east, so the shadow runs south-west.
  mcmap::sun::sweep(f, {45.f, 45.f});

  for (int32_t step = 1; step <= 10; step++)
    EXPECT_FALSE(f.lit(-step, step, 0)) << "at step " << step;
}

TEST(TestSunSweep, NightLeavesEveryColumnLit) {
  Field f = flat();
  f.terrain[f.index(0, 0)] = 200;

  mcmap::sun::sweep(f, {90.f, -10.f});

  for (int32_t x = -20; x <= 20; x++)
    EXPECT_TRUE(f.lit(x, 0, 0)) << "at " << x;
}

TEST(TestSunLevel, FullSunAndFullTorchClampToOne) {
  EXPECT_FLOAT_EQ(mcmap::sun::level(1.f, 1.f, 1.f), 1.f);
}

TEST(TestSunLevel, ShadowKeepsTheAmbientFloor) {
  EXPECT_FLOAT_EQ(mcmap::sun::level(1.f, 0.f, 0.f),
                  mcmap::constants::sun_ambient);
}

TEST(TestSunLevel, ATorchLightsAWallTheSunCannotReach) {
  const float dark = mcmap::sun::level(0.f, 0.f, 0.f);
  const float torchlit = mcmap::sun::level(0.f, 0.f, 1.f);

  EXPECT_GT(torchlit, dark);
}

TEST(TestSunLevel, SnapsToTheBandCount) {
  std::set<float> levels;

  for (float direct = 0.f; direct <= 1.f; direct += 0.01f)
    levels.insert(mcmap::sun::level(direct, 1.f, 0.f));

  EXPECT_LE(levels.size(), mcmap::constants::sun_bands);
}
