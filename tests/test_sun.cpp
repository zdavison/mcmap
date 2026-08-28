#include "../src/sun.h"
#include <gtest/gtest.h>
#include <set>
#include <algorithm>
#include <cmath>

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

// The terms are normalised, so only their ratio is fixed. An azimuth of 180
// degrees puts the sun due south, which is where the `dark` face of an NW
// render looks, so that wall takes the full horizontal term.
TEST(TestSunFaces, TheTopAndWallTermsFollowTheElevation) {
  const auto low = mcmap::sun::faces({180.f, 30.f}, Map::NW);
  EXPECT_NEAR(low.top / low.left, std::tan(30.f * 3.14159265f / 180.f), 1e-4);

  const auto even = mcmap::sun::faces({180.f, 45.f}, Map::NW);
  EXPECT_NEAR(even.top, even.left, 1e-5);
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

// The chunk NBT stores MOTION_BLOCKING as 256 entries of 9 bits, packed into
// a long array. Chunks from 1.16 onward waste the top 4 bits of each long
// rather than let an entry straddle a boundary.
TEST(TestSunHeightmap, ReadsEntriesFromNonStraddlingLongs) {
  std::vector<int64_t> packed(37, 0);
  packed[0] = (int64_t(100) << 0) | (int64_t(5) << 54); // entries 0 and 6
  packed[1] = int64_t(42);                              // entry 7

  int16_t out[256];
  ASSERT_TRUE(mcmap::sun::unpack_heightmap(packed, out));

  // A heightmap entry counts from the bottom of the world, and names the
  // block above the highest solid one.
  EXPECT_EQ(out[0], 100 + mcmap::constants::min_y - 1);
  EXPECT_EQ(out[6], 5 + mcmap::constants::min_y - 1);
  EXPECT_EQ(out[7], 42 + mcmap::constants::min_y - 1);
}

TEST(TestSunHeightmap, ReadsAnEntryThatStraddlesTwoLongs) {
  std::vector<int64_t> packed(36, 0);
  // Entry 7 occupies bits 63 to 71, so one bit sits in the first long.
  const uint64_t value = 0x1ff;
  packed[0] = int64_t(uint64_t(value) << 63);
  packed[1] = int64_t(value >> 1);

  int16_t out[256];
  ASSERT_TRUE(mcmap::sun::unpack_heightmap(packed, out));

  EXPECT_EQ(out[7], 511 + mcmap::constants::min_y - 1);
}

TEST(TestSunHeightmap, AnEmptyColumnSitsBelowTheWorld) {
  std::vector<int64_t> packed(37, 0);

  int16_t out[256];
  ASSERT_TRUE(mcmap::sun::unpack_heightmap(packed, out));

  EXPECT_LT(out[0], mcmap::constants::min_y);
}

TEST(TestSunHeightmap, RejectsAnUnusableArray) {
  int16_t out[256];

  EXPECT_FALSE(mcmap::sun::unpack_heightmap(std::vector<int64_t>(12), out));
  EXPECT_FALSE(mcmap::sun::unpack_heightmap(std::vector<int64_t>(), out));
}

TEST(TestSunMargin, MatchesTheHeightRangeAtFortyFiveDegrees) {
  EXPECT_EQ(mcmap::sun::margin({135.f, 45.f}, 100), 100);
}

TEST(TestSunMargin, ShrinksAsTheSunRises) {
  EXPECT_LT(mcmap::sun::margin({135.f, 80.f}, 100),
            mcmap::sun::margin({135.f, 20.f}, 100));
}

TEST(TestSunMargin, ClampsALowSun) {
  EXPECT_EQ(mcmap::sun::margin({135.f, 0.5f}, 384), 256);
}

TEST(TestSunMargin, IsZeroAtNight) {
  EXPECT_EQ(mcmap::sun::margin({135.f, -5.f}, 384), 0);
}

// The brightest visible face always takes the full sun. Without that, a low
// sun leaves every face part-lit, and a cast shadow barely reads.
TEST(TestSunFaces, TheBrightestFaceTakesTheFullSun) {
  for (float elevation = 5.f; elevation <= 85.f; elevation += 10.f) {
    const auto f = mcmap::sun::faces({135.f, elevation}, Map::NW);

    EXPECT_FLOAT_EQ(std::max({f.top, f.left, f.right}), 1.f)
        << "at elevation " << elevation;
  }
}

TEST(TestSunFaces, NormalisingKeepsTheRatioBetweenFaces) {
  const auto raw = mcmap::sun::faces({170.f, 30.f}, Map::NW);

  // The south wall still outshines the east wall under a southern sun.
  EXPECT_GT(raw.left, raw.right);
}
