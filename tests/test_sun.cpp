#include "../src/sun.h"
#include <gtest/gtest.h>
#include <set>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <zlib.h>
#include "./samples.h"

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

TEST(TestSunRange, IsZeroOnFlatGround) {
  EXPECT_EQ(mcmap::sun::range(flat()), 0);
}

TEST(TestSunRange, MeasuresTheTallestColumnAboveTheLowest) {
  Field f = flat();
  f.terrain[f.index(3, 3)] = 20;
  f.terrain[f.index(4, 4)] = -5;

  EXPECT_EQ(mcmap::sun::range(f), 25);
}

TEST(TestSunRange, IgnoresColumnsWithNoSolidBlock) {
  Field f;
  f.resize(0, 0, 4, 4);
  f.terrain[f.index(1, 1)] = 10;
  f.terrain[f.index(2, 2)] = 12;

  EXPECT_EQ(mcmap::sun::range(f), 2);
}

TEST(TestSunRange, IsZeroOnAnEmptyField) {
  EXPECT_EQ(mcmap::sun::range(Field()), 0);
}

namespace {

void writeBigEndian(std::ofstream &out, uint32_t value, size_t bytes) {
  for (size_t i = bytes; i-- > 0;)
    out.put(char((value >> (i * 8)) & 0xff));
}

// Write a region file holding the sample chunk at one chunk position.
std::filesystem::path writeRegion(const std::string &name, int32_t chunkX,
                                  int32_t chunkZ) {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / ("mcmap_sun_" + name);
  std::filesystem::create_directories(dir);

  uLongf compressedSize = compressBound(chunk_nbt_len);
  std::vector<uint8_t> compressed(compressedSize);
  compress(compressed.data(), &compressedSize, chunk_nbt, chunk_nbt_len);

  const std::filesystem::path file =
      dir / fmt::format("r.{}.{}.mca", chunkX >> 5, chunkZ >> 5);
  std::ofstream out(file, std::ios::binary);

  const uint16_t slot = ((chunkZ & 0x1f) << 5) + (chunkX & 0x1f);

  for (uint16_t i = 0; i < REGIONSIZE * REGIONSIZE; i++)
    writeBigEndian(out, i == slot ? (2 << 8) | 1 : 0, 4);

  for (uint16_t i = 0; i < REGIONSIZE * REGIONSIZE; i++)
    writeBigEndian(out, 0, 4);

  writeBigEndian(out, uint32_t(compressedSize) + 1, 4);
  out.put(char(2)); // zlib
  out.write((const char *)compressed.data(), compressedSize);

  return dir;
}

size_t filled(const Field &f) {
  size_t count = 0;

  for (const int16_t column : f.terrain)
    if (column >= mcmap::constants::min_y)
      count++;

  return count;
}

} // namespace

TEST(TestSunLoad, ReadsEveryColumnOfAChunkAtTheOrigin) {
  const auto dir = writeRegion("origin", 0, 0);

  EXPECT_EQ(filled(mcmap::sun::load(dir, 0, 0, 16, 16)), 256u);
}

// A region file covers 512 blocks, so a block coordinate needs two shifts to
// reach a region index. Getting that wrong finds no file at all.
TEST(TestSunLoad, FindsAChunkFarFromTheOrigin) {
  const auto dir = writeRegion("far", 100, 100);

  EXPECT_EQ(filled(mcmap::sun::load(dir, 1600, 1600, 16, 16)), 256u);
}

TEST(TestSunLoad, LeavesColumnsOutsideAnyChunkEmpty) {
  const auto dir = writeRegion("gap", 0, 0);

  EXPECT_EQ(filled(mcmap::sun::load(dir, 64, 64, 16, 16)), 0u);
}

TEST(TestSunLoad, ReturnsAnEmptyFieldForAMissingDirectory) {
  const Field f = mcmap::sun::load("/nonexistent/mcmap/regions", 0, 0, 16, 16);

  EXPECT_EQ(filled(f), 0u);
}

TEST(TestSunHeightmap, CountsFromTheGivenWorldFloor) {
  std::vector<int64_t> packed(37, 0);
  packed[0] = int64_t(70);

  int16_t modern[256], legacy[256];
  ASSERT_TRUE(mcmap::sun::unpack_heightmap(packed, modern));
  ASSERT_TRUE(mcmap::sun::unpack_heightmap(packed, legacy, 0));

  EXPECT_EQ(modern[0], 70 + mcmap::constants::min_y - 1);
  EXPECT_EQ(legacy[0], 70 - 1);
}
