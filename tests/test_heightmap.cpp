#include "../src/heightmap.h"
#include <gtest/gtest.h>

using mcmap::heightmap::Field;

// The chunk NBT stores MOTION_BLOCKING as 256 entries of 9 bits, packed into
// a long array. Chunks from 1.16 onward waste the top 4 bits of each long
// rather than let an entry straddle a boundary.
TEST(TestHeightmapUnpack, ReadsEntriesFromNonStraddlingLongs) {
  std::vector<int64_t> packed(37, 0);
  packed[0] = (int64_t(100) << 0) | (int64_t(5) << 54); // entries 0 and 6
  packed[1] = int64_t(42);                              // entry 7

  int16_t out[256];
  ASSERT_TRUE(mcmap::heightmap::unpack(packed, out));

  // A heightmap entry counts from the bottom of the world, and names the
  // block above the highest solid one.
  EXPECT_EQ(out[0], 100 + mcmap::constants::min_y - 1);
  EXPECT_EQ(out[6], 5 + mcmap::constants::min_y - 1);
  EXPECT_EQ(out[7], 42 + mcmap::constants::min_y - 1);
}

TEST(TestHeightmapUnpack, ReadsAnEntryThatStraddlesTwoLongs) {
  std::vector<int64_t> packed(36, 0);
  // Entry 7 occupies bits 63 to 71, so one bit sits in the first long.
  const uint64_t value = 0x1ff;
  packed[0] = int64_t(uint64_t(value) << 63);
  packed[1] = int64_t(value >> 1);

  int16_t out[256];
  ASSERT_TRUE(mcmap::heightmap::unpack(packed, out));

  EXPECT_EQ(out[7], 511 + mcmap::constants::min_y - 1);
}

TEST(TestHeightmapUnpack, AnEmptyColumnSitsBelowTheWorld) {
  std::vector<int64_t> packed(37, 0);

  int16_t out[256];
  ASSERT_TRUE(mcmap::heightmap::unpack(packed, out));

  EXPECT_LT(out[0], mcmap::constants::min_y);
}

TEST(TestHeightmapUnpack, CountsFromTheGivenWorldFloor) {
  std::vector<int64_t> packed(37, 0);
  packed[0] = int64_t(70);

  int16_t modern[256], legacy[256];
  ASSERT_TRUE(mcmap::heightmap::unpack(packed, modern));
  ASSERT_TRUE(mcmap::heightmap::unpack(packed, legacy, 0));

  EXPECT_EQ(modern[0], 70 + mcmap::constants::min_y - 1);
  EXPECT_EQ(legacy[0], 70 - 1);
}

TEST(TestHeightmapUnpack, RejectsAnUnusableArray) {
  int16_t out[256];

  EXPECT_FALSE(mcmap::heightmap::unpack(std::vector<int64_t>(12), out));
  EXPECT_FALSE(mcmap::heightmap::unpack(std::vector<int64_t>(), out));
}

TEST(TestHeightmapField, StartsEveryColumnBelowTheWorld) {
  Field f;
  f.resize(-8, -8, 16, 16);

  ASSERT_EQ(f.terrain.size(), 256u);
  EXPECT_LT(f.terrain[0], mcmap::constants::min_y);
}

TEST(TestHeightmapField, IndexesRowMajorFromTheMinimumCorner) {
  Field f;
  f.resize(-8, -8, 16, 16);

  EXPECT_EQ(f.index(-8, -8), 0u);
  EXPECT_EQ(f.index(-7, -8), 1u);
  EXPECT_EQ(f.index(-8, -7), 16u);
}

TEST(TestHeightmapField, KnowsWhatItCovers) {
  Field f;
  f.resize(-8, -8, 16, 16);

  EXPECT_TRUE(f.contains(-8, -8));
  EXPECT_TRUE(f.contains(7, 7));
  EXPECT_FALSE(f.contains(8, 0));
  EXPECT_FALSE(f.contains(0, -9));
}
