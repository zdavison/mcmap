#include "../src/heightmap.h"
#include "./samples.h"
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <gtest/gtest.h>
#include <zlib.h>

using mcmap::heightmap::Field;

// The chunk NBT stores MOTION_BLOCKING as 256 entries of 9 bits, packed into
// a long array. Chunks from 1.16 onward waste the top bit of each long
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

namespace {

void writeBigEndian(std::ofstream &out, uint32_t value, size_t bytes) {
  for (size_t i = bytes; i-- > 0;)
    out.put(char((value >> (i * 8)) & 0xff));
}

// Write a region file holding one chunk's raw NBT at one chunk position.
std::filesystem::path writeRegionWithNBT(const std::string &name,
                                         int32_t chunkX, int32_t chunkZ,
                                         const uint8_t *nbt, size_t nbtLen) {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / ("mcmap_heightmap_" + name);
  std::filesystem::create_directories(dir);

  uLongf compressedSize = compressBound(uLong(nbtLen));
  std::vector<uint8_t> compressed(compressedSize);
  compress(compressed.data(), &compressedSize, nbt, uLong(nbtLen));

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

// Write a region file holding the sample chunk at one chunk position.
std::filesystem::path writeRegion(const std::string &name, int32_t chunkX,
                                  int32_t chunkZ) {
  return writeRegionWithNBT(name, chunkX, chunkZ, chunk_nbt, chunk_nbt_len);
}

void appendBigEndian(std::vector<uint8_t> &out, uint32_t value, size_t bytes) {
  for (size_t i = bytes; i-- > 0;)
    out.push_back(uint8_t((value >> (i * 8)) & 0xff));
}

void appendTagHeader(std::vector<uint8_t> &out, uint8_t tagId,
                     const std::string &name) {
  out.push_back(tagId);
  appendBigEndian(out, uint32_t(name.size()), 2);
  out.insert(out.end(), name.begin(), name.end());
}

// A minimal chunk whose MOTION_BLOCKING tag is a TAG_Int rather than the
// TAG_Long_Array real chunks use, to exercise the wrong-type guard.
std::vector<uint8_t> chunkWithWrongTypedMotionBlocking() {
  std::vector<uint8_t> nbt;

  appendTagHeader(nbt, 0x0a, ""); // root TAG_Compound

  appendTagHeader(nbt, 0x03, "DataVersion"); // TAG_Int
  appendBigEndian(nbt, 2844, 4);

  appendTagHeader(nbt, 0x0a, "Heightmaps"); // TAG_Compound

  appendTagHeader(nbt, 0x03, "MOTION_BLOCKING"); // TAG_Int, not Long_Array
  appendBigEndian(nbt, 0, 4);

  nbt.push_back(0x00); // TAG_End of Heightmaps
  nbt.push_back(0x00); // TAG_End of root

  return nbt;
}

// A minimal chunk whose DataVersion is a TAG_String rather than an
// arithmetic tag, to exercise the wrong-type guard before get<int>() runs.
std::vector<uint8_t> chunkWithWrongTypedDataVersion() {
  std::vector<uint8_t> nbt;

  appendTagHeader(nbt, 0x0a, ""); // root TAG_Compound

  appendTagHeader(nbt, 0x08, "DataVersion"); // TAG_String, not arithmetic
  appendBigEndian(nbt, 3, 2);
  nbt.insert(nbt.end(), {'b', 'a', 'd'});

  nbt.push_back(0x00); // TAG_End of root

  return nbt;
}

size_t filled(const Field &f) {
  size_t count = 0;

  for (const int16_t column : f.terrain)
    if (column >= mcmap::constants::min_y)
      count++;

  return count;
}

} // namespace

TEST(TestHeightmapLoad, ReadsEveryColumnOfAChunkAtTheOrigin) {
  const auto dir = writeRegion("origin", 0, 0);

  EXPECT_EQ(filled(mcmap::heightmap::load(dir, 0, 0, 16, 16)), 256u);
}

// A region file covers 512 blocks, so a block coordinate needs two shifts to
// reach a region index. Getting that wrong finds no file at all.
TEST(TestHeightmapLoad, FindsAChunkFarFromTheOrigin) {
  const auto dir = writeRegion("far", 100, 100);

  EXPECT_EQ(filled(mcmap::heightmap::load(dir, 1600, 1600, 16, 16)), 256u);
}

TEST(TestHeightmapLoad, LeavesColumnsOutsideAnyChunkEmpty) {
  const auto dir = writeRegion("gap", 0, 0);

  EXPECT_EQ(filled(mcmap::heightmap::load(dir, 64, 64, 16, 16)), 0u);
}

TEST(TestHeightmapLoad, ReturnsAnEmptyFieldForAMissingDirectory) {
  const Field f =
      mcmap::heightmap::load("/nonexistent/mcmap/regions", 0, 0, 16, 16);

  EXPECT_EQ(filled(f), 0u);
}

TEST(TestHeightmapLoad, SkipsAChunkWhoseMotionBlockingIsTheWrongType) {
  const std::vector<uint8_t> nbt = chunkWithWrongTypedMotionBlocking();
  const auto dir = writeRegionWithNBT("badtype", 0, 0, nbt.data(), nbt.size());

  EXPECT_EQ(filled(mcmap::heightmap::load(dir, 0, 0, 16, 16)), 0u);
}

TEST(TestHeightmapLoad, SkipsAChunkWhoseDataVersionIsTheWrongType) {
  const std::vector<uint8_t> nbt = chunkWithWrongTypedDataVersion();
  const auto dir =
      writeRegionWithNBT("badversion", 0, 0, nbt.data(), nbt.size());

  EXPECT_EQ(filled(mcmap::heightmap::load(dir, 0, 0, 16, 16)), 0u);
}
