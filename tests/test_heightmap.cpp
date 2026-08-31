#include "../src/cli/parse.h"
#include "../src/heightmap.h"
#include "../src/png.h"
#include "./samples.h"
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <functional>
#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <sstream>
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

// Write a region file holding one chunk's raw NBT at one chunk position,
// directly into the given region directory.
void writeRegionFileInto(const std::filesystem::path &dir, int32_t chunkX,
                         int32_t chunkZ, const uint8_t *nbt, size_t nbtLen) {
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
}

// Write a region file holding one chunk's raw NBT at one chunk position.
std::filesystem::path writeRegionWithNBT(const std::string &name,
                                         int32_t chunkX, int32_t chunkZ,
                                         const uint8_t *nbt, size_t nbtLen) {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / ("mcmap_heightmap_" + name);
  writeRegionFileInto(dir, chunkX, chunkZ, nbt, nbtLen);

  return dir;
}

// Write a region file holding the sample chunk at one chunk position.
std::filesystem::path writeRegion(const std::string &name, int32_t chunkX,
                                  int32_t chunkZ) {
  return writeRegionWithNBT(name, chunkX, chunkZ, chunk_nbt, chunk_nbt_len);
}

// Build a save directory that SaveFile() accepts: a gzipped level.dat and a
// region file holding one real chunk, so parseArgs's post-parse validation
// (existing save, non-empty terrain) succeeds.
std::filesystem::path makeMinimalWorld(const std::filesystem::path &root) {
  std::filesystem::create_directories(root);
  writeRegionFileInto(root / "region", 0, 0, chunk_nbt, chunk_nbt_len);

  gzFile level = gzopen((root / "level.dat").string().c_str(), "wb");
  gzwrite(level, level_nbt, level_nbt_len);
  gzclose(level);

  return root;
}

// Run `body`, capturing whatever it logs through spdlog's default logger,
// and restore the previous default logger afterwards.
std::string captureLogOutput(const std::function<void()> &body) {
  const auto previous = spdlog::default_logger();

  std::ostringstream captured;
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(captured);
  spdlog::set_default_logger(std::make_shared<spdlog::logger>("test", sink));

  body();

  spdlog::set_default_logger(previous);

  return captured.str();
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

TEST(TestHeightmapWrite, RoundTripsThroughThePng) {
  Field f;
  f.resize(0, 0, 4, 3);
  f.terrain[f.index(0, 0)] = -64;
  f.terrain[f.index(1, 0)] = 0;
  f.terrain[f.index(2, 0)] = 319;
  f.terrain[f.index(3, 2)] = 71;
  // (0, 1) keeps the empty sentinel

  const auto file = std::filesystem::temp_directory_path() / "heightmap.png";
  std::filesystem::remove(file);

  ASSERT_TRUE(mcmap::heightmap::write(file, f));

  // The constructor already opens, reads the header, and closes again, so
  // width/height are populated here without a separate analyse() call.
  PNG::PNGReader in(file);

  ASSERT_EQ(in.get_width(), 4u);
  ASSERT_EQ(in.get_height(), 3u);

  std::vector<uint8_t> row(in.row_size());
  std::vector<int16_t> read;
  std::vector<bool> present;

  for (uint32_t line = 0; line < in.get_height(); line++) {
    in.getLine(row.data(), row.size());

    for (uint32_t x = 0; x < in.get_width(); x++) {
      read.push_back(int16_t((row[x * 4] << 8) + row[x * 4 + 1] - 1024));
      present.push_back(row[x * 4 + 2] == 255);
      EXPECT_EQ(row[x * 4 + 3], 255);
    }
  }

  EXPECT_EQ(read[f.index(0, 0)], -64);
  EXPECT_EQ(read[f.index(1, 0)], 0);
  EXPECT_EQ(read[f.index(2, 0)], 319);
  EXPECT_EQ(read[f.index(3, 2)], 71);

  EXPECT_TRUE(present[f.index(0, 0)]);
  EXPECT_FALSE(present[f.index(0, 1)]);
}

TEST(TestHeightmapWrite, RefusesAnEmptyField) {
  const auto file = std::filesystem::temp_directory_path() / "empty.png";
  std::filesystem::remove(file);

  EXPECT_FALSE(mcmap::heightmap::write(file, Field()));
  EXPECT_FALSE(std::filesystem::exists(file));
}

TEST(TestHeightmapWrite, ReplacesAStaleFileAtTheTargetPath) {
  Field f;
  f.resize(0, 0, 2, 2);
  f.terrain[f.index(1, 1)] = 42;

  const auto file = std::filesystem::temp_directory_path() / "stale.png";
  std::filesystem::remove(file);

  {
    std::ofstream stale(file);
    stale << "not a png";
  }

  ASSERT_TRUE(mcmap::heightmap::write(file, f));

  PNG::PNGReader in(file);

  ASSERT_EQ(in.get_width(), 2u);
  ASSERT_EQ(in.get_height(), 2u);

  std::vector<uint8_t> row(in.row_size());

  for (uint32_t line = 0; line < in.get_height(); line++)
    in.getLine(row.data(), row.size());

  EXPECT_EQ(int16_t((row[1 * 4] << 8) + row[1 * 4 + 1] - 1024), 42);
}

TEST(TestHeightmapWrite, RefusesAMissingDirectory) {
  Field f;
  f.resize(0, 0, 2, 2);

  const auto file =
      std::filesystem::path("/nonexistent/mcmap/heightmap") / "out.png";

  EXPECT_FALSE(mcmap::heightmap::write(file, f));
}

TEST(TestHeightmapOption, TakesAFileName) {
  makeMinimalWorld("/tmp/world");

  Settings::WorldOptions options;
  char binary[] = "mcmap", flag[] = "-heightmap", value[] = "out.png",
       world[] = "/tmp/world";
  char *argv[] = {binary, flag, value, world};

  ASSERT_TRUE(parseArgs(4, argv, &options));
  EXPECT_EQ(options.heightmapFile, std::filesystem::path("out.png"));
}

TEST(TestHeightmapOption, IsEmptyByDefault) {
  makeMinimalWorld("/tmp/world");

  Settings::WorldOptions options;
  char binary[] = "mcmap", world[] = "/tmp/world";
  char *argv[] = {binary, world};

  ASSERT_TRUE(parseArgs(2, argv, &options));
  EXPECT_TRUE(options.heightmapFile.empty());
}

TEST(TestHeightmapOption, NeedsAnArgument) {
  Settings::WorldOptions options;
  char binary[] = "mcmap", flag[] = "-heightmap";
  char *argv[] = {binary, flag};

  EXPECT_FALSE(parseArgs(2, argv, &options));
}

TEST(TestHeightmapOption, WarnsWhenMaxIsGivenWithinRange) {
  makeMinimalWorld("/tmp/world");

  Settings::WorldOptions options;
  char binary[] = "mcmap", flag[] = "-heightmap", value[] = "out.png",
       maxFlag[] = "-max", maxValue[] = "100", world[] = "/tmp/world";
  char *argv[] = {binary, flag, value, maxFlag, maxValue, world};

  const std::string log =
      captureLogOutput([&] { ASSERT_TRUE(parseArgs(6, argv, &options)); });

  EXPECT_NE(log.find("-heightmap ignores"), std::string::npos);
}

TEST(TestHeightmapOption, WarnsWhenMaxClampsToTheDefault) {
  makeMinimalWorld("/tmp/world");

  Settings::WorldOptions options;
  char binary[] = "mcmap", flag[] = "-heightmap", value[] = "out.png",
       maxFlag[] = "-max", maxValue[] = "400", world[] = "/tmp/world";
  char *argv[] = {binary, flag, value, maxFlag, maxValue, world};

  const std::string log =
      captureLogOutput([&] { ASSERT_TRUE(parseArgs(6, argv, &options)); });

  EXPECT_NE(log.find("-heightmap ignores"), std::string::npos);
}

TEST(TestHeightmapOption, DoesNotWarnWithoutTheIgnoredFlags) {
  makeMinimalWorld("/tmp/world");

  Settings::WorldOptions options;
  char binary[] = "mcmap", flag[] = "-heightmap", value[] = "out.png",
       world[] = "/tmp/world";
  char *argv[] = {binary, flag, value, world};

  const std::string log =
      captureLogOutput([&] { ASSERT_TRUE(parseArgs(4, argv, &options)); });

  EXPECT_EQ(log.find("-heightmap ignores"), std::string::npos);
}
