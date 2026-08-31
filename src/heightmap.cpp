#include "./heightmap.h"
#include "./png.h"
#include "./worldloader.h"
#include <fmt/format.h>
#include <nbt/nbt.hpp>
#include <nbt/parser.hpp>
#include <translator.hpp>

namespace mcmap {
namespace heightmap {

void Field::resize(int32_t x, int32_t z, uint32_t width, uint32_t depth) {
  minX = x;
  minZ = z;
  sizeX = width;
  sizeZ = depth;

  terrain.assign(size_t(width) * depth, constants::min_y - 1);
}

bool Field::contains(int32_t x, int32_t z) const {
  return x >= minX && z >= minZ && uint32_t(x - minX) < sizeX &&
         uint32_t(z - minZ) < sizeZ;
}

size_t Field::index(int32_t x, int32_t z) const {
  return size_t(z - minZ) * sizeX + size_t(x - minX);
}

bool unpack(const std::vector<int64_t> &packed, int16_t out[256],
            int16_t floor) {
  constexpr size_t bits = 9, entries = 256, mask = 0x1ff;
  constexpr size_t perLong = 64 / bits;
  const int16_t offset = floor - 1;

  // Chunks from 1.16 onward waste the top bit of each long rather than let
  // an entry straddle a boundary.
  if (packed.size() == (entries + perLong - 1) / perLong) {
    for (size_t i = 0; i < entries; i++) {
      const uint64_t word = uint64_t(packed[i / perLong]);

      out[i] = int16_t(((word >> ((i % perLong) * bits)) & mask) + offset);
    }

    return true;
  }

  if (packed.size() == entries * bits / 64) {
    for (size_t i = 0; i < entries; i++) {
      const size_t bit = i * bits, word = bit / 64, shift = bit % 64;

      uint64_t value = uint64_t(packed[word]) >> shift;

      if (shift + bits > 64)
        value |= uint64_t(packed[word + 1]) << (64 - shift);

      out[i] = int16_t((value & mask) + offset);
    }

    return true;
  }

  return false;
}

namespace fs = std::filesystem;

namespace {

// Read the heightmaps of every chunk of one region file into the field.
void readRegion(Field &field, const fs::path &file, int32_t regionX,
                int32_t regionZ) {
  FILE *handle = fopen(file.string().c_str(), "rb");

  if (!handle)
    return;

  uint8_t header[REGIONSIZE * REGIONSIZE * 4];

  if (fread(header, sizeof(header), 1, handle) != 1) {
    fclose(handle);
    return;
  }

  std::vector<uint8_t> buffer(DECOMPRESSED_BUFFER);

  for (uint16_t chunk = 0; chunk < REGIONSIZE * REGIONSIZE; chunk++) {
    const int32_t chunkX = (regionX << 5) + (chunk & 0x1f);
    const int32_t chunkZ = (regionZ << 5) + (chunk >> 5);

    // Skip a chunk that lies wholly outside the field
    if ((chunkX << 4) + 15 < field.minX || (chunkZ << 4) + 15 < field.minZ ||
        chunkX << 4 >= field.minX + int32_t(field.sizeX) ||
        chunkZ << 4 >= field.minZ + int32_t(field.sizeZ))
      continue;

    const uint32_t offset =
        (translate<uint32_t>(header + chunk * 4) >> 8) * 4096;
    uint64_t length;

    if (!offset ||
        !Terrain::decompressChunk(offset, handle, buffer.data(), &length, file))
      continue;

    nbt::NBT data;

    if (!nbt::parse(buffer.data(), length, data) ||
        !data.contains("DataVersion"))
      continue;

    const nbt::NBT &dataVersion = data["DataVersion"];

    switch (dataVersion.get_type()) {
    case nbt::tag_type::tag_byte:
    case nbt::tag_type::tag_short:
    case nbt::tag_type::tag_int:
    case nbt::tag_type::tag_long:
    case nbt::tag_type::tag_float:
    case nbt::tag_type::tag_double:
      break;
    default:
      continue;
    }

    // 1.18 moved the chunk tags out of Level, and dropped the world floor
    // from 0 to -64 at the same time.
    const bool modern = dataVersion.get<int>() >= 2844;
    const nbt::NBT &root = modern ? data : data["Level"];

    if (!root.contains("Heightmaps"))
      continue;

    const nbt::NBT &maps = root["Heightmaps"];

    if (!maps.contains("MOTION_BLOCKING"))
      continue;

    const nbt::NBT::tag_long_array_t *packed =
        maps["MOTION_BLOCKING"].get<const nbt::NBT::tag_long_array_t *>();

    if (!packed)
      continue;

    int16_t heights[256];

    if (!unpack(*packed, heights, modern ? constants::min_y : 0))
      continue;

    for (uint8_t z = 0; z < 16; z++)
      for (uint8_t x = 0; x < 16; x++) {
        const int32_t worldX = (chunkX << 4) + x, worldZ = (chunkZ << 4) + z;

        if (field.contains(worldX, worldZ))
          field.terrain[field.index(worldX, worldZ)] = heights[z * 16 + x];
      }
  }

  fclose(handle);
}

} // namespace

Field load(const fs::path &regionDir, int32_t minX, int32_t minZ,
           uint32_t sizeX, uint32_t sizeZ) {
  Field field;
  field.resize(minX, minZ, sizeX, sizeZ);

  if (!fs::exists(regionDir))
    return field;

  // REGION takes chunk coordinates, so a block coordinate needs CHUNK first
  const int32_t firstX = REGION(CHUNK(minX)), firstZ = REGION(CHUNK(minZ));
  const int32_t lastX = REGION(CHUNK(minX + int32_t(sizeX) - 1));
  const int32_t lastZ = REGION(CHUNK(minZ + int32_t(sizeZ) - 1));

  for (int32_t regionZ = firstZ; regionZ <= lastZ; regionZ++)
    for (int32_t regionX = firstX; regionX <= lastX; regionX++)
      readRegion(field,
                 regionDir / fmt::format("r.{}.{}.mca", regionX, regionZ),
                 regionX, regionZ);

  return field;
}

bool write(const fs::path &file, const Field &field) {
  if (!field.sizeX || !field.sizeZ)
    return false;

  // PNGWriter reports no failure of its own (a failed fopen just leaves it
  // silently inert), so the file's existence at the end is the only signal
  // we get. Clear any stale file first so that signal means what it says.
  std::error_code ec;
  fs::remove(file, ec);

  if (fs::exists(file))
    return false;

  PNG::PNGWriter out(file);

  out.set_width(field.sizeX);
  out.set_height(field.sizeZ);
  out.set_text({{"Software", "mcmap"},
                {"Heightmap", fmt::format("{} {} {} {}", field.minX, field.minZ,
                                          field.sizeX, field.sizeZ)}});

  uint8_t *buffer = out.getBuffer();

  for (uint32_t z = 0; z < field.sizeZ; z++) {
    for (uint32_t x = 0; x < field.sizeX; x++) {
      const int16_t y = field.terrain[size_t(z) * field.sizeX + x];
      const bool solid = y >= constants::min_y;
      const uint16_t biased = uint16_t((solid ? y : constants::min_y) + 1024);

      buffer[x * 4 + 0] = uint8_t(biased >> 8);
      buffer[x * 4 + 1] = uint8_t(biased & 0xff);
      buffer[x * 4 + 2] = solid ? 255 : 0;
      buffer[x * 4 + 3] = 255;
    }

    out.writeLine();
  }

  return fs::exists(file);
}

} // namespace heightmap
} // namespace mcmap
