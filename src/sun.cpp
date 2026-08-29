#include "./sun.h"
#include "./chunk.h"
#include "./worldloader.h"
#include <algorithm>
#include <cmath>
#include <nbt/parser.hpp>
#include <translator.hpp>

namespace mcmap {
namespace sun {

namespace {

constexpr float radians = 3.14159265358979323846f / 180.f;
constexpr int32_t margin_limit = 256;

float band(float lit) {
  const float span = 1.f - constants::sun_ambient;
  const float steps = float(constants::sun_bands - 1);

  const float t = std::round((lit - constants::sun_ambient) / span * steps);

  return constants::sun_ambient + span * t / steps;
}

float dot(const Chunk::coordinates &normal, const Direction &s) {
  return float(normal.x) * s.x + float(normal.z) * s.z;
}

// Read a ray height at a fractional position on the minor axis. A position
// outside the buffer sees open sky.
float sample(const std::vector<float> &buffer, float position) {
  const float low = std::floor(position);

  // Guard before the cast, not after: converting a negative float to an
  // unsigned type is undefined, even when the result goes unused.
  if (low < 0.f)
    return float(constants::min_y);

  const size_t index = size_t(low);

  if (index + 1 >= buffer.size())
    return float(constants::min_y);

  const float weight = position - low;

  return buffer[index] * (1.f - weight) + buffer[index + 1] * weight;
}

} // namespace

Direction horizontal(const Angles &angles) {
  const float azimuth = angles.azimuth * radians;

  return {std::sin(azimuth), -std::cos(azimuth)};
}

Faces faces(const Angles &angles, Map::Orientation orientation) {
  if (angles.night())
    return {0.f, 0.f, 0.f};

  const Direction s = horizontal(angles);
  const float elevation = angles.elevation * radians;
  const float wall = std::cos(elevation);

  Faces f = {std::max(0.f, std::sin(elevation)),
             std::max(0.f, wall * dot(left_in(orientation), s)),
             std::max(0.f, wall * dot(right_in(orientation), s))};

  // Normalise so that the brightest visible face always takes the full sun.
  // Without this, a low sun leaves every face part-lit and a cast shadow
  // barely reads against the ground around it.
  const float brightest = std::max({f.top, f.left, f.right});

  if (brightest > 0.f) {
    f.top /= brightest;
    f.left /= brightest;
    f.right /= brightest;
  }

  return f;
}

float level(float direct, float mask, float emission) {
  const float raw = std::min(1.f, direct * mask + emission);

  return band(constants::sun_ambient + (1.f - constants::sun_ambient) * raw);
}

void Field::resize(int32_t x, int32_t z, uint32_t width, uint32_t depth) {
  minX = x;
  minZ = z;
  sizeX = width;
  sizeZ = depth;

  terrain.assign(size_t(width) * depth, constants::min_y - 1);
  horizon.assign(size_t(width) * depth, constants::min_y);
}

bool Field::contains(int32_t x, int32_t z) const {
  return x >= minX && z >= minZ && uint32_t(x - minX) < sizeX &&
         uint32_t(z - minZ) < sizeZ;
}

size_t Field::index(int32_t x, int32_t z) const {
  return size_t(z - minZ) * sizeX + size_t(x - minX);
}

bool Field::lit(int32_t x, int32_t z, int32_t y) const {
  if (!contains(x, z))
    return true;

  return y >= horizon[index(x, z)];
}

int32_t margin(const Angles &angles, int32_t heightRange) {
  if (angles.night())
    return 0;

  const float reach = float(heightRange) / std::tan(angles.elevation * radians);

  return int32_t(std::min(float(margin_limit), std::max(0.f, reach)));
}

int32_t range(const Field &field) {
  int16_t low = constants::max_y, high = constants::min_y - 1;

  for (const int16_t column : field.terrain) {
    if (column < constants::min_y)
      continue;

    low = std::min(low, column);
    high = std::max(high, column);
  }

  return high < low ? 0 : int32_t(high) - int32_t(low);
}

bool unpack_heightmap(const std::vector<int64_t> &packed, int16_t out[256],
                      int16_t floor) {
  constexpr size_t bits = 9, entries = 256, mask = 0x1ff;
  constexpr size_t perLong = 64 / bits;
  const int16_t offset = floor - 1;

  // Chunks from 1.16 onward waste the top 4 bits of each long rather than let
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

namespace {

// Read the heightmaps of every chunk of one region file into the field.
void loadRegion(const fs::path &file, int32_t regionX, int32_t regionZ,
                Field &field) {
  FILE *handle = fopen(file.string().c_str(), "rb");

  if (!handle)
    return;

  uint8_t header[REGION_HEADER_SIZE];

  if (fread(header, sizeof(uint8_t), REGION_HEADER_SIZE, handle) !=
      REGION_HEADER_SIZE) {
    logger::error("Region header too short in `{}`", file.string());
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

    // 1.18 moved the chunk tags out of Level, and dropped the world floor
    // from 0 to -64 at the same time.
    const bool modern = data["DataVersion"].get<int>() >= 2844;
    const nbt::NBT &root = modern ? data : data["Level"];

    if (!root.contains("Heightmaps"))
      continue;

    const nbt::NBT &maps = root["Heightmaps"];

    if (!maps.contains("MOTION_BLOCKING"))
      continue;

    int16_t heights[256];

    if (!unpack_heightmap(
            *maps["MOTION_BLOCKING"].get<const nbt::NBT::tag_long_array_t *>(),
            heights, modern ? constants::min_y : 0))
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
    for (int32_t regionX = firstX; regionX <= lastX; regionX++) {
      const fs::path file =
          regionDir / fmt::format("r.{}.{}.mca", regionX, regionZ);

      if (fs::exists(file))
        loadRegion(file, regionX, regionZ, field);
    }

  return field;
}

void sweep(Field &field, const Angles &angles) {
  std::fill(field.horizon.begin(), field.horizon.end(), constants::min_y);

  if (field.terrain.empty() || angles.night())
    return;

  const Direction s = horizontal(angles);
  const bool alongX = std::fabs(s.x) >= std::fabs(s.z);

  // Walk away from the sun along the dominant axis, so that every column is
  // visited once. The minor axis then advances by a fraction of a block.
  const float major = alongX ? s.x : s.z;
  const float minor = alongX ? s.z : s.x;
  const uint32_t majorSize = alongX ? field.sizeX : field.sizeZ;
  const uint32_t minorSize = alongX ? field.sizeZ : field.sizeX;

  const float shift = -minor / std::fabs(major);
  const float drop = std::tan(angles.elevation * radians) / std::fabs(major);
  const bool descending = major > 0.f;

  std::vector<float> ray(minorSize, float(constants::min_y)), next(minorSize);

  for (uint32_t step = 0; step < majorSize; step++) {
    const uint32_t m = descending ? majorSize - 1 - step : step;

    for (uint32_t n = 0; n < minorSize; n++)
      next[n] = sample(ray, float(n) - shift) - drop;

    ray.swap(next);

    for (uint32_t n = 0; n < minorSize; n++) {
      const size_t at =
          alongX ? size_t(n) * field.sizeX + m : size_t(m) * field.sizeX + n;

      field.horizon[at] = int16_t(std::max(
          float(constants::min_y), std::min(float(constants::max_y), ray[n])));
      ray[n] = std::max(ray[n], float(field.terrain[at]));
    }
  }
}

} // namespace sun
} // namespace mcmap
