#pragma once

#include "./helper.h"
#include <cstdint>
#include <filesystem>
#include <map.hpp>
#include <vector>

namespace mcmap {
namespace sun {

struct Angles {
  /** Degrees. 0 is north, and the angle grows clockwise. @example 135.f */
  float azimuth = 0.f;
  /** Degrees, -90 to 90. At or below 0 means night. @example 25.f */
  float elevation = 0.f;

  bool night() const { return elevation <= 0.f; }
};

// Horizontal unit vector that points at the sun. x is east, z is south.
struct Direction {
  float x, z;
};

Direction horizontal(const Angles &);

// Direct light on each visible face, before the shadow test. Each term is the
// clamped dot product of the face normal and the sun, so it holds in [0, 1].
struct Faces {
  float top, left, right;
};

Faces faces(const Angles &, Map::Orientation);

// One light level for one face, banded and held above the ambient floor.
// `direct` comes from `faces`, `mask` is 1 in sunlight and 0 in shadow, and
// `emission` is the neighbour block light over 15.
float level(float direct, float mask, float emission);

// A world-space height field and its shadow horizon.
//
// Named Field, not Map: the global Map namespace holds Map::Orientation, and a
// nested Map would hide it.
struct Field {
  int32_t minX = 0, minZ = 0;
  uint32_t sizeX = 0, sizeZ = 0;

  /** Y of the highest light-blocking block in the column. */
  std::vector<int16_t> terrain;
  /** Y below which the column lies in the shadow of the columns upwind. */
  std::vector<int16_t> horizon;

  void resize(int32_t x, int32_t z, uint32_t width, uint32_t depth);

  bool contains(int32_t x, int32_t z) const;
  size_t index(int32_t x, int32_t z) const;

  // A block outside the field counts as lit, so that a partial field never
  // darkens the terrain it does not describe.
  bool lit(int32_t x, int32_t z, int32_t y) const;
};

// Unpack a MOTION_BLOCKING heightmap into 256 world Y values, one for each
// column of a chunk, ordered z-major. Entries count from the world floor,
// which sits at 0 before 1.18 and at -64 from 1.18 on. Returns false if the
// array is unusable.
bool unpack_heightmap(const std::vector<int64_t> &packed, int16_t out[256],
                      int16_t floor = constants::min_y);

// How far a shadow can reach, in blocks, for a world of the given height
// range. Clamped, so that a sun near the horizon cannot stall a render.
int32_t margin(const Angles &, int32_t heightRange);

// Height between the lowest and the highest column that holds a solid block.
// Columns with no solid block do not count.
int32_t range(const Field &);

void sweep(Field &, const Angles &);

// Build a height field over the given world-space area by reading the
// MOTION_BLOCKING heightmap of every chunk it covers.
Field load(const std::filesystem::path &regionDir, int32_t minX, int32_t minZ,
           uint32_t sizeX, uint32_t sizeZ);

} // namespace sun
} // namespace mcmap
