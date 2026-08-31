#pragma once

#include "./helper.h"
#include <cstdint>
#include <filesystem>
#include <vector>

namespace mcmap {
namespace heightmap {

// A world-space surface height field.
//
// Named Field, not Map: the global Map namespace holds Map::Orientation, and a
// nested Map would hide it.
struct Field {
  int32_t minX = 0, minZ = 0;
  uint32_t sizeX = 0, sizeZ = 0;

  /** Y of the highest light-blocking block in the column. */
  std::vector<int16_t> terrain;

  void resize(int32_t x, int32_t z, uint32_t width, uint32_t depth);

  bool contains(int32_t x, int32_t z) const;
  size_t index(int32_t x, int32_t z) const;
};

// Unpack a MOTION_BLOCKING heightmap into 256 world Y values, one for each
// column of a chunk, ordered z-major. Entries count from the world floor,
// which sits at 0 before 1.18 and at -64 from 1.18 on. Returns false if the
// array is unusable.
bool unpack(const std::vector<int64_t> &packed, int16_t out[256],
            int16_t floor = constants::min_y);

// Build a height field over the given world-space area by reading the
// MOTION_BLOCKING heightmap of every chunk it covers.
Field load(const std::filesystem::path &regionDir, int32_t minX, int32_t minZ,
           uint32_t sizeX, uint32_t sizeZ);

// Write the field as an RGBA PNG, one pixel per block, row-major from the
// minimum corner. R and G carry the high and low byte of `y + 1024`, B is 255
// where the column holds a block, and A is always 255.
bool write(const std::filesystem::path &, const Field &);

} // namespace heightmap
} // namespace mcmap
