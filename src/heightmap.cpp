#include "./heightmap.h"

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

} // namespace heightmap
} // namespace mcmap
