#include "./sun.h"
#include "./chunk.h"
#include <algorithm>
#include <cmath>

namespace mcmap {
namespace sun {

namespace {

constexpr float radians = 3.14159265358979323846f / 180.f;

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
  const size_t index = size_t(low);

  if (low < 0.f || index + 1 >= buffer.size())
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

  return {std::max(0.f, std::sin(elevation)),
          std::max(0.f, wall * dot(left_in(orientation), s)),
          std::max(0.f, wall * dot(right_in(orientation), s))};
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

  terrain.assign(size_t(width) * depth, constants::min_y);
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
      const size_t at = alongX ? size_t(n) * field.sizeX + m
                               : size_t(m) * field.sizeX + n;

      field.horizon[at] = int16_t(std::max(
          float(constants::min_y), std::min(float(constants::max_y), ray[n])));
      ray[n] = std::max(ray[n], float(field.terrain[at]));
    }
  }
}

} // namespace sun
} // namespace mcmap
