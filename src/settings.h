#ifndef OPTIONS_H_
#define OPTIONS_H_

#include "./colors.h"
#include "./helper.h"
#include "./savefile.h"
#include <cstdint>
#include <filesystem>
#include <map.hpp>
#include <string>

#define UNDEFINED 0x7FFFFFFF

namespace Settings {
const string OUTPUT_DEFAULT = "output.png";
const string OUTPUT_TILED_DEFAULT = "output";
const size_t PADDING_DEFAULT = 5;
const size_t TILE_SIZE_DEFAULT = 0;

enum Action { RENDER, DUMPCOLORS, HELP };

struct WorldOptions {
  // Execution mode
  Action mode;

  // Files to use
  fs::path outFile, colorFile;

  /** When set, write the surface height of every block here and skip the
   * render. Empty means render as usual. @example "heights.png" */
  fs::path heightmapFile;

  // Map boundaries
  SaveFile save;
  Dimension dim;
  World::Coordinates boundaries;

  // Image settings
  uint16_t padding;
  bool hideWater, hideBeacons, shading, lighting;
  /** Light the scene from one direction and cast shadows. @default false */
  bool sun;
  /** Degrees. 0 is north, and the angle grows clockwise. @default 0 @example
   * 135 */
  float sun_azimuth;
  /** Degrees, -90 to 90. At or below 0 means night. @default 0 @example 25 */
  float sun_elevation;
  size_t tile_size; // 0 means no tiling

  // Marker storage
  uint8_t totalMarkers;
  std::array<Colors::Marker, 256> markers;

  // Memory limits
  size_t mem_limit;
  size_t fragment_size;

  WorldOptions()
      : mode(RENDER), outFile(OUTPUT_DEFAULT), colorFile(""), save(),
        dim("overworld") {

    boundaries.setUndefined();
    boundaries.minY = mcmap::constants::min_y;
    boundaries.maxY = mcmap::constants::max_y;

    hideWater = hideBeacons = shading = lighting = sun = false;
    sun_azimuth = sun_elevation = 0.f;
    padding = PADDING_DEFAULT;
    tile_size = TILE_SIZE_DEFAULT;

    totalMarkers = 0;

    // Default 3.5G of memory maximum
    mem_limit = 3500 * uint64_t(1024 * 1024);
    // Render whole regions at once
    fragment_size = 1024;
  }

  fs::path regionDir() const { return save.region(dim); }
};

void to_json(json &j, const WorldOptions &o);

} // namespace Settings

#endif // OPTIONS_H_
