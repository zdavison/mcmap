#include "./mcmap.h"
#include <counter.hpp>

#ifdef _OPENMP
#define THREADS omp_get_max_threads()
#else
#define THREADS 1
#endif

namespace mcmap {

bool writeMapInfo(fs::path outFile, const Canvas &finalImage,
                  const uint32_t tileSize) {
  json data({{"imageDimensions", {finalImage.width(), finalImage.height()}},
             {"layerLocation", outFile.string()},
             {"tileSize", tileSize}});

  fs::path infoFile = outFile / "mapinfo.json";
  std::ofstream infoStream;

  try {
    infoStream.open(infoFile.string());
  } catch (const std::exception &err) {
    logger::error("Failed to open {} for writing: {}", infoFile.string(),
                  err.what());
    return false;
  }

  infoStream << data.dump();
  infoStream.close();

  return true;
}

int render(const Settings::WorldOptions &options, const Colors::Palette &colors,
           Progress::Callback cb) {
  if (!options.heightmapFile.empty()) {
    const heightmap::Field field = heightmap::load(
        options.regionDir(), options.boundaries.minX, options.boundaries.minZ,
        options.boundaries.sizeX(), options.boundaries.sizeZ());

    if (!heightmap::write(options.heightmapFile, field)) {
      logger::error("Failed to write the heightmap to {}",
                    options.heightmapFile.string());
      return false;
    }

    return true;
  }

  logger::debug("Rendering {} with {}", options.save.name,
                options.boundaries.to_string());

  // Divide terrain according to fragment size
  std::vector<World::Coordinates> fragment_coordinates;
  options.boundaries.fragment(fragment_coordinates, options.fragment_size);

  std::vector<Canvas> fragments(fragment_coordinates.size());

  // The sun map spans the whole render plus the reach of a shadow, so that a
  // shadow never stops at a fragment seam. Every fragment reads it, and none
  // writes to it.
  const mcmap::sun::Angles sun_angles = {options.sun_azimuth,
                                         options.sun_elevation};
  mcmap::sun::Field sun_field;

  if (options.sun) {
    // Size the margin to the terrain, not to the world. A world 384 blocks
    // tall would otherwise pull in a ring of chunks that hold nothing tall
    // enough to cast a shadow that far.
    sun_field = mcmap::sun::load(
        options.regionDir(), options.boundaries.minX, options.boundaries.minZ,
        options.boundaries.sizeX(), options.boundaries.sizeZ());

    const int32_t reach =
        mcmap::sun::margin(sun_angles, mcmap::sun::range(sun_field));

    const uint64_t columns = uint64_t(options.boundaries.sizeX() + 2 * reach) *
                             uint64_t(options.boundaries.sizeZ() + 2 * reach);

    if (columns * 4 > options.mem_limit / 8) {
      logger::warn("Sun map for this render would need {}MB; casting no "
                   "shadows. Narrow the render or raise -mb.",
                   columns * 4 / (1024 * 1024));
      sun_field = mcmap::sun::Field();
    } else {
      if (reach)
        sun_field = mcmap::sun::load(options.regionDir(),
                                     options.boundaries.minX - reach,
                                     options.boundaries.minZ - reach,
                                     options.boundaries.sizeX() + 2 * reach,
                                     options.boundaries.sizeZ() + 2 * reach);

      mcmap::sun::sweep(sun_field, sun_angles);
    }
  }

  Progress::Status s =
      Progress::Status(fragment_coordinates.size(), cb, Progress::RENDERING);

  // This value represents the amount of canvasses that can fit in memory at
  // once to avoid going over the limit of RAM
  Counter<size_t> capacity =
      memory_capacity(options.mem_limit, fragment_coordinates[0].footprint(),
                      fragment_coordinates.size(), THREADS);

  if (!capacity)
    return false;

  logger::debug("Memory capacity: {} fragments - {} fragments scheduled",
                size_t(capacity), fragment_coordinates.size());

  // If caching is needed, ensure the cache directory is available
  if (capacity < fragments.size())
    if (!prepare_cache(getTempDir()))
      return false;

  auto begin = std::chrono::high_resolution_clock::now();
#ifdef _OPENMP
#pragma omp parallel shared(fragments, capacity)
#endif
  {
#ifdef _OPENMP
#pragma omp for ordered schedule(dynamic)
#endif
    for (OMP_FOR_INDEX i = 0; i < fragment_coordinates.size(); i++) {
      logger::debug("Rendering {}", fragment_coordinates[i].to_string());
      IsometricCanvas canvas;
      canvas.setMap(fragment_coordinates[i]);
      canvas.setColors(colors);

      // Load the minecraft terrain to render
      Terrain::Data world(fragment_coordinates[i], options.regionDir(), colors);

      // Draw the terrain fragment
      canvas.shading = options.shading;
      canvas.lighting = options.lighting;

      if (options.sun)
        canvas.setSun(sun_angles, &sun_field);
      canvas.setMarkers(options.totalMarkers, options.markers);
      canvas.renderTerrain(world);

      if (!canvas.empty()) {
        if (i >= capacity) {
          fs::path temporary = getTempDir() / canvas.map.to_string();
          canvas.save(temporary);

          fragments[i] = std::move(ImageCanvas(canvas.map, temporary));
        } else
          fragments[i] = std::move(canvas);
      } else {
        // If the canvas was empty, increase the capacity to reflect the free
        // space
        if (i < capacity)
          ++capacity;
      }

#ifdef _OPENMP
#pragma omp critical
#endif
      {
        s.increment();
      }
    }
  }

  auto end = std::chrono::high_resolution_clock::now();

  logger::debug(
      "Rendered in {}ms",
      std::chrono::duration_cast<std::chrono::milliseconds>(end - begin)
          .count());

  CompositeCanvas merged(std::move(fragments));
  logger::debug("{}", merged.to_string());

  if (merged.empty()) {
    logger::error("Canvas is empty !");
    return false;
  }

  begin = std::chrono::high_resolution_clock::now();

  bool save_status;

  if (options.tile_size &&
      writeMapInfo(options.outFile, merged, options.tile_size)) {
    save_status = merged.tile(options.outFile, options.tile_size, cb);
  } else {
    save_status = merged.save(options.outFile, options.padding, cb);
  }

  end = std::chrono::high_resolution_clock::now();

  if (!save_status)
    return false;

  logger::debug(
      "Drawn PNG in {}ms",
      std::chrono::duration_cast<std::chrono::milliseconds>(end - begin)
          .count());

  return true;
}

std::string version() {
  return fmt::format(VERSION " {}bit", 8 * static_cast<int>(sizeof(size_t)));
}

std::map<std::string, std::string> compilation_options() {
  std::map<std::string, std::string> enabled = {
      {"Architecture",
       fmt::format("{} bits", 8 * static_cast<int>(sizeof(size_t)))},
#ifdef FMT_VERSION
      {"fmt version",
       fmt::format("{}.{}.{}", FMT_VERSION / 10000, (FMT_VERSION / 100) % 100,
                   FMT_VERSION % 100)},
#endif
#ifdef SPDLOG_VERSION
      {"spdlog version",
       fmt::format("{}.{}.{}", SPDLOG_VERSION / 10000,
                   (SPDLOG_VERSION / 100) % 100, SPDLOG_VERSION % 100)},
#endif
#ifdef PNG_LIBPNG_VER_STRING
      {"libpng version", PNG_LIBPNG_VER_STRING},
#endif
#ifdef ZLIB_VERSION
      {"zlib version", ZLIB_VERSION},
#endif
#ifdef SCM_COMMIT
      {"Source version", SCM_COMMIT},
#endif
#ifdef _OPENMP
      {"Threading", "OpenMP"},
#endif
#ifdef CXX_COMPILER_ID
#ifdef CXX_COMPILER_VERSION
      {"Compiler", fmt::format("{} {}", CXX_COMPILER_ID, CXX_COMPILER_VERSION)},
#endif
#endif
#ifdef DEBUG_BUILD
      {"Debug", "Enabled"},
#endif
  };

  return enabled;
}

} // namespace mcmap
