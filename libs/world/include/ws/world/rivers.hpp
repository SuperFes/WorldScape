#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/grid.hpp>
#include <ws/model/operation.hpp>
#include <ws/terrain/sample.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::world {

// How rivers are found: drained over a grid of `cells` covering the planet, every stream carrying
// at least `min_discharge_m3s` cubic metres a second, on an Earth-sized planet, is a river.
struct RiverSettings {
    std::uint64_t cells = 163'842;
    double min_discharge_m3s = 150.0;

    friend bool operator==(const RiverSettings&, const RiverSettings&) = default;
};

// InvalidArgument unless the cells are a grid's and the discharge positive and finite.
[[nodiscard]] Status validate(const RiverSettings& settings);

// The ground rivers are carved into: each cell's height in canonical km above the sea, before
// detail is added, and the water running off it in mm a year.
struct RiverGround {
    const geodesic::Grid* grid = nullptr;
    std::span<const double> height_km;
    std::span<const double> runoff_mm;
};

// The planet the rivers are carved on.
struct RiverPlanet {
    double radius_m = 0.0;
    double sea_level_m = 0.0;
    // Metres of height for each canonical km.
    double metres_per_km = 0.0;
    // How far the detail added over the ground may raise it at a height above the radius.
    double detail_amplitude_m = 0.0;
    std::vector<model::RampStop> detail_ramp;
    // What the riverbeds are painted with, how deep, and within how far of the radius.
    terrain::MaterialId bed_material = terrain::material_none;
    double bed_depth_m = 1.0;
    double band_m = 1.0;
    double leaf_size_m = 1.0;
    std::uint64_t seed = 0;
};

struct RiverValleys {
    std::vector<model::Valley> valleys;
    // One for each valley, painting the bed the river runs over.
    std::vector<model::SurfacePaint> beds;
    std::size_t vertices = 0;
};

// The valleys the rivers have cut. Each river's bed falls from its source to its mouth on the
// profile rivers wear toward, steep where little water flows and gentle where much does, cut down
// from where the river meets the sea or a larger river; never above the ground less the depth of
// its channel, so across plains it barely sinks in and through mountains it cuts deep. Its floor
// is the width of its channel and floodplain, and its walls climb no steeper than loose ground
// lies, up to the highest ground beside them however much detail raises it.
[[nodiscard]] RiverValleys river_valleys(const RiverGround& ground, const RiverSettings& settings,
                                         const RiverPlanet& planet);

} // namespace ws::world
