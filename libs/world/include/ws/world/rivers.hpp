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

// The ground rivers drain: each cell's height in canonical km above the sea, before the finer
// detail is added, and the water running off it in mm a year.
struct RiverGround {
    const geodesic::Grid* grid = nullptr;
    std::span<const double> height_km;
    std::span<const double> runoff_mm;
    // The operations making the ground the valleys cut into: their walls climb past it wherever
    // they reach.
    std::span<const model::Operation> cut_into;
};

// A layer of detail added over the ground: raising it by up to `amplitude_m`, scaled by its ramp
// at the ground's height above the radius.
struct DetailLayer {
    double amplitude_m = 0.0;
    std::vector<model::RampStop> ramp;
};

// The planet the rivers are carved on.
struct RiverPlanet {
    double radius_m = 0.0;
    double sea_level_m = 0.0;
    // Metres of height for each canonical km.
    double metres_per_km = 0.0;
    // The detail added over the valleys, which their channels cut through.
    std::vector<DetailLayer> detail;
    // What the riverbeds are painted with, how deep, and within how far of the radius.
    terrain::MaterialId bed_material = terrain::material_none;
    // What the beds of oxbows still holding water are painted with.
    terrain::MaterialId lake_material = terrain::material_none;
    double bed_depth_m = 1.0;
    double band_m = 1.0;
    double leaf_size_m = 1.0;
    std::uint64_t seed = 0;
};

struct RiverValleys {
    // Cut into the sculpted ground, before detail is added over it.
    std::vector<model::Valley> valleys;
    // One for each valley, cut after the detail: the river's own channel, keeping its bed smooth
    // and unbroken wherever detail rises across it.
    std::vector<model::Valley> channels;
    // One for each valley, painting the bed the river runs over.
    std::vector<model::SurfacePaint> beds;
    // What is left of the loops the rivers abandoned, pressed into whatever ground lies there.
    std::vector<model::Hollow> oxbows;
    // Painting the beds of the oxbows still holding water.
    std::vector<model::SurfacePaint> lakebeds;
    // Vertices of the valleys' courses, of their channels', and of the oxbows'.
    std::size_t vertices = 0;
    std::size_t channel_vertices = 0;
    std::size_t oxbow_vertices = 0;
};

// The valleys the rivers have cut. Each river's bed falls from its source to its mouth on the
// profile rivers wear toward, steep where little water flows and gentle where much does, cut down
// from where the river meets the sea or a larger river; never above the ground less the depth of
// its channel, so across plains it barely sinks in and through mountains it cuts deep. Its
// floodplain lies a channel's depth above the bed, wide enough to hold the river's meanders, and
// its walls climb no steeper than loose ground lies, up to the highest ground beside them; detail
// added afterwards roughens them like any other ground. Its channel, as wide as the river,
// meanders across the floodplain, widely where the river runs gentle and hardly at all where it
// runs steep, and cuts down through it and whatever detail rises across it, with walls as steep.
// A branch's channel ends on the channel of the river it joins. Where its bends closed on
// themselves it cut them off, and the loops it and its earlier courses abandoned lie across the
// floodplain as oxbows, bowls along the old channel that silt up as they age: the young holding
// still water, the oldest faint swales.
[[nodiscard]] RiverValleys river_valleys(const RiverGround& ground, const RiverSettings& settings,
                                         const RiverPlanet& planet);

} // namespace ws::world
