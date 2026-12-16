#pragma once

#include <ws/model/shape.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/model/surface_path.hpp>
#include <ws/terrain/sample.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <variant>
#include <vector>

namespace ws::model {

// The modelling operations shared by generation, editors and players. An operation changes the
// model's signed distance field and materials; the model is what its operations, applied in
// history order, make of empty space. Operations raising or lowering the ground move everything
// made before them straight up or down from the planet's centre, caves and cut-away ground alike,
// so they only ever move surfaces and never make new ones.

enum class Combine : std::uint8_t {
    // Solid where the shape or the model is. Everything inside the shape takes its material, and
    // so does open space where the shape is the nearer surface: a fillet blended between the two
    // belongs to whichever surface it is closer to.
    Add,
    // Carves the shape out; walls keep the material they cut into.
    Subtract,
    // Keeps only what lies inside the shape.
    Intersect,
};

// Booleans with a shape. A blend radius above zero rounds the seam where the surfaces meet.
struct ShapeOp {
    Shape shape;
    Combine combine = Combine::Add;
    double blend = 0.0;
    terrain::MaterialId material = terrain::material_none;

    friend bool operator==(const ShapeOp&, const ShapeOp&) = default;
};

// What displacement noise is attached to. Surface noise follows the direction from the planet's
// centre and moves the ground up or down, so the detail rides with the ground when larger
// operations raise or lower it; volume noise is fixed in space and roughens surfaces wherever they
// face, giving overhangs and 3D texture.
enum class Anchor : std::uint8_t { Surface, Volume };

enum class Pattern : std::uint8_t {
    // Rolling noise, raising and lowering about the surface.
    Rolling,
    // Sharp crests, only raising.
    Ridged,
};

// At ground `height` metres above a reference radius, an amplitude is scaled by `scale`, from 0 to
// 1. Between stops the scale is interpolated linearly and past the ends it holds; no stops scale
// by one everywhere.
struct RampStop {
    double height = 0.0;
    double scale = 1.0;

    friend bool operator==(const RampStop&, const RampStop&) = default;
};

inline constexpr std::size_t max_ramp_stops = 16;

// The scale a ramp gives at ground `height` metres above its reference radius.
[[nodiscard]] double ramp_scale(std::span<const RampStop> ramp, double height) noexcept;

// Fractal noise moving the point an outline is measured from along the surface, by at most
// `amplitude` metres, in octaves from `wavelength` metres halving `octaves` times and keeping only
// those the sampling can show: an outline measured from the moved point wanders naturally, with
// bays and headlands at every scale. Operations sharing a warp are moved as one, so outlines
// nested before stay nested. No amplitude, no warp.
struct Warp {
    std::uint64_t seed = 0;
    double amplitude = 0.0;
    double wavelength = 1.0;
    int octaves = 1;

    friend bool operator==(const Warp&, const Warp&) = default;
};
// Moves the surface by fractal noise of `amplitude` metres at most. Octaves start at
// `wavelength` metres and halve; each applies only where the model is sampled finely enough to
// show it, which is what gives coarser levels of detail the same ground with less detail.
struct Displace {
    std::uint64_t seed = 0;
    Anchor anchor = Anchor::Surface;
    Pattern pattern = Pattern::Rolling;
    double amplitude = 1.0;
    double wavelength = 1.0;
    int octaves = 1;
    // Amplitude ratio between successive octaves.
    double gain = 0.5;
    // Surface noise is laid out on a sphere of this radius about the planet's centre.
    double reference_radius = 1.0;
    // Scales the amplitude by the height of the ground, as the model stands before this
    // displacement, so detail can differ between plains, peaks and sea floors. Surface noise reads
    // the height of the ground it moves; between stops the scale may change by at most half over
    // the amplitude's height, so moved ground keeps its order. Initialized explicitly so
    // designated initializers may leave it out.
    std::vector<RampStop> ramp{}; // NOLINT(readability-redundant-member-init)
    // Moves where surface noise is read along the surface, so its crests wander rather than
    // follow the noise's lattice; none by default.
    Warp warp{};

    friend bool operator==(const Displace&, const Displace&) = default;
};

// Changes the material of whatever is solid inside the shape; never adds or removes solid.
struct Paint {
    Shape shape;
    terrain::MaterialId material = terrain::material_none;

    friend bool operator==(const Paint&, const Paint&) = default;
};

// Raises the ground inside a loop on the surface by `height` metres, or lowers it for a negative
// height, easing in across each vertex's width (metres along the reference sphere) centred on
// the loop: sculpting a region up or down. The ease is steepest at the loop and its slope falls
// off evenly to either side, so uplifts stacked half a width apart build an even incline. It acts
// fully on ground within `band` metres of the reference radius and fades out over a second band
// beyond, so ground far above or below is left alone; the height is at most half the band. The
// loop is measured from where `warp` moves each point.
struct Uplift {
    std::shared_ptr<const SurfaceLoop> loop;
    double height = 0.0;
    double reference_radius = 1.0;
    double band = 1.0;
    // Initialized explicitly so designated initializers may leave it out.
    Warp warp{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const Uplift& a, const Uplift& b) noexcept {
        const bool same_loop = a.loop == b.loop || (a.loop && b.loop && *a.loop == *b.loop);
        return same_loop && a.height == b.height && a.reference_radius == b.reference_radius &&
               a.band == b.band && a.warp == b.warp;
    }
};

// Paints the ground inside a loop on the surface: whatever lies above `depth` metres below the
// surface as the model stands, or above a sample cell's diagonal below it where the model is
// sampled more coarsely than that, so every solid corner of a cell the surface crosses shows the
// coat and a thin coat still shows at every level of detail. Past the loop the
// paint reaches out by up to each vertex's width, how far set by fractal surface noise from
// `wavelength` metres down to the finest detail sampled, so the borders where later paints overlap
// earlier ones fray naturally at every scale. It acts only within `band` metres of the reference
// radius. A course in place of the loop paints along it, out to each vertex's width either side,
// frayed the same way; with neither the whole surface is painted.
struct SurfacePaint {
    std::shared_ptr<const SurfaceLoop> loop;
    // Initialized explicitly so designated initializers may leave it out.
    std::shared_ptr<const SurfacePath> course{}; // NOLINT(readability-redundant-member-init)
    terrain::MaterialId material = terrain::material_none;
    double depth = 1.0;
    double reference_radius = 1.0;
    double band = 1.0;
    std::uint64_t seed = 0;
    double wavelength = 1.0;
    int octaves = 1;
    friend bool operator==(const SurfacePaint& a, const SurfacePaint& b) noexcept {
        const bool same_loop = a.loop == b.loop || (a.loop && b.loop && *a.loop == *b.loop);
        const bool same_course =
            a.course == b.course || (a.course && b.course && *a.course == *b.course);
        return same_loop && same_course && a.material == b.material && a.depth == b.depth &&
               a.reference_radius == b.reference_radius && a.band == b.band && a.seed == b.seed &&
               a.wavelength == b.wavelength && a.octaves == b.octaves;
    }
};

// A valley's cross-section where its course passes a vertex.
struct ValleySection {
    // Distance of the valley floor from the planet's centre.
    double bed_radius = 0.0;
    // Half the width of the flat floor, in metres along the reference sphere.
    double floor = 0.0;
    // How far the walls climb above the floor by the edge of the valley.
    double rise = 0.0;

    friend bool operator==(const ValleySection&, const ValleySection&) = default;
};

// Cuts a valley along a course on the surface, removing whatever lies above the valley's surface
// and below `top_radius`. Within the course's width either side the surface lies at the bed
// across the floor and climbs the walls beyond it, steepest midway, flattening out at `rise`
// above the bed at the width. Sections are interpolated linearly along each arc of the course,
// and where its arcs overlap the valley is cut to the lowest of their surfaces, as is ground
// under several valleys, so a confluence is never cut twice. Walls keep the material they cut
// into.
struct Valley {
    std::shared_ptr<const SurfacePath> course;
    // One for each vertex of the course.
    std::shared_ptr<const std::vector<ValleySection>> sections;
    double reference_radius = 1.0;
    double top_radius = 1.0;

    friend bool operator==(const Valley& a, const Valley& b) noexcept {
        const bool same_course =
            a.course == b.course || (a.course && b.course && *a.course == *b.course);
        const bool same_sections =
            a.sections == b.sections || (a.sections && b.sections && *a.sections == *b.sections);
        return same_course && same_sections && a.reference_radius == b.reference_radius &&
               a.top_radius == b.top_radius;
    }
};

// A hollow's cross-section where its course passes a vertex.
struct HollowSection {
    // How far the surface sinks across the floor.
    double depth = 0.0;
    // Half the width of the floor, in metres along the reference sphere.
    double floor = 0.0;
    friend bool operator==(const HollowSection&, const HollowSection&) = default;
};
// Presses a hollow into whatever surface lies along a course, within `band` metres of the
// reference radius: within the course's width either side the surface sinks by the section's
// depth across the floor, easing back up the walls to nothing at the width, steepest midway.
// Sections are interpolated linearly along each arc of the course, and where its arcs overlap the
// surface sinks by the deepest of them. Unlike a valley it cuts to no set radius: it follows the
// ground it presses into, however earlier operations shaped it.
struct Hollow {
    std::shared_ptr<const SurfacePath> course;
    // One for each vertex of the course.
    std::shared_ptr<const std::vector<HollowSection>> sections;
    double reference_radius = 1.0;
    double band = 1.0;
    friend bool operator==(const Hollow& a, const Hollow& b) noexcept {
        const bool same_course =
            a.course == b.course || (a.course && b.course && *a.course == *b.course);
        const bool same_sections =
            a.sections == b.sections || (a.sections && b.sections && *a.sections == *b.sections);
        return same_course && same_sections && a.reference_radius == b.reference_radius &&
               a.band == b.band;
    }
};
// Gullies worn down the slopes of the ground as it stands before this operation: branching into
// one another, deepest on the steepest ground and none on flat ground, moving the surface by at
// most `amplitude` metres. Octaves start at `wavelength` metres and halve; each shows only where
// the model is sampled finely enough. The slope is read from the ground on a lattice an eighth
// of the wavelength apart, or as far apart as the samples where they are farther, and smoothed
// between its points.
struct Erode {
    std::uint64_t seed = 0;
    double amplitude = 1.0;
    double wavelength = 1.0;
    int octaves = 1;
    // Amplitude ratio between successive octaves.
    double gain = 0.5;
    // Ground this steep, in rise per run, or steeper wears fully; gentler ground wears less.
    double full_slope = 1.0;
    // Heights above the reference radius between which what gullies give way to, where they fade
    // on gentler ground, rises from the slope's mean level, so low ground is neither raised nor
    // lowered on the whole, to the crests of peaks, which gullies only cut down from.
    double foot_height = 0.0;
    double peak_height = 1.0;
    // Gullies are laid out on a sphere of this radius about the planet's centre.
    double reference_radius = 1.0;
    // Scales the amplitude by the height of the ground under the point, as for Displace.
    std::vector<RampStop> ramp{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const Erode&, const Erode&) = default;
};

using Operation =
    std::variant<ShapeOp, Displace, Paint, Uplift, SurfacePaint, Valley, Hollow, Erode>;

// Finite parameters within their meaningful ranges; solid-making operations carry a solid
// material.
[[nodiscard]] bool is_valid(const Operation& op);

// Where the operation acts. Outside this box it changes no sign and no solid's material; a
// distance, or which surface open space is nearest to, changes only where both the old and the
// new distance are at least as far from zero as the point is from the box.
[[nodiscard]] Box influence(const Operation& op);

// How far the operation can move the distance at any point, in either direction.
[[nodiscard]] double reach(const Operation& op);

// Between the points of the lattice erosion reads the ground on, when sampled at this spacing;
// 0 where its octaves are all too fine to show and it reads nothing.
[[nodiscard]] double erosion_step(const Erode& op, double spacing);

// How far from a point the operation reads the field earlier operations made, to act there when
// sampled at this spacing.
[[nodiscard]] double lookaround(const Operation& op, double spacing);
// How far from a sample this far apart each of these operations, in history order, may read: an
// operation reading the field samples the operations before it farther apart, at which they may
// read farther in turn.
[[nodiscard]] std::vector<double> lookarounds(std::span<const Operation> ops, double spacing);

} // namespace ws::model
