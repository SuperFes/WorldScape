#pragma once

#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>
#include <ws/terrain/sample.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace ws::model {

// Distance standing in for "no surface anywhere near": empty space before any operation.
inline constexpr double far_away = 1.0e9;

struct FieldSample {
    double distance = far_away;
    terrain::MaterialId material = terrain::material_none;

    friend constexpr bool operator==(const FieldSample&, const FieldSample&) noexcept = default;
};

// The model at `p`, sampled `spacing` metres apart: detail finer than the spacing can show is
// left out. Operations apply in the order given.
[[nodiscard]] FieldSample evaluate(std::span<const Operation> ops, const Vec3& p, double spacing);

// What evaluate() can give anywhere in a box at any spacing: the distance range, and the
// material when it is certainly the same throughout.
struct FieldBound {
    Interval distance;
    std::optional<terrain::MaterialId> material;
};

// The points whose direction from the planet's centre lies within `cone` radians of `axis`, at
// distances from the centre in `radii`: one direction's column when the cone is zero. Regions
// across a sphere are judged by direction and height, which a box around a tall column gets badly
// wrong: it reaches as far sideways as the column is tall.
struct Sector {
    Vec3 axis;
    double cone = 0.0;
    Interval radii;
};

// Operations made ready to evaluate many points inside one region, sampled `spacing` metres apart,
// such as a chunk's samples: what each operation needs from the region is worked out once, and
// operations that cannot change anything there are left out. Gives exactly what evaluate() gives
// at that spacing at every point in the region.
class Evaluator {
public:
    Evaluator(std::span<const Operation> ops, const Box& region, double spacing);
    // The sector's axis must be nonzero, its cone at least zero, its radii ordered from zero up.
    Evaluator(std::span<const Operation> ops, const Sector& region, double spacing);

    // The same operations made ready for a region inside this one's, reconsidering only what this
    // region left open: far cheaper than starting from the operations again. A sector over the same
    // directions as this region's keeps everything worked out across the sphere.
    [[nodiscard]] Evaluator within(const Box& part) const;
    [[nodiscard]] Evaluator within(const Sector& part) const;

    [[nodiscard]] FieldSample operator()(const Vec3& p) const;
    // The region made ready for, as a sector, and how far apart it is sampled.
    [[nodiscard]] const Sector& region() const noexcept { return sector_; }
    [[nodiscard]] double spacing() const noexcept { return spacing_; }

    // Whether the operations acting in the region make a height field: ground lying at one radius
    // above each direction, as everything generation makes does. Shapes other than spheres about
    // the centre, blended shapes and volume noise make surfaces that may face any way.
    [[nodiscard]] bool height_field() const;
    // The outermost radius where the ground stands above `direction`, one of the region's, worked
    // out from the operations in history order rather than searched for: within a micrometre of
    // where operator() turns from open space to solid. Nothing where no ground stands within the
    // region's radii, or where the region is no height field.
    [[nodiscard]] std::optional<double> ground(const Vec3& direction) const;
    struct GroundSample {
        double radius = 0.0;
        // The field `depth` below the ground.
        FieldSample beneath;
    };
    // The ground above `direction` as ground() finds it, and the field `depth` below it as
    // operator() gives it there, reading what depends on the direction alone once for both.
    [[nodiscard]] std::optional<GroundSample> surface(const Vec3& direction, double depth) const;
    // What operator() can give anywhere in the region.
    [[nodiscard]] FieldBound bound() const;
    // A radius above which the region holds no solid, as far as its bounds show: never below the
    // highest solid in it, though it may lie above, and within `tolerance` of the lowest radius
    // the bounds can show clear. The region's innermost radius where they show it clear
    // throughout, its outermost where they show it clear nowhere. Bounds over a wide region add
    // up features apart from each other, so the narrower the region the closer it lies.
    [[nodiscard]] double clear_above(double tolerance) const;

    // What an operation acting across a loop needs from the region: either the loop's easing or
    // fraying reaches none of it, so the whole region is inside the loop (regions wholly outside
    // leave the operation out), or the edges that can be nearest to some point in it.
    struct LoopRegion {
        bool settled = false;
        std::vector<std::uint32_t> edges;
    };

private:
    struct Active {
        std::uint32_t op = 0;
        // Only for operations with a loop.
        LoopRegion loop;
        // How far from the centre the operation is evaluated for points of the region, once the
        // operations after it have moved them up or down.
        Interval radii;
    };

    Evaluator(std::shared_ptr<const std::vector<Operation>> ops, const Box& box,
              const Sector& sector, double spacing);
    struct DirectionTerms;
    void prepare_all();
    // The operations before `end` that act within the region. Folds of these ending at any
    // earlier operation are prepared for too when `any_end` is set.
    [[nodiscard]] std::vector<Active> prepared(const Sector& region, std::size_t end,
                                               bool any_end) const;
    // Those of `active`, made ready over `from`, that act within `to`, a region inside it.
    [[nodiscard]] std::vector<Active> refine(std::span<const Active> active, const Sector& from,
                                             const Sector& to, bool any_end) const;
    // The region the ground lattices of the active erosions are read across.
    [[nodiscard]] Sector lattice_region(const Sector& region) const;
    [[nodiscard]] Evaluator refined(const Box& box, const Sector& sector) const;
    // The radii each active operation is read at for points of the region's directions at
    // `radii`, inside its own; nothing for those acting on none of them.
    [[nodiscard]] std::vector<std::optional<Interval>> acting_within(Interval radii) const;
    // What the active operations, read at these radii, can give anywhere in the region.
    [[nodiscard]] FieldBound bound_within(std::span<const std::optional<Interval>> acting,
                                          const Box& box, const Sector& sector) const;
    // The field the active operations before `end` make at p.
    [[nodiscard]] FieldSample fold(std::span<const Active> active, std::uint32_t end, const Vec3& p,
                                   double spacing, DirectionTerms& terms) const;
    // The radius each of `active` acts at for p, each operation moving the ground moving all
    // before it.
    [[nodiscard]] std::vector<double> acting_radii(std::span<const Active> active, const Vec3& p,
                                                   double spacing, DirectionTerms& terms) const;
    // The ground along unit direction `d` made by the active operations before `end`, as ground()
    // finds it; operations that keep no height field are passed over.
    [[nodiscard]] std::optional<double> ground_along(std::span<const Active> active,
                                                     std::uint32_t end, const Vec3& d,
                                                     double spacing, DirectionTerms& terms) const;
    // How far the erosion raises the ground along unit direction `up`.
    [[nodiscard]] double erosion(const Erode& o, std::uint32_t op, const Vec3& up,
                                 double spacing) const;
    struct GroundLattice;
    [[nodiscard]] double ground_height(const Erode& o, std::uint32_t op, const Vec3& q,
                                       double step) const;

    std::shared_ptr<const std::vector<Operation>> ops_;
    // The region both ways, each holding the other: the box for shapes, the sector for everything
    // laid over the sphere.
    Box box_;
    Sector sector_;
    double spacing_ = 0.0;
    std::vector<Active> active_;
    // For operations that read the field around a point: everything before the last of them,
    // made ready over the region grown by how far they all look around together.
    double lookaround_ = 0.0;
    Sector around_;
    std::vector<Active> around_active_;
    // Shared with the evaluators refined from this one.
    std::shared_ptr<GroundLattice> lattice_;
};

[[nodiscard]] FieldBound bound(std::span<const Operation> ops, const Box& box, double spacing);

// How far the operation can move the field's values anywhere in the box: at most reach(), and
// nothing for an uplift whose loop leaves the whole box outside it.
[[nodiscard]] double reach_within(const Operation& op, const Box& box);

} // namespace ws::model
