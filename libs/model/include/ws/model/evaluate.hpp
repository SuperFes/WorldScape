#pragma once

#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>
#include <ws/terrain/sample.hpp>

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

// Operations made ready to evaluate many points inside one box, such as a chunk's samples: what
// each operation needs from the region is worked out once, and operations that cannot change
// anything there are left out. Gives exactly what evaluate() gives at every point in the box.
class Evaluator {
public:
    Evaluator(std::span<const Operation> ops, const Box& region);

    // The same operations made ready for a box inside this one's region, reconsidering only what
    // this region left open: far cheaper than starting from the operations again.
    [[nodiscard]] Evaluator within(const Box& part) const;

    [[nodiscard]] FieldSample operator()(const Vec3& p, double spacing) const;

    // What operator() can give anywhere in the region at this spacing.
    [[nodiscard]] FieldBound bound(double spacing) const;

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
    };

    Evaluator(std::shared_ptr<const std::vector<Operation>> ops, const Box& region);

    std::shared_ptr<const std::vector<Operation>> ops_;
    Box region_;
    std::vector<Active> active_;
};

[[nodiscard]] FieldBound bound(std::span<const Operation> ops, const Box& box, double spacing);

// How far the operation can move the field's values anywhere in the box: at most reach(), and
// nothing for an uplift whose loop leaves the whole box outside it.
[[nodiscard]] double reach_within(const Operation& op, const Box& box);

} // namespace ws::model
