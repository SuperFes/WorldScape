#pragma once

#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>
#include <ws/terrain/sample.hpp>

#include <cstdint>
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

// Operations made ready to evaluate many points inside one box, such as a chunk's samples: what
// each operation needs from the region is worked out once. Gives exactly what evaluate() gives
// at every point in the box.
class Evaluator {
public:
    Evaluator(std::span<const Operation> ops, const Box& region);

    [[nodiscard]] FieldSample operator()(const Vec3& p, double spacing) const;

    // What an uplift needs from the region: either the loop is too far from all of it to ease
    // anywhere, so each point is inside or not as the region's centre is, or the edges that can
    // be nearest to some point in it.
    struct UpliftRegion {
        bool settled = false;
        bool inside = false;
        std::vector<std::uint32_t> edges;
    };

private:
    std::vector<Operation> ops_;
    // One per operation; empty for those that need nothing from the region.
    std::vector<std::optional<UpliftRegion>> regions_;
};

// What evaluate() can give anywhere in the box at any spacing: the distance range, and the
// material when it is certainly the same throughout.
struct FieldBound {
    Interval distance;
    std::optional<terrain::MaterialId> material;
};

[[nodiscard]] FieldBound bound(std::span<const Operation> ops, const Box& box);

} // namespace ws::model
