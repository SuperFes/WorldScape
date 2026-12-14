#pragma once

#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>
#include <ws/terrain/sample.hpp>

#include <optional>
#include <span>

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

// What evaluate() can give anywhere in the box at any spacing: the distance range, and the
// material when it is certainly the same throughout.
struct FieldBound {
    Interval distance;
    std::optional<terrain::MaterialId> material;
};

[[nodiscard]] FieldBound bound(std::span<const Operation> ops, const Box& box);

} // namespace ws::model
