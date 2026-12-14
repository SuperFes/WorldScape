#pragma once

#include <ws/dmath/vec3.hpp>

#include <limits>
#include <variant>

namespace ws::model {

using dmath::Vec3;

// Positions in the model are metres relative to the planet's centre: exact for any planet, since
// fixed-point world positions convert to doubles without loss far beyond planetary sizes.

// An axis-aligned box in model space; an infinite one stands for "everywhere".
struct Box {
    Vec3 min;
    Vec3 max;

    [[nodiscard]] static constexpr Box everywhere() noexcept {
        constexpr double inf = std::numeric_limits<double>::infinity();
        return Box{.min = {.x = -inf, .y = -inf, .z = -inf}, .max = {.x = inf, .y = inf, .z = inf}};
    }
    [[nodiscard]] bool is_everywhere() const noexcept;
    [[nodiscard]] bool intersects(const Box& other) const noexcept;
    [[nodiscard]] Box expanded(double margin) const noexcept;

    friend constexpr bool operator==(const Box&, const Box&) noexcept = default;
};

// A closed range of values; lo <= hi.
struct Interval {
    double lo = 0.0;
    double hi = 0.0;

    friend constexpr bool operator==(const Interval&, const Interval&) noexcept = default;
};

struct Sphere {
    Vec3 centre;
    double radius = 1.0;

    friend constexpr bool operator==(const Sphere&, const Sphere&) noexcept = default;
};

// Every point within `radius` of the segment from a to b.
struct Capsule {
    Vec3 a;
    Vec3 b;
    double radius = 1.0;

    friend constexpr bool operator==(const Capsule&, const Capsule&) noexcept = default;
};

using Shape = std::variant<Sphere, Capsule>;

// Exact signed distance: negative inside.
[[nodiscard]] double distance(const Shape& shape, const Vec3& p);
// The smallest box holding the shape.
[[nodiscard]] Box bounds(const Shape& shape);
// Contains every value distance() takes over the box.
[[nodiscard]] Interval distance_range(const Shape& shape, const Box& box);
// Finite positions and a positive radius.
[[nodiscard]] bool is_valid(const Shape& shape);

} // namespace ws::model
