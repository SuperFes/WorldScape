#include <ws/model/ground.hpp>

#include <ws/core/assert.hpp>
#include <ws/model/evaluate.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace ws::model {

namespace {

// Directions answered from one prepared region without dividing it further.
constexpr std::size_t leaf_directions = 8;
constexpr int narrowing_steps = 64;

Box segment_box(const Vec3& d, const Interval& radii) {
    const Vec3 a = d * radii.lo;
    const Vec3 b = d * radii.hi;
    return Box{.min = {.x = std::min(a.x, b.x), .y = std::min(a.y, b.y), .z = std::min(a.z, b.z)},
               .max = {.x = std::max(a.x, b.x), .y = std::max(a.y, b.y), .z = std::max(a.z, b.z)}};
}

Box enclosing(std::span<const Vec3> directions, std::span<const std::uint32_t> which,
              const Interval& radii) {
    Box box = segment_box(directions[which.front()], radii);
    for (const std::uint32_t i : which) {
        const Box b = segment_box(directions[i], radii);
        box.min = {.x = std::min(box.min.x, b.min.x),
                   .y = std::min(box.min.y, b.min.y),
                   .z = std::min(box.min.z, b.min.z)};
        box.max = {.x = std::max(box.max.x, b.max.x),
                   .y = std::max(box.max.y, b.max.y),
                   .z = std::max(box.max.z, b.max.z)};
    }
    return box;
}

std::optional<double> march(const Evaluator& field, const Vec3& d, const Interval& radii,
                            double spacing) {
    const auto solid = [&](double r) { return field(d * r, spacing).distance <= 0.0; };
    double above = radii.hi;
    if (solid(above)) {
        return std::nullopt;
    }
    double below = above;
    do {
        above = below;
        below = std::max(above - spacing, radii.lo);
        if (solid(below)) {
            for (int i = 0; i < narrowing_steps && above - below > 0.0; ++i) {
                const double mid = 0.5 * (above + below);
                if (mid <= below || mid >= above) {
                    break;
                }
                (solid(mid) ? below : above) = mid;
            }
            return below;
        }
    } while (below > radii.lo);
    return std::nullopt;
}

struct Pending {
    Evaluator field;
    std::vector<std::uint32_t> which;
};

} // namespace

std::vector<std::optional<double>> ground_radii(std::span<const Operation> ops,
                                                std::span<const Vec3> directions, Interval radii,
                                                double spacing) {
    WS_ASSERT(spacing > 0.0, "ground is found one positive spacing at a time");
    WS_ASSERT(radii.lo <= radii.hi, "ground is searched for in an ordered range");
    std::vector<std::optional<double>> out(directions.size());
    if (directions.empty()) {
        return out;
    }
    std::vector<std::uint32_t> all(directions.size());
    for (std::size_t i = 0; i < all.size(); ++i) {
        all[i] = static_cast<std::uint32_t>(i);
    }
    std::vector<Pending> pending;
    pending.push_back(
        {.field = Evaluator(ops, enclosing(directions, all, radii)), .which = std::move(all)});
    while (!pending.empty()) {
        Pending node = std::move(pending.back());
        pending.pop_back();
        if (node.which.size() <= leaf_directions) {
            for (const std::uint32_t i : node.which) {
                const Evaluator local = node.field.within(segment_box(directions[i], radii));
                out[i] = march(local, directions[i], radii, spacing);
            }
            continue;
        }
        // Halve along the widest axis of the directions' box.
        const Box box = enclosing(directions, node.which, radii);
        const Vec3 size = box.max - box.min;
        const auto coordinate = [&](std::uint32_t i) {
            const Vec3& d = directions[i];
            if (size.x >= size.y && size.x >= size.z) {
                return d.x;
            }
            return size.y >= size.z ? d.y : d.z;
        };
        const auto middle = node.which.begin() + static_cast<std::ptrdiff_t>(node.which.size() / 2);
        std::nth_element(node.which.begin(), middle, node.which.end(),
                         [&](std::uint32_t a, std::uint32_t b) {
                             const double ca = coordinate(a);
                             const double cb = coordinate(b);
                             return ca < cb || (ca == cb && a < b);
                         });
        std::vector<std::uint32_t> low(node.which.begin(), middle);
        std::vector<std::uint32_t> high(middle, node.which.end());
        Evaluator low_field = node.field.within(enclosing(directions, low, radii));
        Evaluator high_field = node.field.within(enclosing(directions, high, radii));
        pending.push_back({.field = std::move(high_field), .which = std::move(high)});
        pending.push_back({.field = std::move(low_field), .which = std::move(low)});
    }
    return out;
}

} // namespace ws::model
