#include <ws/mesh/distance.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <utility>
#include <vector>

namespace ws::mesh {

using dmath::Vec3;

double point_triangle_distance(const Vec3& p, const Vec3& a, const Vec3& b,
                               const Vec3& c) noexcept {
    // Ericson, Real-Time Collision Detection 5.1.5: find the Voronoi region of p.
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const double d1 = dot(ab, ap);
    const double d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return length(p - a);
    }
    const Vec3 bp = p - b;
    const double d3 = dot(ab, bp);
    const double d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        return length(p - b);
    }
    const double vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        return length(p - (a + (ab * (d1 / (d1 - d3)))));
    }
    const Vec3 cp = p - c;
    const double d5 = dot(ab, cp);
    const double d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        return length(p - c);
    }
    const double vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        return length(p - (a + (ac * (d2 / (d2 - d6)))));
    }
    const double va = (d3 * d6) - (d5 * d4);
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return length(p - (b + ((c - b) * w)));
    }
    const double denominator = va + vb + vc;
    if (denominator == 0.0) {
        // Degenerate: every corner on one line, handled by its three edges.
        return std::min({length(p - a), length(p - b), length(p - c)});
    }
    const double v = vb / denominator;
    const double w = vc / denominator;
    return length(p - (a + (ab * v) + (ac * w)));
}

namespace {

constexpr std::uint32_t leaf_size = 4;

Vec3 min_of(const Vec3& a, const Vec3& b) noexcept {
    return {.x = std::min(a.x, b.x), .y = std::min(a.y, b.y), .z = std::min(a.z, b.z)};
}

Vec3 max_of(const Vec3& a, const Vec3& b) noexcept {
    return {.x = std::max(a.x, b.x), .y = std::max(a.y, b.y), .z = std::max(a.z, b.z)};
}

double axis(const Vec3& v, int which) noexcept {
    if (which == 0) {
        return v.x;
    }
    return which == 1 ? v.y : v.z;
}

int longest_axis(const Vec3& size) noexcept {
    if (size.x >= size.y && size.x >= size.z) {
        return 0;
    }
    return size.y >= size.z ? 1 : 2;
}

} // namespace

NearestTriangles::NearestTriangles(const TriangleMesh& mesh) {
    corners_.reserve(mesh.triangles.size());
    for (const Triangle& t : mesh.triangles) {
        corners_.push_back({mesh.positions.at(t.corners[0]), mesh.positions.at(t.corners[1]),
                            mesh.positions.at(t.corners[2])});
    }
    if (corners_.empty()) {
        return;
    }
    order_.resize(corners_.size());
    std::ranges::iota(order_, std::uint32_t{0});
    std::vector<Vec3> centres;
    centres.reserve(corners_.size());
    for (const auto& c : corners_) {
        centres.push_back((c[0] + c[1] + c[2]) / 3.0);
    }

    const auto box_of = [&](std::uint32_t first, std::uint32_t count) {
        Box box{.low = corners_[order_[first]][0], .high = corners_[order_[first]][0]};
        for (std::uint32_t i = first; i < first + count; ++i) {
            for (const Vec3& p : corners_[order_[i]]) {
                box.low = min_of(box.low, p);
                box.high = max_of(box.high, p);
            }
        }
        return box;
    };

    nodes_.push_back(Node{.box = box_of(0, static_cast<std::uint32_t>(order_.size())),
                          .first = 0,
                          .count = static_cast<std::uint32_t>(order_.size())});
    std::vector<std::size_t> pending{0};
    while (!pending.empty()) {
        const std::size_t at = pending.back();
        pending.pop_back();
        const Node node = nodes_[at];
        if (node.count <= leaf_size) {
            continue;
        }
        // Split at the median centre along the box's longest side.
        const Vec3 size = node.box.high - node.box.low;
        const int longest = longest_axis(size);
        const std::uint32_t half = node.count / 2;
        const auto begin = order_.begin() + node.first;
        std::nth_element(begin, begin + half, begin + node.count,
                         [&](std::uint32_t a, std::uint32_t b) {
                             const double ca = axis(centres[a], longest);
                             const double cb = axis(centres[b], longest);
                             return ca < cb || (ca == cb && a < b);
                         });
        const auto children = static_cast<std::uint32_t>(nodes_.size());
        nodes_.push_back(Node{.box = box_of(node.first, half), .first = node.first, .count = half});
        nodes_.push_back(Node{.box = box_of(node.first + half, node.count - half),
                              .first = node.first + half,
                              .count = node.count - half});
        nodes_[at].first = children;
        nodes_[at].count = 0;
        pending.push_back(children);
        pending.push_back(children + 1);
    }
}

std::optional<NearestTriangles::Hit> NearestTriangles::nearest(const Vec3& p) const {
    if (nodes_.empty()) {
        return std::nullopt;
    }
    const auto box_distance = [&](const Box& box) {
        const Vec3 outside = max_of(max_of(box.low - p, p - box.high), Vec3{});
        return length(outside);
    };
    Hit best{.distance = std::numeric_limits<double>::infinity(), .triangle = 0};
    std::vector<std::uint32_t> pending{0};
    while (!pending.empty()) {
        const Node& node = nodes_[pending.back()];
        pending.pop_back();
        if (box_distance(node.box) >= best.distance) {
            continue;
        }
        if (node.count > 0) {
            for (std::uint32_t i = node.first; i < node.first + node.count; ++i) {
                const std::uint32_t t = order_[i];
                const double d = distance_to(p, t);
                if (d < best.distance || (d == best.distance && t < best.triangle)) {
                    best = Hit{.distance = d, .triangle = t};
                }
            }
            continue;
        }
        // The nearer child goes on top, so it is searched first and prunes the other.
        const double left = box_distance(nodes_[node.first].box);
        const double right = box_distance(nodes_[node.first + 1].box);
        if (left <= right) {
            pending.push_back(node.first + 1);
            pending.push_back(node.first);
        } else {
            pending.push_back(node.first);
            pending.push_back(node.first + 1);
        }
    }
    return best;
}

double NearestTriangles::distance_to(const Vec3& p, std::uint32_t triangle) const {
    const auto& c = corners_.at(triangle);
    return point_triangle_distance(p, c[0], c[1], c[2]);
}

namespace {

// Every point of triangle abc lies within this of one of its corners. An acute triangle holds
// its circumcentre, the point furthest from all three; any other lies within the circle on its
// longest side, every point of which is within longest/sqrt(2) of that side's ends.
double corner_reach(const Vec3& a, const Vec3& b, const Vec3& c) noexcept {
    const double ab = length(b - a);
    const double bc = length(c - b);
    const double ca = length(a - c);
    const double longest = std::max({ab, bc, ca});
    const double rest = (ab * ab) + (bc * bc) + (ca * ca) - (longest * longest);
    const double twice_area = length(cross(b - a, c - a));
    if (rest > longest * longest && twice_area > 0.0) {
        return ab * bc * ca / (2.0 * twice_area);
    }
    return longest / std::numbers::sqrt2;
}

struct Piece {
    std::array<Vec3, 3> corner;
    std::array<double, 3> distance{};
    std::array<std::uint32_t, 3> nearest{};
};

class Measure {
public:
    Measure(const NearestTriangles& to, const FurthestOptions& options)
        : to_(to), options_(options) {}

    void corner(Piece& piece, std::size_t k, const Vec3& p) {
        const NearestTriangles::Hit hit = to_.nearest(p).value_or(NearestTriangles::Hit{});
        piece.corner.at(k) = p;
        piece.distance.at(k) = hit.distance;
        piece.nearest.at(k) = hit.triangle;
        lower_ = std::max(lower_, hit.distance);
    }

    // Distance to the whole surface grows no faster than the point moves, bounding the piece by
    // its corners plus its reach. Distance to one triangle is convex, so over the piece it peaks
    // at a corner: the triangle nearest any corner bounds the piece too.
    [[nodiscard]] double bound(const Piece& q) const {
        double out = std::max({q.distance[0], q.distance[1], q.distance[2]}) +
                     corner_reach(q.corner[0], q.corner[1], q.corner[2]);
        for (std::size_t j = 0; j < 3; ++j) {
            if ((j > 0 && q.nearest[j] == q.nearest[0]) ||
                (j == 2 && q.nearest[2] == q.nearest[1])) {
                continue;
            }
            double worst = q.distance.at(j);
            for (std::size_t k = 0; k < 3 && worst < out; ++k) {
                if (k == j) {
                    continue;
                }
                worst = std::max(worst, q.nearest.at(k) == q.nearest.at(j)
                                            ? q.distance.at(k)
                                            : to_.distance_to(q.corner.at(k), q.nearest.at(j)));
            }
            out = std::min(out, worst);
        }
        return out;
    }

    [[nodiscard]] double tolerance() const noexcept {
        return std::max(options_.absolute_tolerance, options_.relative_tolerance * lower_);
    }

    // Splits the piece until each part's bound lies within the tolerance of the furthest corner
    // found so far. The tolerance only grows, so parts settled early stay within it.
    void refine(const Piece& start) {
        std::vector<Piece> pending{start};
        while (!pending.empty()) {
            const Piece q = pending.back();
            pending.pop_back();
            const double b = bound(q);
            if (b <= lower_ + tolerance()) {
                settled_ = std::max(settled_, b);
                continue;
            }
            // Halving every side quarters the piece.
            Piece mid;
            for (std::size_t k = 0; k < 3; ++k) {
                corner(mid, k, (q.corner.at(k) + q.corner.at((k + 1) % 3)) * 0.5);
            }
            const auto part = [&](std::size_t a, std::size_t b2, std::size_t c, const Piece& pa,
                                  const Piece& pb, const Piece& pc) {
                return Piece{.corner = {pa.corner.at(a), pb.corner.at(b2), pc.corner.at(c)},
                             .distance = {pa.distance.at(a), pb.distance.at(b2), pc.distance.at(c)},
                             .nearest = {pa.nearest.at(a), pb.nearest.at(b2), pc.nearest.at(c)}};
            };
            pending.push_back(part(0, 0, 2, q, mid, mid));
            pending.push_back(part(0, 1, 1, mid, q, mid));
            pending.push_back(part(2, 1, 2, mid, mid, q));
            pending.push_back(mid);
        }
    }

    [[nodiscard]] Furthest result() const noexcept {
        return Furthest{.at_least = lower_, .at_most = std::max(lower_, settled_)};
    }

private:
    const NearestTriangles& to_;
    FurthestOptions options_;
    double lower_ = 0.0;
    double settled_ = 0.0;
};

} // namespace

Result<Furthest> furthest_distance(const TriangleMesh& from, const NearestTriangles& to,
                                   const FurthestOptions& options) {
    if (Status valid = validate(from); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (!std::isfinite(options.absolute_tolerance) || options.absolute_tolerance <= 0.0 ||
        !std::isfinite(options.relative_tolerance) || options.relative_tolerance < 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          "tolerances must be finite, the absolute one above zero");
    }
    if (from.triangles.empty()) {
        return Furthest{};
    }
    if (to.size() == 0) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{} triangles measured against an empty surface", from.triangles.size()));
    }
    Measure measure{to, options};
    // Every corner first, so the furthest one found sets the tolerance before any refining.
    std::vector<Piece> pieces(from.triangles.size());
    for (std::size_t t = 0; t < pieces.size(); ++t) {
        for (std::size_t k = 0; k < 3; ++k) {
            measure.corner(pieces[t], k, from.positions[from.triangles[t].corners.at(k)]);
        }
    }
    for (const Piece& piece : pieces) {
        measure.refine(piece);
    }
    return measure.result();
}

} // namespace ws::mesh
