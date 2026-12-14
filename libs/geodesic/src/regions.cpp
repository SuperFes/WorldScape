#include <ws/geodesic/regions.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/vec3.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace ws::geodesic {

namespace {

using dmath::Vec3;

constexpr double nearest_crossing = 1.0 / 16.0;
constexpr std::uint32_t none = 0xFFFF'FFFFU;

using EdgeKey = std::pair<CellId, CellId>;

EdgeKey key_of(CellId a, CellId b) noexcept {
    return a < b ? EdgeKey{a, b} : EdgeKey{b, a};
}

// Connected cells sharing a label, numbered in order of their lowest cell.
void label_regions(const Grid& grid, std::span<const std::uint32_t> labels, Regions& out) {
    const std::size_t n = grid.cell_count();
    out.region_of_cell.assign(n, none);
    std::vector<CellId> pending;
    for (std::size_t start = 0; start < n; ++start) {
        if (out.region_of_cell[start] != none) {
            continue;
        }
        const auto id = static_cast<RegionId>(out.regions.size());
        const std::uint32_t label = labels[start];
        out.regions.push_back({.label = label, .cells = 0, .outlines = {}});
        out.region_of_cell[start] = id;
        pending.assign(1, static_cast<CellId>(start));
        while (!pending.empty()) {
            const CellId c = pending.back();
            pending.pop_back();
            ++out.regions[id].cells;
            for (const CellId next : grid.neighbours(c)) {
                if (out.region_of_cell[next] == none && labels[next] == label) {
                    out.region_of_cell[next] = id;
                    pending.push_back(next);
                }
            }
        }
    }
}

struct Segment {
    std::uint32_t from = 0;
    std::uint32_t to = 0;
    RegionId left = 0;
    RegionId right = 0;
};

// The border's points and the pieces between them: one piece across each triangle two regions
// share, three meeting at a junction inside each triangle three regions share.
class Tracer {
public:
    Tracer(const Grid& grid, std::span<const double> margins, const Regions& regions)
        : grid_(grid), margins_(margins), regions_(regions) {}

    void trace() {
        for (TriangleId t = 0; t < grid_.triangle_count(); ++t) {
            const auto& cells = grid_.triangle(t).cells;
            const std::array<RegionId, 3> r{region(cells[0]), region(cells[1]), region(cells[2])};
            if (r[0] == r[1] && r[1] == r[2]) {
                continue;
            }
            if (r[0] != r[1] && r[1] != r[2] && r[2] != r[0]) {
                junction(cells, r);
                continue;
            }
            // The corner on its own; walking from its outgoing edge to its incoming one keeps
            // it on the left in a counter-clockwise triangle.
            std::size_t k = 2;
            if (r[1] == r[2]) {
                k = 0;
            } else if (r[0] == r[2]) {
                k = 1;
            }
            const CellId v = cells[k];
            const CellId next = cells[(k + 1) % 3];
            const CellId prev = cells[(k + 2) % 3];
            segments_.push_back({.from = crossing(v, next),
                                 .to = crossing(prev, v),
                                 .left = r[k],
                                 .right = r[(k + 1) % 3]});
        }
    }

    [[nodiscard]] const std::vector<Vec3>& points() const noexcept { return points_; }
    [[nodiscard]] const std::vector<Segment>& segments() const noexcept { return segments_; }
    [[nodiscard]] bool is_junction(std::uint32_t node) const noexcept { return junction_[node]; }

private:
    [[nodiscard]] RegionId region(CellId c) const { return regions_.region_of_cell[c]; }

    std::uint32_t add_point(const Vec3& p, bool junction) {
        points_.push_back(p);
        junction_.push_back(junction);
        return static_cast<std::uint32_t>(points_.size() - 1);
    }

    // Where the border crosses the edge between two cells of different regions, shared by
    // both triangles along it.
    std::uint32_t crossing(CellId a, CellId b) {
        const EdgeKey key = key_of(a, b);
        if (const auto found = crossings_.find(key); found != crossings_.end()) {
            return found->second;
        }
        const double ma = margins_[key.first];
        const double mb = margins_[key.second];
        const double t = std::clamp(ma / (ma + mb), nearest_crossing, 1.0 - nearest_crossing);
        const Vec3 p = dmath::normalized((grid_.centre(key.first) * (1.0 - t)) +
                                         (grid_.centre(key.second) * t));
        const std::uint32_t node = add_point(p, false);
        crossings_.emplace(key, node);
        return node;
    }

    // Three borders meeting inside the triangle; each runs from its edge to the junction with
    // the edge's first corner, counter-clockwise, on its left.
    void junction(const std::array<CellId, 3>& cells, const std::array<RegionId, 3>& r) {
        std::array<std::uint32_t, 3> edge{};
        Vec3 sum{};
        for (std::size_t k = 0; k < 3; ++k) {
            edge[k] = crossing(cells[k], cells[(k + 1) % 3]);
            sum = sum + points_[edge[k]];
        }
        const std::uint32_t centre = add_point(dmath::normalized(sum), true);
        for (std::size_t k = 0; k < 3; ++k) {
            segments_.push_back(
                {.from = edge[k], .to = centre, .left = r[k], .right = r[(k + 1) % 3]});
        }
    }

    const Grid& grid_;
    std::span<const double> margins_;
    const Regions& regions_;
    std::vector<Vec3> points_;
    std::vector<bool> junction_;
    std::map<EdgeKey, std::uint32_t> crossings_;
    std::vector<Segment> segments_;
};

// Chains of segments between junctions, and the nodes each starts and ends at.
struct ChainEnds {
    std::uint32_t first = 0;
    std::uint32_t last = 0;
};

class Chainer {
public:
    Chainer(const Tracer& tracer, Regions& out) : tracer_(tracer), out_(out) {
        const auto& segments = tracer_.segments();
        incident_.resize(tracer_.points().size());
        for (std::size_t s = 0; s < segments.size(); ++s) {
            incident_[segments[s].from].push_back(static_cast<std::uint32_t>(s));
            incident_[segments[s].to].push_back(static_cast<std::uint32_t>(s));
        }
        used_.assign(segments.size(), false);
    }

    void chain() {
        const auto& segments = tracer_.segments();
        for (std::uint32_t node = 0; node < incident_.size(); ++node) {
            if (!tracer_.is_junction(node)) {
                continue;
            }
            for (const std::uint32_t s : incident_[node]) {
                if (!used_[s]) {
                    walk(node, s, false);
                }
            }
        }
        // What is left closes on itself without meeting a junction.
        for (std::uint32_t s = 0; s < segments.size(); ++s) {
            if (!used_[s]) {
                walk(segments[s].from, s, true);
            }
        }
    }

    [[nodiscard]] const std::vector<ChainEnds>& ends() const noexcept { return ends_; }

private:
    // Follows segments from `start` along `first` until a junction, or back to `start`.
    void walk(std::uint32_t start, std::uint32_t first, bool closed) {
        const auto& segments = tracer_.segments();
        const auto& points = tracer_.points();
        const Segment& lead = segments[first];
        Regions::Chain chain{.points = {points[start]},
                             .left = lead.from == start ? lead.left : lead.right,
                             .right = lead.from == start ? lead.right : lead.left,
                             .closed = closed};
        std::uint32_t node = start;
        std::uint32_t s = first;
        while (true) {
            used_[s] = true;
            const Segment& seg = segments[s];
            const bool forward = seg.from == node;
            WS_ASSERT((forward ? seg.left : seg.right) == chain.left,
                      "a border chain keeps one region on its left");
            node = forward ? seg.to : seg.from;
            if (node == start && closed) {
                break;
            }
            chain.points.push_back(points[node]);
            if (tracer_.is_junction(node)) {
                break;
            }
            const auto& at = incident_[node];
            WS_ASSERT(at.size() == 2, "a border point between junctions joins two pieces");
            s = at[0] == s ? at[1] : at[0];
        }
        ends_.push_back({.first = start, .last = node});
        out_.chains.push_back(std::move(chain));
    }

    const Tracer& tracer_;
    Regions& out_;
    std::vector<std::vector<std::uint32_t>> incident_;
    std::vector<bool> used_;
    std::vector<ChainEnds> ends_;
};

// The chain a region's outline takes on leaving a junction.
struct Leaving {
    std::uint32_t node = 0;
    RegionId region = 0;
    friend auto operator<=>(const Leaving&, const Leaving&) = default;
};

// Each region's outlines: its chains walked with it on the left, each leaving the junction the
// previous one reached.
void link_outlines(const std::vector<ChainEnds>& ends, Regions& out) {
    std::map<Leaving, Regions::Part> leaving;
    std::vector<std::vector<Regions::Part>> parts(out.regions.size());
    for (std::uint32_t c = 0; c < out.chains.size(); ++c) {
        const Regions::Chain& chain = out.chains[c];
        const Regions::Part forward{.chain = c, .reversed = false};
        const Regions::Part backward{.chain = c, .reversed = true};
        parts[chain.left].push_back(forward);
        parts[chain.right].push_back(backward);
        if (!chain.closed) {
            leaving.emplace(Leaving{.node = ends[c].first, .region = chain.left}, forward);
            leaving.emplace(Leaving{.node = ends[c].last, .region = chain.right}, backward);
        }
    }
    std::vector<bool> used(out.chains.size() * 2, false);
    const auto slot = [](const Regions::Part& p) {
        return (std::size_t{p.chain} * 2) + (p.reversed ? 1 : 0);
    };
    for (RegionId r = 0; r < out.regions.size(); ++r) {
        for (const Regions::Part& start : parts[r]) {
            if (used[slot(start)]) {
                continue;
            }
            Regions::Outline outline{.region = r, .parts = {}};
            Regions::Part part = start;
            while (!used[slot(part)]) {
                used[slot(part)] = true;
                outline.parts.push_back(part);
                if (out.chains[part.chain].closed) {
                    break;
                }
                const ChainEnds& e = ends[part.chain];
                const std::uint32_t reached = part.reversed ? e.first : e.last;
                const auto next = leaving.find(Leaving{.node = reached, .region = r});
                WS_ASSERT(next != leaving.end(), "every border junction continues each outline");
                part = next->second;
            }
            out.regions[r].outlines.push_back(static_cast<std::uint32_t>(out.outlines.size()));
            out.outlines.push_back(std::move(outline));
        }
    }
}

} // namespace

Regions regions(const Grid& grid, std::span<const std::uint32_t> labels,
                std::span<const double> margins) {
    WS_ASSERT(labels.size() == grid.cell_count(), "one label per cell");
    WS_ASSERT(margins.size() == grid.cell_count(), "one margin per cell");
    Regions out;
    label_regions(grid, labels, out);
    Tracer tracer{grid, margins, out};
    tracer.trace();
    Chainer chainer{tracer, out};
    chainer.chain();
    link_outlines(chainer.ends(), out);
    return out;
}

std::vector<Vec3> outline_points(const Regions& regions, const Regions::Outline& outline) {
    std::vector<Vec3> out;
    for (const Regions::Part& part : outline.parts) {
        const auto& points = regions.chains[part.chain].points;
        // The last point of an open chain is the next chain's first.
        const std::size_t count =
            regions.chains[part.chain].closed ? points.size() : points.size() - 1;
        for (std::size_t i = 0; i < count; ++i) {
            out.push_back(part.reversed ? points[points.size() - 1 - i] : points[i]);
        }
    }
    return out;
}

} // namespace ws::geodesic
