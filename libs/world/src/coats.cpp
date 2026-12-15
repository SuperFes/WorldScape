#include <ws/world/coats.hpp>

#include "octaves.hpp"

#include <ws/core/assert.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/geodesic/contours.hpp>
#include <ws/geodesic/regions.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/world/materials.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <numbers>
#include <optional>
#include <vector>

namespace ws::world {

namespace {

using geodesic::RegionId;
using geodesic::Regions;

// Borders are smoothed along their length over this many cells, taking out the zigzag between
// cells while keeping every bend the climate resolves.
constexpr double smoothing_cells = 0.6;
// Smoothed borders simplify to within this share of a cell, close enough that curves stay
// curves, halving while an outline crosses itself; past the last halving they keep every point
// of the border as traced.
constexpr double tolerance_cells = 1.0 / 16.0;
constexpr int tolerance_halvings = 4;
constexpr int unsimplified = tolerance_halvings + 1;
// How far a border frays into the region painted before it.
constexpr double fray_cells = 0.5;
constexpr std::uint32_t unreached = 0xFFFF'FFFFU;

// Steps from the largest region through neighbouring ones.
std::vector<std::uint32_t> distances(const Regions& r, RegionId root) {
    std::vector<std::vector<RegionId>> next(r.regions.size());
    for (const Regions::Chain& c : r.chains) {
        next[c.left].push_back(c.right);
        next[c.right].push_back(c.left);
    }
    for (auto& n : next) {
        std::ranges::sort(n);
        const auto repeated = std::ranges::unique(n);
        n.erase(repeated.begin(), repeated.end());
    }
    std::vector<std::uint32_t> dist(r.regions.size(), unreached);
    std::deque<RegionId> pending{root};
    dist[root] = 0;
    while (!pending.empty()) {
        const RegionId at = pending.front();
        pending.pop_front();
        for (const RegionId n : next[at]) {
            if (dist[n] == unreached) {
                dist[n] = dist[at] + 1;
                pending.push_back(n);
            }
        }
    }
    return dist;
}

// The outline of a region facing the largest: the one it shares with a region nearer to it.
std::uint32_t outward_outline(const Regions& r, RegionId region,
                              const std::vector<std::uint32_t>& dist) {
    for (const std::uint32_t o : r.regions[region].outlines) {
        for (const Regions::Part& part : r.outlines[o].parts) {
            const Regions::Chain& chain = r.chains[part.chain];
            const RegionId other = part.reversed ? chain.left : chain.right;
            if (dist[other] < dist[region]) {
                return o;
            }
        }
    }
    WS_ASSERT(false, "every region but the largest borders one nearer to it");
    return 0;
}

// A chain smoothed along its length; a chain between two junctions keeps its ends on them.
std::vector<dmath::Vec3> smoothed(const Regions::Chain& chain, double cell) {
    const double sigma = smoothing_cells * cell;
    if (!chain.closed) {
        return geodesic::smoothed_path(chain.points, sigma);
    }
    geodesic::Contour loop;
    loop.reserve(chain.points.size());
    for (const dmath::Vec3& p : chain.points) {
        loop.push_back({.direction = p});
    }
    std::vector<dmath::Vec3> out;
    out.reserve(loop.size());
    for (const geodesic::ContourPoint& p : geodesic::smoothed(loop, sigma)) {
        out.push_back(p.direction);
    }
    return out;
}

// A chain's points kept at a number of halvings of the tolerance.
std::vector<dmath::Vec3> simplified(const Regions::Chain& chain, int halvings, double cell) {
    if (halvings >= unsimplified) {
        return chain.points;
    }
    double tolerance = tolerance_cells * cell;
    for (int h = 0; h < halvings; ++h) {
        tolerance *= 0.5;
    }
    std::vector<dmath::Vec3> path = smoothed(chain, cell);
    if (chain.closed) {
        path.push_back(chain.points.front());
    }
    std::vector<std::size_t> kept = geodesic::simplify_path(path, tolerance);
    if (chain.closed) {
        kept.pop_back();
        if (kept.size() < 3) {
            return chain.points;
        }
    }
    std::vector<dmath::Vec3> out;
    out.reserve(kept.size());
    for (const std::size_t i : kept) {
        out.push_back(path[i]);
    }
    return out;
}

// Outlines drawn as loops, from chains each simplified once for both regions along it.
class Outliner {
public:
    Outliner(const Regions& r, double cell, double fray_m)
        : regions_(r), cell_(cell), fray_m_(fray_m), halvings_(r.chains.size(), 0),
          points_(r.chains.size()) {}

    // Loops for the outlines, simplifying the chains of any that cross themselves less until none
    // do or their chains keep every point; those that still cross are left empty.
    std::vector<std::shared_ptr<const model::SurfaceLoop>>
    draw(const std::vector<std::uint32_t>& outlines) {
        for (std::size_t c = 0; c < points_.size(); ++c) {
            points_[c] = simplified(regions_.chains[c], 0, cell_);
        }
        std::vector<std::shared_ptr<const model::SurfaceLoop>> loops(outlines.size());
        std::vector<bool> current(outlines.size(), false);
        // Every round refines at least one chain, and chains refine a bounded number of times.
        while (true) {
            std::vector<std::uint32_t> refined;
            for (std::size_t i = 0; i < outlines.size(); ++i) {
                if (current[i]) {
                    continue;
                }
                loops[i] = loop(regions_.outlines[outlines[i]]);
                current[i] = true;
                if (loops[i] != nullptr) {
                    continue;
                }
                for (const Regions::Part& p : regions_.outlines[outlines[i]].parts) {
                    if (halvings_[p.chain] < unsimplified) {
                        ++halvings_[p.chain];
                        points_[p.chain] =
                            simplified(regions_.chains[p.chain], halvings_[p.chain], cell_);
                        refined.push_back(p.chain);
                    }
                }
            }
            if (refined.empty()) {
                break;
            }
            // A chain refined for one outline changes its neighbour's too.
            std::ranges::sort(refined);
            for (std::size_t i = 0; i < outlines.size(); ++i) {
                for (const Regions::Part& p : regions_.outlines[outlines[i]].parts) {
                    current[i] = current[i] && !std::ranges::binary_search(refined, p.chain);
                }
            }
        }
        return loops;
    }

private:
    [[nodiscard]] std::shared_ptr<const model::SurfaceLoop>
    loop(const Regions::Outline& outline) const {
        std::vector<model::SurfaceLoop::Vertex> vertices;
        for (const Regions::Part& part : outline.parts) {
            const auto& pts = points_[part.chain];
            const std::size_t count =
                regions_.chains[part.chain].closed ? pts.size() : pts.size() - 1;
            for (std::size_t i = 0; i < count; ++i) {
                const dmath::Vec3& p = part.reversed ? pts[pts.size() - 1 - i] : pts[i];
                vertices.push_back({.direction = p, .width = fray_m_});
            }
        }
        auto made = model::SurfaceLoop::create(std::move(vertices));
        if (!made) {
            return nullptr;
        }
        return std::make_shared<const model::SurfaceLoop>(std::move(*made));
    }

    const Regions& regions_;
    double cell_;
    double fray_m_;
    std::vector<int> halvings_;
    std::vector<std::vector<dmath::Vec3>> points_;
};

} // namespace

Coats biome_coats(const geodesic::Grid& grid, std::span<const climate::Classified> cells,
                  const CoatSettings& settings) {
    WS_ASSERT(cells.size() == grid.cell_count(), "one biome per cell");
    std::vector<std::uint32_t> labels(cells.size());
    std::vector<double> margins(cells.size());
    for (std::size_t c = 0; c < cells.size(); ++c) {
        labels[c] = static_cast<std::uint32_t>(cells[c].biome);
        margins[c] = cells[c].margin;
    }
    const Regions r = geodesic::regions(grid, labels, margins);

    RegionId root = 0;
    for (RegionId id = 1; id < r.regions.size(); ++id) {
        if (r.regions[id].cells > r.regions[root].cells) {
            root = id;
        }
    }
    const std::vector<std::uint32_t> dist = distances(r, root);
    std::vector<RegionId> order;
    for (RegionId id = 0; id < r.regions.size(); ++id) {
        if (id != root) {
            order.push_back(id);
        }
    }
    std::ranges::sort(order, [&](RegionId a, RegionId b) {
        return dist[a] != dist[b] ? dist[a] < dist[b] : a < b;
    });
    std::vector<std::uint32_t> outlines;
    outlines.reserve(order.size());
    for (const RegionId id : order) {
        outlines.push_back(outward_outline(r, id, dist));
    }

    const double cell =
        dmath::sqrt(4.0 * std::numbers::pi / static_cast<double>(grid.cell_count()));
    const double fray_m = fray_cells * cell * settings.radius_m;
    Outliner outliner{r, cell, fray_m};
    const auto loops = outliner.draw(outlines);

    const std::uint64_t seed = dmath::derive(settings.seed, "world.coats");
    const int octaves = detail::octaves_to_leaf(fray_m, settings.leaf_size_m);
    const auto coat = [&](RegionId id, std::shared_ptr<const model::SurfaceLoop> loop) {
        return model::SurfacePaint{
            .loop = std::move(loop),
            .material = surface_material(static_cast<climate::Biome>(r.regions[id].label)),
            .depth = settings.depth_m,
            .reference_radius = settings.radius_m,
            .band = settings.band_m,
            .seed = dmath::hash(seed, id),
            .wavelength = fray_m,
            .octaves = octaves};
    };
    Coats out;
    out.regions = r.regions.size();
    out.paints.push_back(coat(root, nullptr));
    for (std::size_t i = 0; i < order.size(); ++i) {
        if (loops[i] == nullptr) {
            ++out.dropped;
            continue;
        }
        out.vertices += loops[i]->vertices().size();
        out.paints.push_back(coat(order[i], loops[i]));
    }
    return out;
}

} // namespace ws::world
