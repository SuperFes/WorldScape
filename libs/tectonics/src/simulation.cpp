#include <ws/tectonics/simulation.hpp>

#include "state.hpp"

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/dmath/quat.hpp>
#include <ws/dmath/random.hpp>
#include <ws/noise/fractal.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

namespace ws::tectonics {

using dmath::Vec3;
using geodesic::CellId;

namespace {

double angle_between(const Vec3& a, const Vec3& b) {
    return dmath::acos(std::clamp(dmath::dot(a, b), -1.0, 1.0));
}

// The smallest angle between neighbouring cell centres, in radians.
double closest_spacing(const geodesic::Grid& grid) {
    double closest = dmath::pi;
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        for (const CellId n : grid.neighbours(c)) {
            closest = std::min(closest, angle_between(grid.centre(c), grid.centre(n)));
        }
    }
    return closest;
}

struct Seed {
    Vec3 centre;
    double reach = 1.0;
};

// Plates start as warped, weighted Voronoi regions: irregular outlines and a spread of sizes.
std::vector<PlateId> initial_plates(const Settings& s, const geodesic::Grid& grid,
                                    const std::vector<Seed>& seeds) {
    const std::uint64_t warp_seed = dmath::derive(s.seed, "tectonics.plates.warp");
    const noise::Fractal warp{.octaves = 4, .frequency = 1.5, .lacunarity = 2.0, .gain = 0.5};
    std::vector<PlateId> owner(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const Vec3& p = grid.centre(c);
        const Vec3 offset{.x = noise::fbm(dmath::hash(warp_seed, 0), warp, p.x, p.y, p.z),
                          .y = noise::fbm(dmath::hash(warp_seed, 1), warp, p.x, p.y, p.z),
                          .z = noise::fbm(dmath::hash(warp_seed, 2), warp, p.x, p.y, p.z)};
        const Vec3 w = dmath::normalized(p + (offset * 0.3));
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < seeds.size(); ++i) {
            const double cost = angle_between(w, seeds[i].centre) / seeds[i].reach;
            if (cost < best) {
                best = cost;
                owner[c] = static_cast<PlateId>(i);
            }
        }
    }
    return owner;
}

// Continental where a smooth noise field is highest, cut so the continental cells' area is the
// requested share of the sphere. Returns each cell's height above the cut, scaled to [0, 1] for
// continental cells and negative elsewhere.
std::vector<double> initial_continents(const Settings& s, const geodesic::Grid& grid) {
    const std::uint64_t seed = dmath::derive(s.seed, "tectonics.continents");
    const noise::Fractal shape{.octaves = 5, .frequency = 1.2, .lacunarity = 2.0, .gain = 0.5};
    std::vector<double> value(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const Vec3& p = grid.centre(c);
        value[c] = noise::fbm(seed, shape, p.x, p.y, p.z);
    }
    std::vector<CellId> order(grid.cell_count());
    std::ranges::iota(order, CellId{0});
    std::ranges::sort(order, [&](CellId a, CellId b) {
        return value[a] != value[b] ? value[a] > value[b] : a < b;
    });
    const double wanted = s.continental_fraction * 4.0 * dmath::pi;
    double area = 0.0;
    std::size_t count = 0;
    while (count < order.size() && area + (grid.area(order[count]) * 0.5) < wanted) {
        area += grid.area(order[count]);
        ++count;
    }
    std::vector<double> height(grid.cell_count(), -1.0);
    if (count == 0) {
        return height;
    }
    const double top = value[order.front()];
    const double cut = count < order.size() ? value[order[count]] : value[order.back()] - 1.0;
    for (std::size_t i = 0; i < count; ++i) {
        const CellId c = order[i];
        height[c] = top > cut ? (value[c] - cut) / (top - cut) : 1.0;
    }
    return height;
}

} // namespace

Vec3 random_direction(dmath::Rng& rng) {
    const double z = rng.uniform(-1.0, 1.0);
    const double phi = rng.uniform(0.0, dmath::two_pi);
    const double r = dmath::sqrt(1.0 - (z * z));
    const dmath::SinCos sc = dmath::sincos(phi);
    return {.x = r * sc.cos, .y = r * sc.sin, .z = z};
}

log::ChannelId log_channel() {
    static const log::ChannelId id = log::channel("tectonics");
    return id;
}

Result<Simulation> Simulation::create(const Settings& s) {
    if (auto valid = validate(s); !valid) {
        return std::unexpected(valid.error());
    }
    auto grid = geodesic::Grid::create(geodesic::Grid::frequency_for_cells(s.cells));
    if (!grid) {
        return std::unexpected(grid.error());
    }
    auto impl = std::make_unique<detail::State>(s, *std::move(grid));
    const geodesic::Grid& g = impl->grid;
    const std::size_t cells = g.cell_count();
    const double max_speed = s.max_speed_deg_per_myr * deg_to_rad;

    impl->max_speed = max_speed;
    // The largest step that keeps every plate under half a cell per step, shortened so a whole
    // number of steps spans the duration exactly.
    const double longest_step = (0.5 * closest_spacing(g)) / max_speed;
    impl->total_steps = static_cast<std::uint64_t>(std::ceil(s.duration_myr / longest_step));
    impl->time_step = impl->total_steps > 0
                          ? s.duration_myr / static_cast<double>(impl->total_steps)
                          : longest_step;

    dmath::Rng rng(dmath::derive(s.seed, "tectonics.plates"));
    std::vector<Seed> seeds;
    std::vector<PlateMotion> motions;
    for (int i = 0; i < s.plates; ++i) {
        const Vec3 centre = random_direction(rng);
        const double reach = rng.uniform(0.6, 1.5);
        const Vec3 pole = random_direction(rng);
        const double speed = max_speed * rng.uniform(0.3, 1.0);
        seeds.push_back(Seed{.centre = centre, .reach = reach});
        motions.push_back(PlateMotion{.orientation = {}, .pole = pole, .speed_rad_per_myr = speed});
    }
    // The fastest plate sets the time step, so it moves at exactly the maximum.
    const auto fastest = std::ranges::max_element(
        motions, {}, [](const PlateMotion& m) { return m.speed_rad_per_myr; });
    fastest->speed_rad_per_myr = max_speed;

    const std::vector<PlateId> region = initial_plates(s, g, seeds);
    // A plate whose region came out empty is dropped and the rest renumbered in order.
    std::vector<std::size_t> cells_in(seeds.size(), 0);
    for (const PlateId p : region) {
        ++cells_in[p];
    }
    std::vector<PlateId> renumber(seeds.size(), 0);
    for (std::size_t i = 0; i < seeds.size(); ++i) {
        if (cells_in[i] > 0) {
            renumber[i] = static_cast<PlateId>(impl->plates.size());
            impl->plates.push_back(Plate{.motion = motions[i], .crust = PlateCrust(cells)});
        }
    }

    const std::vector<double> continent = initial_continents(s, g);
    const std::uint64_t age_seed = dmath::derive(s.seed, "tectonics.ocean_age");
    const noise::Fractal age_shape{.octaves = 3, .frequency = 2.0, .lacunarity = 2.0, .gain = 0.5};
    impl->owner.resize(cells);
    impl->local.resize(cells);
    for (CellId c = 0; c < cells; ++c) {
        const PlateId p = renumber[region[c]];
        Crust crust;
        if (continent[c] >= 0.0) {
            crust = Crust{.type = CrustType::Continental,
                          .thickness_km = continental_thickness_km + (8.0 * continent[c]),
                          .age_myr = 1000.0};
        } else {
            const Vec3& pos = g.centre(c);
            const double n = noise::fbm(age_seed, age_shape, pos.x, pos.y, pos.z);
            crust = Crust{.type = CrustType::Oceanic,
                          .thickness_km = oceanic_thickness_km,
                          .age_myr = std::clamp(70.0 + (60.0 * n), 5.0, 180.0)};
        }
        impl->plates[p].crust.add(c, crust);
        impl->owner[c] = p;
        impl->local[c] = c;
    }

    impl->reset_collisions();
    impl->rifts = dmath::Rng(dmath::derive(s.seed, "tectonics.rifts"));
    impl->next_rift = s.rift_interval_myr * impl->rifts.uniform(0.5, 1.5);

    log::info(log_channel(), "planet tectonics: {} cells, {} plates, {} steps of {:.3f} Myr", cells,
              impl->plates.size(), impl->total_steps, impl->time_step);
    return Simulation(std::move(impl));
}

Simulation::Simulation(std::unique_ptr<detail::State> state) : impl_(std::move(state)) {}
Simulation::Simulation(Simulation&&) noexcept = default;
Simulation& Simulation::operator=(Simulation&&) noexcept = default;
Simulation::~Simulation() = default;

const Settings& Simulation::settings() const noexcept {
    return impl_->settings;
}
const geodesic::Grid& Simulation::grid() const noexcept {
    return impl_->grid;
}
double Simulation::time_myr() const noexcept {
    return impl_->time;
}
double Simulation::time_step_myr() const noexcept {
    return impl_->time_step;
}
std::uint64_t Simulation::steps_taken() const noexcept {
    return impl_->steps;
}
std::uint64_t Simulation::total_steps() const noexcept {
    return impl_->total_steps;
}
bool Simulation::finished() const noexcept {
    return impl_->steps >= impl_->total_steps;
}
std::size_t Simulation::plate_count() const noexcept {
    return impl_->plates.size();
}

const PlateMotion& Simulation::motion(PlateId plate) const {
    WS_ASSERT(plate < impl_->plates.size(), "plate id out of range");
    return impl_->plates[plate].motion;
}

PlateId Simulation::owner(CellId cell) const {
    WS_ASSERT(cell < impl_->owner.size(), "cell id out of range");
    return impl_->owner[cell];
}

const Crust& Simulation::crust(CellId cell) const {
    const PlateId p = owner(cell);
    return impl_->plates[p].crust.at(impl_->local[cell]);
}

double Simulation::elevation_km(CellId cell) const {
    return tectonics::elevation_km(crust(cell));
}

bool Simulation::in_seam(CellId cell) const {
    const Plate& plate = impl_->plates[owner(cell)];
    const Vec3 at =
        dmath::rotate(dmath::conjugate(plate.motion.orientation), impl_->grid.centre(cell));
    return !plate.crust.has(impl_->grid.nearest(at));
}

Summary Simulation::summary() const {
    Summary out{.time_myr = impl_->time,
                .steps = impl_->steps,
                .plates = impl_->plates.size(),
                .continental_fraction = 0.0,
                .lowest_km = std::numeric_limits<double>::infinity(),
                .highest_km = -std::numeric_limits<double>::infinity()};
    double continental_area = 0.0;
    for (CellId c = 0; c < impl_->grid.cell_count(); ++c) {
        if (crust(c).type == CrustType::Continental) {
            continental_area += impl_->grid.area(c);
        }
        const double e = elevation_km(c);
        out.lowest_km = std::min(out.lowest_km, e);
        out.highest_km = std::max(out.highest_km, e);
    }
    out.continental_fraction = continental_area / (4.0 * dmath::pi);
    return out;
}

} // namespace ws::tectonics
