#include "state.hpp"

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/quat.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/noise/fractal.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ws::tectonics {

using dmath::Vec3;
using geodesic::CellId;

namespace {

// Two plates weld once the continental crust consumed between them reaches this share of the
// smaller plate's cells (at least a few cells, so a brush between them does not count).
constexpr double suture_share = 0.15;
constexpr std::uint32_t suture_min_cells = 20;
// Continents in collision resist each other: per cell of contact, each step closes this share of
// the gap between the pair's spins, so a long collision front stops them within a few Myr while
// a brief brush barely registers.
constexpr double drag_per_contact_cell = 0.004;
// A rift pushes the halves apart at this share of the fastest plate speed.
constexpr double rift_push_share = 0.5;
// Each half of a rift must keep at least this share of the planet's cells.
constexpr double rift_min_share = 0.01;

Vec3 spin(const PlateMotion& m) {
    return m.pole * m.speed_rad_per_myr;
}

void set_spin(PlateMotion& m, const Vec3& spin, double max_speed) {
    const double speed = dmath::length(spin);
    if (speed > 0.0) {
        m.pole = spin / speed;
    }
    m.speed_rad_per_myr = std::min(speed, max_speed);
}

std::vector<double> plate_areas(const detail::State& m) {
    std::vector<double> area(m.plates.size(), 0.0);
    for (CellId c = 0; c < m.grid.cell_count(); ++c) {
        area[m.owner[c]] += m.grid.area(c);
    }
    return area;
}

// Moves plate `gone`'s crust into plate `kept`'s frame and removes `gone`. Where both have crust
// the one that would stay on top stays.
void suture(detail::State& m, PlateId kept, PlateId gone, const std::vector<double>& area) {
    const geodesic::Grid& grid = m.grid;
    Plate& a = m.plates[kept];
    const Plate& b = m.plates[gone];
    const double total = area[kept] + area[gone];
    set_spin(a.motion, ((spin(a.motion) * area[kept]) + (spin(b.motion) * area[gone])) / total,
             m.max_speed);

    const dmath::Quat to_a = dmath::conjugate(a.motion.orientation);
    const auto into_a = [&](const Vec3& world) { return grid.nearest(dmath::rotate(to_a, world)); };
    // Crust hidden beneath the other plate was already overridden; the upper crust stays.
    const auto absorb = [&](CellId l, const Crust& crust) {
        if (!a.crust.has(l)) {
            a.crust.add(l, crust);
        } else if (!stays_on_top(a.crust.at(l), kept, crust, gone)) {
            a.crust.at(l) = crust;
        }
    };
    const auto cells = b.crust.cells();
    const auto crust = b.crust.all();
    for (std::size_t i = 0; i < cells.size(); ++i) {
        absorb(into_a(dmath::rotate(b.motion.orientation, grid.centre(cells[i]))), crust[i]);
    }
    // Every world cell that showed either plate shows the welded plate; where the resampling
    // left a hole the crust the cell showed fills it.
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        if (m.owner[c] != gone && m.owner[c] != kept) {
            continue;
        }
        const Crust shown = m.plates[m.owner[c]].crust.at(m.local[c]);
        const CellId l = into_a(grid.centre(c));
        if (!a.crust.has(l)) {
            a.crust.add(l, shown);
        }
        m.owner[c] = kept;
        m.local[c] = l;
    }
    m.plates.erase(m.plates.begin() + gone);
    for (PlateId& p : m.owner) {
        p = p > gone ? static_cast<PlateId>(p - 1) : p;
    }
    m.reset_collisions();
}

// Moves each colliding pair's spins towards their area-weighted mean, which it leaves unchanged.
void collision_drag(detail::State& m) {
    const std::size_t plates = m.plates.size();
    const std::vector<double> area = plate_areas(m);
    for (std::size_t a = 0; a < plates; ++a) {
        for (std::size_t b = a + 1; b < plates; ++b) {
            const std::uint32_t touching = m.contact.at((a * plates) + b);
            if (touching == 0 || area[a] + area[b] <= 0.0) {
                continue;
            }
            const double closed = std::min(1.0, drag_per_contact_cell * touching);
            PlateMotion& ma = m.plates[a].motion;
            PlateMotion& mb = m.plates[b].motion;
            const Vec3 sa = spin(ma);
            const Vec3 sb = spin(mb);
            const double total = area[a] + area[b];
            const Vec3 mean = ((sa * area[a]) + (sb * area[b])) / total;
            set_spin(ma, sa + ((mean - sa) * closed), m.max_speed);
            set_spin(mb, sb + ((mean - sb) * closed), m.max_speed);
        }
    }
    std::ranges::fill(m.contact, 0U);
}

bool try_suture(detail::State& m) {
    const std::size_t plates = m.plates.size();
    std::vector<std::size_t> cells(plates, 0);
    for (const PlateId p : m.owner) {
        ++cells[p];
    }
    for (std::size_t a = 0; a < plates; ++a) {
        for (std::size_t b = a + 1; b < plates; ++b) {
            const auto smaller = static_cast<double>(std::min(cells[a], cells[b]));
            const auto needed =
                std::max(suture_min_cells, static_cast<std::uint32_t>(suture_share * smaller));
            if (m.collisions.at((a * plates) + b) < needed) {
                continue;
            }
            const std::vector<double> area = plate_areas(m);
            const auto big = static_cast<PlateId>(area[a] >= area[b] ? a : b);
            const auto small = static_cast<PlateId>(big == a ? b : a);
            log::info(log_channel(), "tectonics {:.1f} Myr: plates {} and {} weld together", m.time,
                      big, small);
            suture(m, big, small, area);
            return true;
        }
    }
    return false;
}

// Splits the largest plate along an irregular line through its middle and pushes the halves
// apart; both halves keep the frame, so no crust is resampled.
void rift(detail::State& m) {
    const geodesic::Grid& grid = m.grid;
    if (m.plates.size() >= 2 * static_cast<std::size_t>(m.settings.plates)) {
        return;
    }
    const std::vector<double> area = plate_areas(m);
    const auto p = static_cast<PlateId>(std::ranges::max_element(area) - area.begin());
    Vec3 middle{};
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        if (m.owner[c] == p) {
            middle = middle + (grid.centre(c) * grid.area(c));
        }
    }
    middle = dmath::normalized(middle);
    const Vec3 r = random_direction(m.rifts);
    const Vec3 across = dmath::normalized(r - (middle * dmath::dot(r, middle)));
    const std::uint64_t warp_seed =
        dmath::hash(dmath::derive(m.settings.seed, "tectonics.rift"), m.steps);
    const noise::Fractal warp{.octaves = 3, .frequency = 2.0, .lacunarity = 2.0, .gain = 0.5};
    const auto far_side = [&](const Vec3& w) {
        return dmath::dot(w, across) + (0.15 * noise::fbm(warp_seed, warp, w.x, w.y, w.z)) > 0.0;
    };

    Plate& source = m.plates[p];
    std::vector<CellId> moving;
    for (const CellId l : source.crust.cells()) {
        if (far_side(dmath::rotate(source.motion.orientation, grid.centre(l)))) {
            moving.push_back(l);
        }
    }
    std::ranges::sort(moving);
    const auto least =
        static_cast<std::size_t>(rift_min_share * static_cast<double>(grid.cell_count()));
    if (moving.size() < least || source.crust.size() - moving.size() < least) {
        return;
    }
    Plate split{.motion = source.motion, .crust = PlateCrust(grid.cell_count())};
    for (const CellId l : moving) {
        split.crust.add(l, source.crust.at(l));
        source.crust.remove(l);
    }
    const Vec3 push = dmath::cross(middle, across) * (rift_push_share * m.max_speed);
    set_spin(split.motion, spin(source.motion) + push, m.max_speed);
    set_spin(source.motion, spin(source.motion) - push, m.max_speed);
    const auto q = static_cast<PlateId>(m.plates.size());
    m.plates.push_back(std::move(split));
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        if (m.owner[c] == p && !m.plates[p].crust.has(m.local[c])) {
            m.owner[c] = q;
        }
    }
    m.reset_collisions();
    log::info(log_channel(), "tectonics {:.1f} Myr: plate {} rifts, new plate {}", m.time, p, q);
}

} // namespace

void reorganize_plates(detail::State& m) {
    collision_drag(m);
    while (try_suture(m)) {
    }
    if (m.time >= m.next_rift) {
        rift(m);
        // Fewer, larger plates break up sooner: the wait scales with the square of the plate
        // count against the configured count, which holds the count near it.
        const double ratio =
            static_cast<double>(m.plates.size()) / static_cast<double>(m.settings.plates);
        m.next_rift =
            m.time + (m.settings.rift_interval_myr * ratio * ratio * m.rifts.uniform(0.5, 1.5));
    }
}

} // namespace ws::tectonics
