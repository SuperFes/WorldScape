#include "state.hpp"

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/quat.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/tectonics/simulation.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::tectonics {

using dmath::Vec3;
using geodesic::CellId;

namespace {

// Plates moving apart or together slower than this share of the fastest plate's speed count as
// sliding past each other. Overlaps and gaps along such boundaries come from the grid's jagged
// cell outlines, not from real convergence or rifting.
constexpr double sliding_share = 0.15;

// Crust an arc gains per Myr above a slab sinking at the fastest plate speed; the Andes built
// tens of km of extra crust over a few tens of Myr.
constexpr double arc_growth_km_per_myr = 0.6;

// Continental crust stretched thinner than this breaks up and new ocean floor forms.
constexpr double stretched_minimum_km = 20.0;

struct Sample {
    PlateId plate = 0;
    CellId local = 0;
};

// A cell and its at most six neighbours can name at most seven plates.
template <typename T>
struct SmallList {
    std::array<T, 8> items{};
    std::size_t count = 0;

    void push(const T& item) {
        WS_ASSERT(count < items.size(), "small list capacity exceeded");
        items.at(count++) = item;
    }
    [[nodiscard]] std::span<const T> view() const { return std::span<const T>(items).first(count); }
};

Vec3 velocity(const PlateMotion& m, const Vec3& at) {
    return dmath::cross(m.pole, at) * m.speed_rad_per_myr;
}

// Unit direction at `c` pointing from where plate `from` shows towards where `to` shows, judged
// over two rings of neighbours (one ring follows the grid's zigzag cell outlines too closely);
// zero when neither shows nearby.
Vec3 boundary_normal(const geodesic::Grid& grid, std::span<const PlateId> owner, CellId c,
                     PlateId from, PlateId to) {
    const Vec3& centre = grid.centre(c);
    Vec3 sum{};
    const auto weigh = [&](CellId n) {
        if (owner[n] == to) {
            sum = sum + (grid.centre(n) - centre);
        } else if (owner[n] == from) {
            sum = sum - (grid.centre(n) - centre);
        }
    };
    // Second-ring cells are reached through several first-ring cells; counting them more than
    // once only adds weight towards the middle, which is harmless for a direction.
    for (const CellId n : grid.neighbours(c)) {
        weigh(n);
        for (const CellId m : grid.neighbours(n)) {
            if (m != c) {
                weigh(m);
            }
        }
    }
    return dmath::normalized(sum);
}

} // namespace

// Continental crust is too buoyant to subduct; of two oceanic crusts the older, colder and denser
// one sinks; of two continents the thicker one overrides. Remaining ties go to the lower plate id.
bool stays_on_top(const Crust& a, PlateId pa, const Crust& b, PlateId pb) {
    if (a.type != b.type) {
        return a.type == CrustType::Continental;
    }
    if (a.type == CrustType::Oceanic && a.age_myr != b.age_myr) {
        return a.age_myr < b.age_myr;
    }
    if (a.thickness_km != b.thickness_km) {
        return a.thickness_km > b.thickness_km;
    }
    return pa < pb;
}

namespace {

struct Overlap {
    CellId cell = 0;
    PlateId winner = 0;
    PlateId loser = 0;
    CellId loser_local = 0;
};

class Stepper {
public:
    explicit Stepper(detail::State& m)
        : m_(m), grid_(m.grid), owner_(grid_.cell_count(), no_plate), local_(grid_.cell_count(), 0),
          threshold_(sliding_share * m.max_speed) {}

    void run() {
        move_plates();
        sample_world();
        converge();
        release_lost_cells();
        fill_gaps();
        age_crust();
        reshape_surface(m_, owner_, local_);
        m_.owner = std::move(owner_);
        m_.local = std::move(local_);
        m_.time += m_.time_step;
        ++m_.steps;
        reorganize_plates(m_);
    }

private:
    void move_plates() {
        for (Plate& plate : m_.plates) {
            const PlateMotion& mo = plate.motion;
            plate.motion.orientation = dmath::normalized(
                dmath::axis_angle(mo.pole, mo.speed_rad_per_myr * m_.time_step) * mo.orientation);
        }
        to_local_.clear();
        for (const Plate& plate : m_.plates) {
            to_local_.push_back(dmath::conjugate(plate.motion.orientation));
        }
    }

    [[nodiscard]] CellId local_cell(PlateId plate, CellId world) const {
        return grid_.nearest(dmath::rotate(to_local_.at(plate), grid_.centre(world)));
    }

    // Every plate that could cover a cell this step showed at it or next to it last step: no
    // plate moves more than half a cell per step.
    void sample_world() {
        for (CellId c = 0; c < grid_.cell_count(); ++c) {
            SmallList<PlateId> nearby;
            const auto note = [&](PlateId p) {
                if (std::ranges::find(nearby.view(), p) == nearby.view().end()) {
                    nearby.push(p);
                }
            };
            note(m_.owner[c]);
            for (const CellId n : grid_.neighbours(c)) {
                note(m_.owner[n]);
            }
            std::ranges::sort(std::span<PlateId>(nearby.items).first(nearby.count));

            SmallList<Sample> found;
            for (const PlateId p : nearby.view()) {
                const CellId l = local_cell(p, c);
                if (m_.plates[p].crust.has(l)) {
                    found.push(Sample{.plate = p, .local = l});
                }
            }
            if (found.count == 0) {
                gaps_.push_back(c);
                continue;
            }
            const std::size_t top = choose_top(c, found);
            const Sample& winner = found.items.at(top);
            owner_[c] = winner.plate;
            local_[c] = winner.local;
            for (std::size_t i = 0; i < found.count; ++i) {
                if (i != top) {
                    const Sample& lost = found.items.at(i);
                    overlaps_.push_back(Overlap{.cell = c,
                                                .winner = winner.plate,
                                                .loser = lost.plate,
                                                .loser_local = lost.local});
                }
            }
        }
    }

    // Crust stays put unless something moves it: the plate that showed at `c` last step keeps it
    // while it still has crust there, unless another plate is advancing onto it and is buoyant
    // enough to ride over it. Between two continents neither rides over; the one already there
    // keeps the cell and the arriving crust is scraped onto it. Judging every cell by its own
    // crust instead flips ownership back and forth along boundaries that only slide, and the
    // plates end up interleaved. A cell the previous plate has left goes to the crust on top.
    [[nodiscard]] std::size_t choose_top(CellId c, const SmallList<Sample>& found) const {
        const PlateId before = m_.owner[c];
        const auto held =
            std::ranges::find_if(found.view(), [&](const Sample& s) { return s.plate == before; });
        std::size_t top = 0;
        if (held == found.view().end()) {
            for (std::size_t i = 1; i < found.count; ++i) {
                const Sample& a = found.items.at(i);
                const Sample& b = found.items.at(top);
                if (stays_on_top(crust_at(a), a.plate, crust_at(b), b.plate)) {
                    top = i;
                }
            }
            return top;
        }
        top = static_cast<std::size_t>(held - found.view().begin());
        const Sample incumbent = *held;
        for (std::size_t i = 0; i < found.count; ++i) {
            const Sample& a = found.items.at(i);
            const Sample& b = found.items.at(top);
            if (i != top && rides_over(c, a, incumbent) &&
                (b.plate == incumbent.plate ||
                 stays_on_top(crust_at(a), a.plate, crust_at(b), b.plate))) {
                top = i;
            }
        }
        return top;
    }

    // Whether `a` overrides `b` at `c`. Continental crust is too buoyant to stay beneath ocean
    // floor however it got there; younger ocean floor overrides older only where closing on it.
    [[nodiscard]] bool rides_over(CellId c, const Sample& a, const Sample& b) const {
        const Crust& upper = crust_at(a);
        const Crust& lower = crust_at(b);
        if (upper.type != lower.type) {
            return upper.type == CrustType::Continental;
        }
        if (upper.type == CrustType::Continental || !stays_on_top(upper, a.plate, lower, b.plate)) {
            return false;
        }
        const Vec3& at = grid_.centre(c);
        const Vec3 normal = boundary_normal(grid_, m_.owner, c, a.plate, b.plate);
        const double closing = dmath::dot(velocity(m_.plates[a.plate].motion, at) -
                                              velocity(m_.plates[b.plate].motion, at),
                                          normal);
        return closing > threshold_;
    }

    [[nodiscard]] const Crust& crust_at(const Sample& s) const {
        return m_.plates[s.plate].crust.at(s.local);
    }

    // Whether the plate shows at any neighbour of `c` in the world view being built.
    [[nodiscard]] bool beside(CellId c, PlateId plate) const {
        return std::ranges::any_of(grid_.neighbours(c),
                                   [&](CellId n) { return owner_[n] == plate; });
    }

    // Where the top plate is really advancing over the one beneath, the lower crust is consumed:
    // oceanic crust sinks into the mantle and feeds an arc on the upper plate; continental crust,
    // too light to sink, is scraped off onto the overriding continent and thickens it. Along
    // boundaries that only slide, the grid's zigzag outlines overlap by up to a cell, so crust
    // right at the edge stays hidden; crust buried deeper than that has been overridden all the
    // same and is consumed, or it would resurface later as holes.
    void converge() {
        for (const Overlap& o : overlaps_) {
            const Vec3& at = grid_.centre(o.cell);
            const Vec3 normal = boundary_normal(grid_, m_.owner, o.cell, o.winner, o.loser);
            const double closing = dmath::dot(velocity(m_.plates[o.winner].motion, at) -
                                                  velocity(m_.plates[o.loser].motion, at),
                                              normal);
            PlateCrust& lower = m_.plates[o.loser].crust;
            const bool converging = closing > threshold_;
            if (!lower.has(o.loser_local) || (!converging && beside(o.cell, o.loser))) {
                continue;
            }
            const Crust consumed = lower.at(o.loser_local);
            lower.remove(o.loser_local);
            PlateCrust& upper = m_.plates[o.winner].crust;
            if (!upper.has(local_[o.cell])) {
                continue;
            }
            Crust& top = upper.at(local_[o.cell]);
            if (consumed.type == CrustType::Continental) {
                top.thickness_km += consumed.thickness_km;
                top.age_myr = 0.0;
                const std::size_t plates = m_.plates.size();
                ++m_.collisions.at((std::size_t{o.winner} * plates) + o.loser);
                ++m_.collisions.at((std::size_t{o.loser} * plates) + o.winner);
                ++m_.contact.at((std::size_t{o.winner} * plates) + o.loser);
                ++m_.contact.at((std::size_t{o.loser} * plates) + o.winner);
            } else if (converging) {
                // Melt rising off the sinking slab builds a volcanic arc on the upper plate.
                top.thickness_km += arc_growth_km_per_myr * (closing / m_.max_speed) * m_.time_step;
            }
        }
    }

    // A cell whose crust was consumed above shows nothing now; it is resolved with the gaps.
    void release_lost_cells() {
        for (CellId c = 0; c < grid_.cell_count(); ++c) {
            if (owner_[c] != no_plate && !m_.plates[owner_[c]].crust.has(local_[c])) {
                owner_[c] = no_plate;
                gaps_.push_back(c);
            }
        }
        std::ranges::sort(gaps_);
    }

    // A gap goes to the plate whose crust shows most around it. Where crust of two plates
    // borders it and they are not moving apart, the gap is a seam where the grid's jagged cell
    // outlines slide past each other: the cell shows the crust next door and none is made, which
    // would otherwise add volume every step along every sliding boundary. Any other gap is open
    // ground, however slowly it opened: a continent next door stretches into it, or else new
    // ocean floor forms. Neighbours are judged by the crust found there this step, never by what
    // another gap borrowed, so seams stay a cell wide.
    void fill_gaps() {
        const Crust ridge{
            .type = CrustType::Oceanic, .thickness_km = oceanic_thickness_km, .age_myr = 0.0};
        const std::vector<PlateId> found = owner_;
        for (const CellId c : gaps_) {
            const auto [first, second] = leading_plates(found, c);
            const PlateId plate = first != no_plate ? first : m_.owner[c];
            const CellId l = local_cell(plate, c);
            PlateCrust& crust = m_.plates[plate].crust;
            owner_[c] = plate;
            local_[c] = l;
            if (crust.has(l)) {
                continue;
            }
            const auto next_door = std::ranges::find_if(
                grid_.neighbours(c), [&](CellId n) { return found[n] == plate; });
            if (next_door == grid_.neighbours(c).end()) {
                crust.add(l, ridge);
                continue;
            }
            if (second != no_plate && !opening(found, c, plate, second)) {
                local_[c] = local_[*next_door];
                continue;
            }
            // A continent pulled apart stretches before it breaks: the edge gives half its
            // crust to the opening, keeping its volume, until too thin to stay continental.
            Crust& edge = crust.at(local_[*next_door]);
            if (edge.type == CrustType::Continental &&
                edge.thickness_km * 0.5 >= stretched_minimum_km) {
                edge.thickness_km *= 0.5;
                crust.add(l, edge);
                continue;
            }
            crust.add(l, ridge);
        }
    }

    [[nodiscard]] std::array<PlateId, 2> leading_plates(std::span<const PlateId> found,
                                                        CellId c) const {
        SmallList<PlateId> plates;
        std::array<int, 8> counts{};
        for (const CellId n : grid_.neighbours(c)) {
            const PlateId p = found[n];
            if (p == no_plate) {
                continue;
            }
            const auto it = std::ranges::find(plates.view(), p);
            const auto index = static_cast<std::size_t>(it - plates.view().begin());
            if (it == plates.view().end()) {
                plates.push(p);
            }
            ++counts.at(index);
        }
        // Most common first, ties to the lower id.
        const auto better = [&](std::size_t a, std::size_t b) {
            if (counts.at(a) != counts.at(b)) {
                return counts.at(a) > counts.at(b);
            }
            return plates.items.at(a) < plates.items.at(b);
        };
        std::array<PlateId, 2> best{no_plate, no_plate};
        std::array<std::size_t, 2> index{};
        for (std::size_t i = 0; i < plates.count; ++i) {
            if (best[0] == no_plate || better(i, index[0])) {
                best[1] = best[0];
                index[1] = index[0];
                best[0] = plates.items.at(i);
                index[0] = i;
            } else if (best[1] == no_plate || better(i, index[1])) {
                best[1] = plates.items.at(i);
                index[1] = i;
            }
        }
        return best;
    }

    [[nodiscard]] bool opening(std::span<const PlateId> found, CellId c, PlateId plate,
                               PlateId other) const {
        const Vec3& at = grid_.centre(c);
        const Vec3 normal = boundary_normal(grid_, found, c, plate, other);
        const double rate = dmath::dot(
            velocity(m_.plates[other].motion, at) - velocity(m_.plates[plate].motion, at), normal);
        return rate > threshold_;
    }

    void age_crust() {
        for (Plate& plate : m_.plates) {
            for (Crust& crust : plate.crust.all()) {
                crust.age_myr += m_.time_step;
            }
        }
    }

    detail::State& m_;
    const geodesic::Grid& grid_;
    std::vector<PlateId> owner_;
    std::vector<CellId> local_;
    double threshold_;
    std::vector<dmath::Quat> to_local_;
    std::vector<CellId> gaps_;
    std::vector<Overlap> overlaps_;
};

} // namespace

void Simulation::step() {
    Stepper(*impl_).run();
}

void Simulation::run() {
    const std::uint64_t total = impl_->total_steps;
    std::uint64_t next_report = impl_->steps;
    while (!finished()) {
        if (impl_->steps >= next_report) {
            const Summary s = summary();
            log::info(log_channel(),
                      "tectonics {:.0f} Myr ({}/{} steps): {} plates, {:.1f}% continental, "
                      "relief {:.2f} to {:.2f} km",
                      s.time_myr, s.steps, total, s.plates, s.continental_fraction * 100.0,
                      s.lowest_km, s.highest_km);
            next_report += std::max<std::uint64_t>(total / 10, 1);
        }
        step();
    }
    const Summary s = summary();
    log::info(log_channel(),
              "tectonics done at {:.0f} Myr: {:.1f}% continental, relief {:.2f} to {:.2f} km",
              s.time_myr, s.continental_fraction * 100.0, s.lowest_km, s.highest_km);
}

} // namespace ws::tectonics
