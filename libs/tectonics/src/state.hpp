#pragma once

// Simulation state shared by creation and stepping; not part of the library's interface.

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/geodesic/grid.hpp>
#include <ws/tectonics/simulation.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace ws::tectonics {

inline constexpr std::uint32_t no_slot = std::numeric_limits<std::uint32_t>::max();
inline constexpr PlateId no_plate = std::numeric_limits<PlateId>::max();
inline constexpr double deg_to_rad = dmath::pi / 180.0;

[[nodiscard]] log::ChannelId log_channel();

// One plate's crust, indexed by cell of the plate's own copy of the grid. Records are stored
// densely; removing one moves the last record into its place.
class PlateCrust {
public:
    explicit PlateCrust(std::size_t cells) : slot_(cells, no_slot) {}

    [[nodiscard]] bool has(geodesic::CellId local) const { return slot_.at(local) != no_slot; }
    [[nodiscard]] const Crust& at(geodesic::CellId local) const {
        return crust_.at(slot_.at(local));
    }
    [[nodiscard]] Crust& at(geodesic::CellId local) { return crust_.at(slot_.at(local)); }
    [[nodiscard]] std::size_t size() const noexcept { return crust_.size(); }
    [[nodiscard]] std::span<Crust> all() noexcept { return crust_; }
    [[nodiscard]] std::span<const Crust> all() const noexcept { return crust_; }
    // The local cell of each record, in the same order as all().
    [[nodiscard]] std::span<const geodesic::CellId> cells() const noexcept { return cells_; }

    void add(geodesic::CellId local, const Crust& crust) {
        WS_ASSERT(!has(local), "plate already has crust at this cell");
        slot_.at(local) = static_cast<std::uint32_t>(crust_.size());
        crust_.push_back(crust);
        cells_.push_back(local);
    }

    void remove(geodesic::CellId local) {
        WS_ASSERT(has(local), "plate has no crust at this cell");
        const std::uint32_t index = slot_.at(local);
        const std::size_t last = crust_.size() - 1;
        if (index != last) {
            crust_.at(index) = crust_.at(last);
            cells_.at(index) = cells_.at(last);
            slot_.at(cells_.at(index)) = index;
        }
        crust_.pop_back();
        cells_.pop_back();
        slot_.at(local) = no_slot;
    }

private:
    std::vector<std::uint32_t> slot_;
    std::vector<Crust> crust_;
    std::vector<geodesic::CellId> cells_;
};

struct Plate {
    PlateMotion motion;
    PlateCrust crust;
};

struct detail::State {
    Settings settings;
    geodesic::Grid grid;
    double max_speed = 0.0;
    double time_step = 0.0;
    std::uint64_t total_steps = 0;
    double time = 0.0;
    std::uint64_t steps = 0;
    std::vector<Plate> plates;
    // World view: the plate showing at each cell and the cell of its own grid it shows there.
    std::vector<PlateId> owner;
    std::vector<geodesic::CellId> local;
    // Continental crust consumed between each pair of plates since the plates last changed,
    // as cell counts in a plates x plates table.
    std::vector<std::uint32_t> collisions;
    // The same, for the current step only: the length of each pair's continental contact.
    std::vector<std::uint32_t> contact;
    dmath::Rng rifts{0};
    double next_rift = 0.0;

    void reset_collisions() {
        collisions.assign(plates.size() * plates.size(), 0);
        contact.assign(plates.size() * plates.size(), 0);
    }

    State(const Settings& s, geodesic::Grid g) : settings(s), grid(std::move(g)) {}
};

// Which crust stays on top where two overlap (see step.cpp).
[[nodiscard]] bool stays_on_top(const Crust& a, PlateId pa, const Crust& b, PlateId pb);

[[nodiscard]] dmath::Vec3 random_direction(dmath::Rng& rng);

// Sutures plates locked in continental collision and rifts large plates apart, at the end of a
// step, keeping the world view valid.
void reorganize_plates(detail::State& m);

// Erosion and gravitational spreading for one time step, applied to the crust the world view
// shows: hidden crust lies under another plate and is neither exposed nor free to spread.
void reshape_surface(detail::State& m, std::span<const PlateId> owner,
                     std::span<const geodesic::CellId> local);

} // namespace ws::tectonics
