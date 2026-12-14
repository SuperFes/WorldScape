#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/quat.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/grid.hpp>
#include <ws/tectonics/crust.hpp>
#include <ws/tectonics/settings.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>

namespace ws::tectonics {

using PlateId = std::uint16_t;

namespace detail {
struct State;
} // namespace detail

// A rigid plate turning about its Euler pole.
struct PlateMotion {
    // Plate frame to world frame.
    dmath::Quat orientation;
    // Unit axis in the world frame; the plate turns counter-clockwise about it.
    dmath::Vec3 pole;
    double speed_rad_per_myr = 0.0;
};

struct Summary {
    double time_myr = 0.0;
    std::uint64_t steps = 0;
    std::size_t plates = 0;
    // Share of the surface's area.
    double continental_fraction = 0.0;
    double lowest_km = 0.0;
    double highest_km = 0.0;
};

// Plate tectonics on a geodesic grid. Each plate keeps its crust in its own frame, on a copy of
// the grid that turns with it, so motion never resamples crust; the world view samples every
// plate at each world cell. Deterministic: the same settings give the same planet everywhere.
class Simulation {
public:
    [[nodiscard]] static Result<Simulation> create(const Settings& settings);

    Simulation(Simulation&&) noexcept;
    Simulation& operator=(Simulation&&) noexcept;
    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;
    ~Simulation();

    [[nodiscard]] const Settings& settings() const noexcept;
    [[nodiscard]] const geodesic::Grid& grid() const noexcept;
    [[nodiscard]] double time_myr() const noexcept;
    // Chosen so no plate moves more than half the closest cell spacing per step, and a whole
    // number of steps spans the configured duration.
    [[nodiscard]] double time_step_myr() const noexcept;
    [[nodiscard]] std::uint64_t steps_taken() const noexcept;
    [[nodiscard]] std::uint64_t total_steps() const noexcept;
    [[nodiscard]] bool finished() const noexcept;

    // Advances one time step; also allowed past the configured duration.
    void step();
    // Steps until the configured duration, logging progress.
    void run();

    [[nodiscard]] std::size_t plate_count() const noexcept;
    [[nodiscard]] const PlateMotion& motion(PlateId plate) const;

    // The world view: which plate shows at a cell, and its crust there.
    [[nodiscard]] PlateId owner(geodesic::CellId cell) const;
    [[nodiscard]] const Crust& crust(geodesic::CellId cell) const;
    [[nodiscard]] double elevation_km(geodesic::CellId cell) const;
    // Whether the cell lies in a seam where jagged plate outlines slide past each other: its
    // plate has no crust there, so it shows the crust next door.
    [[nodiscard]] bool in_seam(geodesic::CellId cell) const;

    [[nodiscard]] Summary summary() const;

private:
    explicit Simulation(std::unique_ptr<detail::State> state);

    std::unique_ptr<detail::State> impl_;
};

} // namespace ws::tectonics
