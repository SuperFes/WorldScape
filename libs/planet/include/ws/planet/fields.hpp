#pragma once

#include <ws/core/result.hpp>
#include <ws/tectonics/crust.hpp>
#include <ws/tectonics/simulation.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ws::planet {

// What the planet-scale simulations leave for terrain generation: one value per cell of a
// geodesic grid, in the simulations' Earth-like units (km, Myr), before any scaling to the
// planet. Values are single precision whether just made or loaded, so generation reads the same
// numbers either way.
struct PlanetFields {
    int grid_frequency = 0;
    // What produced the fields (tectonics::fingerprint of its settings); a different fingerprint
    // for the planet's settings means the fields are stale.
    std::uint64_t source = 0;
    std::vector<float> elevation_km;
    std::vector<float> crust_thickness_km;
    // Since the crust formed, or since a collision last thickened it.
    std::vector<float> crust_age_myr;
    std::vector<tectonics::CrustType> crust_type;
    std::vector<tectonics::PlateId> plate;

    [[nodiscard]] std::size_t cell_count() const noexcept { return elevation_km.size(); }

    friend bool operator==(const PlanetFields&, const PlanetFields&) = default;
};

// InvalidArgument unless the grid frequency is one a geodesic grid can have, every field holds
// one value per cell of that grid, values are finite, thicknesses positive and ages not negative.
[[nodiscard]] Status validate(const PlanetFields& fields);

// The world view of a simulation that has run exactly its configured duration; InvalidArgument
// otherwise, since the fields would not be the planet its settings describe.
[[nodiscard]] Result<PlanetFields> from_simulation(const tectonics::Simulation& sim);

} // namespace ws::planet
