#include <ws/planet/fields.hpp>

#include <ws/geodesic/grid.hpp>
#include <ws/tectonics/settings.hpp>

#include <cmath>
#include <format>
#include <utility>

namespace ws::planet {

namespace {

Status invalid(std::string message) {
    return make_error(ErrorCode::InvalidArgument, std::move(message));
}

} // namespace

Status validate(const PlanetFields& f) {
    if (f.grid_frequency < 1 || f.grid_frequency > geodesic::Grid::max_frequency) {
        return invalid(std::format("planet fields: grid frequency {} is outside [1, {}]",
                                   f.grid_frequency, geodesic::Grid::max_frequency));
    }
    const auto frequency = static_cast<std::size_t>(f.grid_frequency);
    const std::size_t cells = (10 * frequency * frequency) + 2;
    if (f.elevation_km.size() != cells || f.crust_thickness_km.size() != cells ||
        f.crust_age_myr.size() != cells || f.crust_type.size() != cells ||
        f.plate.size() != cells) {
        return invalid(std::format(
            "planet fields: a frequency {} grid has {} cells, fields hold {}/{}/{}/{}/{}",
            f.grid_frequency, cells, f.elevation_km.size(), f.crust_thickness_km.size(),
            f.crust_age_myr.size(), f.crust_type.size(), f.plate.size()));
    }
    for (std::size_t c = 0; c < cells; ++c) {
        const bool finite = std::isfinite(f.elevation_km[c]) &&
                            std::isfinite(f.crust_thickness_km[c]) &&
                            std::isfinite(f.crust_age_myr[c]);
        const bool physical = f.crust_thickness_km[c] > 0.0F && f.crust_age_myr[c] >= 0.0F;
        const bool known_type = f.crust_type[c] == tectonics::CrustType::Oceanic ||
                                f.crust_type[c] == tectonics::CrustType::Continental;
        if (!finite || !physical || !known_type) {
            return invalid(std::format("planet fields: cell {} holds impossible values", c));
        }
    }
    return {};
}

Result<PlanetFields> from_simulation(const tectonics::Simulation& sim) {
    if (sim.steps_taken() != sim.total_steps()) {
        return std::unexpected{
            make_error(ErrorCode::InvalidArgument,
                       std::format("planet fields: the simulation is at step {} of {}",
                                   sim.steps_taken(), sim.total_steps()))};
    }
    const geodesic::Grid& grid = sim.grid();
    const std::size_t cells = grid.cell_count();
    PlanetFields f;
    f.grid_frequency = grid.frequency();
    f.source = tectonics::fingerprint(sim.settings());
    f.elevation_km.reserve(cells);
    f.crust_thickness_km.reserve(cells);
    f.crust_age_myr.reserve(cells);
    f.crust_type.reserve(cells);
    f.plate.reserve(cells);
    for (geodesic::CellId c = 0; c < cells; ++c) {
        const tectonics::Crust& crust = sim.crust(c);
        f.elevation_km.push_back(static_cast<float>(sim.elevation_km(c)));
        f.crust_thickness_km.push_back(static_cast<float>(crust.thickness_km));
        f.crust_age_myr.push_back(static_cast<float>(crust.age_myr));
        f.crust_type.push_back(crust.type);
        f.plate.push_back(sim.owner(c));
    }
    return f;
}

} // namespace ws::planet
