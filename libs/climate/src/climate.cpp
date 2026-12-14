#include <ws/climate/climate.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace ws::climate {

namespace {

using dmath::Vec3;

constexpr double solar_constant = 1361.0;
constexpr int months = 12;
constexpr double degrees = 180.0 / std::numbers::pi;

// Budyko's energy balance: outgoing radiation A + B T, heat carried poleward C (T - global mean).
constexpr double albedo = 0.3;
constexpr double emission_a = 210.0;
constexpr double emission_b = 1.9;
constexpr double transport_c = 2.0;
constexpr double global_mean_c =
    (((solar_constant / 4.0) * (1.0 - albedo)) - emission_a) / emission_b;

constexpr double lapse_c_per_km = 6.5;
// How far each month's temperature follows that month's sunlight: barely over the sea, more the
// farther inland the air has come.
constexpr double sea_response = 0.1;
constexpr double coast_response = 0.15;
constexpr double inland_response = 0.45;
constexpr double continental_km = 1'000.0;

// Moisture the wind carries in off the sea fades over this much land, and with every kilometre
// the air climbs over it. Air carried over high ground sinks back only slowly, so it climbs
// again only where the ground rises above where it already is: hills in the lee of a range
// cost it nothing more.
constexpr double moisture_land_km = 2'000.0;
constexpr double moisture_climb_km = 2.0;
constexpr double sink_km_per_km = 0.003;
constexpr double farthest_trace_km = 4'000.0;

// Rain where air rises at the equator; sinking air gets a quarter of that.
constexpr double wettest_mm = 2'400.0;
constexpr double warm_rain_c = 27.0;
// Warmer air holds and drops more water.
constexpr double rain_per_degree = 0.03;
constexpr double warmest_rain = 1.5;
constexpr double driest_share = 0.25;
// Rising ground wrings out more rain: slope in km per km at which it doubles, and the most.
constexpr double doubling_slope = 0.005;
constexpr double most_uplift = 2.0;

double equilibrium_c(double sunlight) noexcept {
    return ((sunlight * (1.0 - albedo)) + (transport_c * global_mean_c) - emission_a) /
           (emission_b + transport_c);
}

double interpolate(const geodesic::Location& at, std::span<const double> values) {
    double sum = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        sum += at.weights.at(i) * values[at.cells.at(i)];
    }
    return sum;
}

struct Air {
    // Where each cell's air was one step earlier.
    std::vector<geodesic::Location> upwind;
    double step_km = 0.0;
};

Air trace_upwind(const geodesic::Grid& grid, const Settings& settings) {
    const double step =
        dmath::sqrt(4.0 * std::numbers::pi / static_cast<double>(grid.cell_count()));
    Air air{.upwind = {}, .step_km = step * canonical_radius_km};
    air.upwind.reserve(grid.cell_count());
    const dmath::SinCos turn = dmath::sincos(step);
    for (geodesic::CellId c = 0; c < grid.cell_count(); ++c) {
        const Vec3& p = grid.centre(c);
        const Vec3 back = dmath::normalized((p * turn.cos) - (wind(settings, p) * turn.sin));
        air.upwind.push_back(grid.locate(back));
    }
    return air;
}

// Moisture left in the air reaching each cell, the land it crossed to get there, and how far it
// climbed on the last step: carried along the wind as far as it matters.
struct Transport {
    std::vector<double> moisture;
    std::vector<double> land_km;
    std::vector<double> climb_km;
};

Transport transport(const Air& air, std::span<const double> height_km) {
    const std::size_t n = height_km.size();
    std::vector<double> ground(n);
    for (std::size_t c = 0; c < n; ++c) {
        ground[c] = std::max(height_km[c], 0.0);
    }
    Transport t{.moisture = std::vector<double>(n),
                .land_km = std::vector<double>(n),
                .climb_km = std::vector<double>(n)};
    // How high the air over each cell is.
    std::vector<double> aloft = ground;
    const double far_moisture = dmath::exp(-farthest_trace_km / moisture_land_km);
    const double fade = dmath::exp(-air.step_km / moisture_land_km);
    const double sink = sink_km_per_km * air.step_km;
    for (std::size_t c = 0; c < n; ++c) {
        const bool sea = height_km[c] < 0.0;
        t.moisture[c] = sea ? 1.0 : far_moisture;
        t.land_km[c] = sea ? 0.0 : farthest_trace_km;
    }
    const auto steps = static_cast<int>(dmath::floor(farthest_trace_km / air.step_km)) + 1;
    std::vector<double> next_moisture(n);
    std::vector<double> next_land(n);
    std::vector<double> next_aloft(n);
    for (int s = 0; s < steps; ++s) {
        for (std::size_t c = 0; c < n; ++c) {
            if (height_km[c] < 0.0) {
                next_moisture[c] = 1.0;
                next_land[c] = 0.0;
                next_aloft[c] = 0.0;
                t.climb_km[c] = 0.0;
                continue;
            }
            const geodesic::Location& up = air.upwind[c];
            const double arriving = std::max(interpolate(up, aloft) - sink, 0.0);
            t.climb_km[c] = std::max(ground[c] - arriving, 0.0);
            next_aloft[c] = std::max(ground[c], arriving);
            next_moisture[c] =
                interpolate(up, t.moisture) * fade * dmath::exp(-t.climb_km[c] / moisture_climb_km);
            next_land[c] = std::min(interpolate(up, t.land_km) + air.step_km, farthest_trace_km);
        }
        std::swap(t.moisture, next_moisture);
        std::swap(t.land_km, next_land);
        std::swap(aloft, next_aloft);
    }
    return t;
}

} // namespace

double insolation(double sin_latitude, double declination) noexcept {
    const double cos_latitude = dmath::sqrt(std::max(1.0 - (sin_latitude * sin_latitude), 0.0));
    const dmath::SinCos d = dmath::sincos(declination);
    const double across = cos_latitude * d.cos;
    const double along = sin_latitude * d.sin;
    // Half the day's arc of the sun: none in polar night, all of it in polar day.
    double half_day = 0.0;
    if (across <= 1e-12) {
        half_day = along > 0.0 ? std::numbers::pi : 0.0;
    } else {
        half_day = dmath::acos(std::clamp(-along / across, -1.0, 1.0));
    }
    const double q = (solar_constant / std::numbers::pi) *
                     ((half_day * along) + (across * dmath::sin(half_day)));
    return std::max(q, 0.0);
}

Vec3 wind(const Settings& settings, const Vec3& direction) noexcept {
    const int cells = circulation_cells(settings);
    const double latitude = dmath::asin(std::clamp(direction.z, -1.0, 1.0)) * degrees;
    const double band = 90.0 / cells;
    const double from_equator = std::abs(latitude);
    const int k = std::min(static_cast<int>(dmath::floor(from_equator / band)), cells - 1);
    const double across = (from_equator - (k * band)) / band;
    const double strength = dmath::sin(std::numbers::pi * std::clamp(across, 0.0, 1.0));
    // Even belts blow from the east toward the equator, odd ones from the west toward the pole.
    const bool even = k % 2 == 0;
    const double eastward =
        (even ? -1.0 : 1.0) * (0.25 + strength) * (settings.retrograde ? -1.0 : 1.0);
    const double poleward = (even ? -0.5 : 0.5) * strength;
    const double northward = latitude >= 0.0 ? poleward : -poleward;
    Vec3 east = dmath::cross(Vec3{.z = 1.0}, direction);
    east = dmath::length(east) > 1e-12 ? dmath::normalized(east) : Vec3{.x = 1.0};
    const Vec3 north = dmath::cross(direction, east);
    return dmath::normalized((east * eastward) + (north * northward));
}

std::vector<Climate> simulate(const geodesic::Grid& grid, std::span<const double> height_km,
                              const Settings& settings) {
    WS_ASSERT(height_km.size() == grid.cell_count(), "one height per cell");
    const double tilt = settings.axial_tilt_deg / degrees;
    std::array<double, months> declination{};
    for (int m = 0; m < months; ++m) {
        const double season = 2.0 * std::numbers::pi * (m + 0.5) / months;
        declination.at(static_cast<std::size_t>(m)) =
            dmath::asin(dmath::sin(tilt) * dmath::sin(season));
    }
    const Air air = trace_upwind(grid, settings);
    const Transport t = transport(air, height_km);
    // Rising and sinking air alternate every band: rain where it rises.
    const double rain_period = 180.0 / circulation_cells(settings);

    std::vector<Climate> out(grid.cell_count());
    for (geodesic::CellId c = 0; c < grid.cell_count(); ++c) {
        const double z = grid.centre(c).z;
        const double latitude = dmath::asin(std::clamp(z, -1.0, 1.0)) * degrees;
        const bool sea = height_km[c] < 0.0;
        std::array<double, months> sunlight{};
        double mean_sunlight = 0.0;
        for (std::size_t m = 0; m < months; ++m) {
            sunlight.at(m) = insolation(z, declination.at(m));
            mean_sunlight += sunlight.at(m) / months;
        }
        const double inland = 1.0 - dmath::exp(-t.land_km[c] / continental_km);
        const double response = sea ? sea_response : coast_response + (inland_response * inland);
        const double mean = equilibrium_c(mean_sunlight);
        const double cooling = sea ? 0.0 : lapse_c_per_km * height_km[c];
        std::array<double, months> temperature{};
        double rain = 0.0;
        for (std::size_t m = 0; m < months; ++m) {
            const double tm = mean + (response * (equilibrium_c(sunlight.at(m)) - mean)) - cooling +
                              settings.temperature_offset_c;
            temperature.at(m) = tm;
            // The rain belts follow the sun north and south through the year.
            const double shifted = latitude - (0.5 * declination.at(m) * degrees);
            const double rising =
                0.5 + (0.5 * dmath::cos(2.0 * std::numbers::pi * shifted / rain_period));
            const double warmth =
                std::min(dmath::exp(rain_per_degree * (tm - warm_rain_c)), warmest_rain);
            rain += wettest_mm * (driest_share + ((1.0 - driest_share) * rising)) * warmth / months;
        }
        const double slope = t.climb_km[c] / air.step_km;
        const double uplift = 1.0 + std::min(slope / doubling_slope, most_uplift);
        std::ranges::sort(temperature);
        out[c] = Climate{.mean_c = mean - cooling + settings.temperature_offset_c,
                         .warmest_c = temperature.back(),
                         .coldest_c = temperature.front(),
                         .fourth_warmest_c = temperature.at(months - 4),
                         .precipitation_mm = rain * t.moisture[c] * uplift};
    }
    return out;
}

} // namespace ws::climate
