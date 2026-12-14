#pragma once

#include <cstdint>

namespace ws::tectonics {

enum class CrustType : std::uint8_t { Oceanic, Continental };

struct Crust {
    CrustType type = CrustType::Oceanic;
    double thickness_km = 7.0;
    // Time since this crust formed (oceanic) or was last reworked (continental).
    double age_myr = 0.0;

    friend constexpr bool operator==(const Crust&, const Crust&) noexcept = default;
};

inline constexpr double oceanic_thickness_km = 7.0;
inline constexpr double continental_thickness_km = 35.0;

// Surface elevation above sea level, in km, from Airy isostasy: crust floats on the mantle, so
// each extra km of thickness raises the surface by (mantle - crust) / mantle density, about 1/6.
// Oceanic crust also subsides as it cools with age (Parsons and Sclater: 2.5 km at the ridge,
// deepening with the square root of age).
[[nodiscard]] double elevation_km(const Crust& crust) noexcept;

} // namespace ws::tectonics
