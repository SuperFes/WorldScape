#include <ws/tectonics/crust.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>

namespace ws::tectonics {
namespace {

constexpr double isostatic_rise = (3.3 - 2.75) / 3.3;
// Continental crust of this thickness sits at sea level.
constexpr double continental_sea_level_thickness_km = 31.0;
constexpr double ridge_depth_km = 2.5;
constexpr double subsidence_km_per_sqrt_myr = 0.35;
// Old ocean floor stops deepening once it has cooled through (Earth's floor flattens near here).
constexpr double flattening_age_myr = 100.0;

} // namespace

double elevation_km(const Crust& crust) noexcept {
    if (crust.type == CrustType::Continental) {
        return (crust.thickness_km - continental_sea_level_thickness_km) * isostatic_rise;
    }
    const double age = std::clamp(crust.age_myr, 0.0, flattening_age_myr);
    const double depth = ridge_depth_km + (subsidence_km_per_sqrt_myr * dmath::sqrt(age));
    return -depth + ((crust.thickness_km - oceanic_thickness_km) * isostatic_rise);
}

} // namespace ws::tectonics
