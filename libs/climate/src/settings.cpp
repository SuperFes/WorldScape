#include <ws/climate/settings.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <format>
#include <string_view>

namespace ws::climate {

namespace {

Status out_of_range(std::string_view name, double value, std::string_view range) {
    return make_error(ErrorCode::InvalidArgument,
                      std::format("climate.{} = {} is outside {}", name, value, range));
}

// False for NaN, so a NaN setting is refused too.
bool in_closed(double v, double lo, double hi) noexcept {
    return lo <= v && v <= hi;
}

constexpr int most_cells = 8;

} // namespace

Status validate(const Settings& s) {
    if (s.cells < 12 || s.cells > 10'000'000) {
        return out_of_range("cells", static_cast<double>(s.cells), "[12, 10000000]");
    }
    if (!in_closed(s.axial_tilt_deg, 0.0, 90.0)) {
        return out_of_range("axial_tilt_deg", s.axial_tilt_deg, "[0, 90]");
    }
    if (!in_closed(s.rotation_period_h, 1.0, 1'000'000.0)) {
        return out_of_range("rotation_period_h", s.rotation_period_h, "[1, 1000000]");
    }
    if (!in_closed(s.temperature_offset_c, -60.0, 60.0)) {
        return out_of_range("temperature_offset_c", s.temperature_offset_c, "[-60, 60]");
    }
    return {};
}

int circulation_cells(const Settings& s) {
    // Cells narrow roughly with the square root of the rotation rate.
    const double cells = 3.0 * dmath::sqrt(24.0 / s.rotation_period_h);
    return std::clamp(static_cast<int>(dmath::floor(cells + 0.5)), 1, most_cells);
}

} // namespace ws::climate
