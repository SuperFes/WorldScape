#include <ws/tectonics/settings.hpp>

#include <ws/dmath/hash.hpp>

#include <bit>
#include <format>
#include <string_view>

namespace ws::tectonics {
namespace {

Status out_of_range(std::string_view name, double value, std::string_view range) {
    return make_error(ErrorCode::InvalidArgument,
                      std::format("tectonics.{} = {} is outside {}", name, value, range));
}

// False for NaN, so a NaN setting is refused too.
bool in_closed(double v, double lo, double hi) noexcept {
    return lo <= v && v <= hi;
}

} // namespace

Status validate(const Settings& s) {
    if (s.cells < 12 || s.cells > 10'000'000) {
        return out_of_range("cells", static_cast<double>(s.cells), "[12, 10000000]");
    }
    if (s.plates < 2 || s.plates > 64) {
        return out_of_range("plates", s.plates, "[2, 64]");
    }
    if (!in_closed(s.continental_fraction, 0.0, 1.0)) {
        return out_of_range("continental_fraction", s.continental_fraction, "[0, 1]");
    }
    if (!in_closed(s.duration_myr, 0.0, 10'000.0)) {
        return out_of_range("duration_myr", s.duration_myr, "[0, 10000]");
    }
    if (!in_closed(s.max_speed_deg_per_myr, 0.0, 10.0) || s.max_speed_deg_per_myr == 0.0) {
        return out_of_range("max_speed_deg_per_myr", s.max_speed_deg_per_myr, "(0, 10]");
    }
    if (!in_closed(s.rift_interval_myr, 1.0, 10'000.0)) {
        return out_of_range("rift_interval_myr", s.rift_interval_myr, "[1, 10000]");
    }
    return {};
}

std::uint64_t fingerprint(const Settings& s) noexcept {
    return dmath::hash(dmath::derive(s.seed, "tectonics.fingerprint"), model_version, s.cells,
                       s.plates, std::bit_cast<std::uint64_t>(s.continental_fraction),
                       std::bit_cast<std::uint64_t>(s.duration_myr),
                       std::bit_cast<std::uint64_t>(s.max_speed_deg_per_myr),
                       std::bit_cast<std::uint64_t>(s.rift_interval_myr));
}

} // namespace ws::tectonics
