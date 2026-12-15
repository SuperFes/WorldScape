#include <ws/world/meander.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/noise/simplex.hpp>

#include <algorithm>
#include <cstddef>

namespace ws::world {

namespace {

// How much a bend's wavelength and angle vary from the next, as fractions of them.
constexpr double wavelength_variation = 0.25;
constexpr double angle_variation = 0.25;
// Kinoshita's skewing and flattening of each bend, the skew varying in strength and direction
// along the river.
constexpr double skewing = 1.0 / 32.0;
constexpr double flattening = 1.0 / 192.0;
// Bends over which the variation changes.
constexpr double variation_bends = 2.0;
constexpr double skew_bends = 6.0;
// Wavelengths from the axis at which the channel is steered back toward it, keeping the drift
// varying bends leave from building up.
constexpr double steering_wavelengths = 2.0;

double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - (2.0 * t));
}

// Bessel's J0: how far down its axis a sine-generated curve turning up to `angle` runs for each
// metre of its length.
double progress(double angle) {
    const double q = 0.25 * angle * angle;
    double term = 1.0;
    double sum = 1.0;
    for (int k = 1; k < 16; ++k) {
        term *= -q / static_cast<double>(k * k);
        sum += term;
    }
    return sum;
}

MeanderStation station_at(std::span<const MeanderStation> stations, double x) {
    if (x <= stations.front().x) {
        return stations.front();
    }
    if (x >= stations.back().x) {
        return stations.back();
    }
    const auto after = std::ranges::upper_bound(stations, x, {}, &MeanderStation::x);
    const MeanderStation& b = *after;
    const MeanderStation& a = *(after - 1);
    const double t = (x - a.x) / (b.x - a.x);
    const auto mix = [t](double from, double to) { return from + (t * (to - from)); };
    return {.x = x,
            .wavelength = mix(a.wavelength, b.wavelength),
            .angle = mix(a.angle, b.angle),
            .limit = mix(a.limit, b.limit)};
}

// Pulls y smoothly inside the limit, leaving it nearly unchanged well within it.
double within(double y, double limit) {
    if (!(limit > 0.0)) {
        return 0.0;
    }
    const double u = y / limit;
    const double u2 = u * u;
    return y / dmath::sqrt(dmath::sqrt(1.0 + (u2 * u2)));
}

} // namespace

double meander_amplitude(double wavelength, double angle) {
    angle = std::clamp(angle, 0.0, max_meander_angle);
    // Quarter of a bend from crossing the axis to its apex: the integral of sin(angle cos t)
    // over t from 0 to pi/2, by Simpson's rule.
    constexpr int n = 32;
    const double h = dmath::half_pi / n;
    double sum = 0.0;
    for (int i = 0; i <= n; ++i) {
        double weight = (i % 2 == 1) ? 4.0 : 2.0;
        if (i == 0 || i == n) {
            weight = 1.0;
        }
        sum += weight * dmath::sin(angle * dmath::cos(h * i));
    }
    const double quarter = sum * h / 3.0;
    return wavelength / progress(angle) / dmath::two_pi * quarter;
}

double meander_reach(double wavelength, double angle) {
    return meander_amplitude(wavelength * (1.0 + wavelength_variation),
                             angle * (1.0 + angle_variation));
}

std::vector<MeanderPoint> meander(std::span<const MeanderStation> stations, double length,
                                  std::uint64_t seed, int steps_per_bend) {
    std::vector<MeanderPoint> points{{.x = 0.0, .y = 0.0}};
    if (stations.empty() || !(length > 0.0) || steps_per_bend < 4) {
        points.push_back({.x = std::max(length, 0.0), .y = 0.0});
        return points;
    }
    const std::uint64_t wavelength_seed = dmath::hash(seed, 1);
    const std::uint64_t angle_seed = dmath::hash(seed, 2);
    const std::uint64_t skew_seed = dmath::hash(seed, 3);
    const double phase_start = dmath::two_pi * dmath::unit_double(dmath::hash(seed, 4));

    double x = 0.0;
    double y = 0.0;
    double phase = phase_start;
    // Bounds the walk however the stations are set: no stretch can take longer than the
    // channel's longest course at the largest angle.
    double shortest = stations.front().wavelength;
    for (const MeanderStation& s : stations) {
        shortest = std::min(shortest, s.wavelength);
    }
    shortest *= 1.0 - wavelength_variation;
    const double most_steps =
        4.0 * steps_per_bend * (length / shortest + 1.0) / progress(max_meander_angle);
    std::size_t steps = 0;
    while (x < length && static_cast<double>(steps) < most_steps) {
        ++steps;
        const MeanderStation s = station_at(stations, x);
        const double bends = (phase - phase_start) / dmath::two_pi;
        const double wavelength =
            s.wavelength *
            (1.0 + (wavelength_variation *
                    noise::simplex3(wavelength_seed, bends / variation_bends, 0, 0)));
        // Bends fade in from the source and out toward the end.
        const double fade = smoothstep(x / wavelength) * smoothstep((length - x) / wavelength);
        const double angle =
            std::min(max_meander_angle,
                     s.angle * fade *
                         (1.0 + (angle_variation *
                                 noise::simplex3(angle_seed, bends / variation_bends, 0, 0))));
        const double skew = skewing * noise::simplex3(skew_seed, bends / skew_bends, 0, 0) * 2.0;
        const double a3 = angle * angle * angle;
        const dmath::SinCos one = dmath::sincos(phase);
        const dmath::SinCos three = dmath::sincos(3.0 * phase);
        const double heading = (angle * one.sin) +
                               (a3 * ((skew * three.cos) - (flattening * three.sin))) -
                               dmath::atan(y / (steering_wavelengths * wavelength));
        // Along the channel a bend is longer than down the valley.
        const double bend = wavelength / progress(angle);
        const double ds = bend / steps_per_bend;
        const dmath::SinCos turn = dmath::sincos(heading);
        const double next_x = x + (ds * turn.cos);
        const double next_y = y + (ds * turn.sin);
        if (next_x >= length && next_x > x) {
            const double t = (length - x) / (next_x - x);
            y += t * (next_y - y);
            x = length;
        } else {
            x = next_x;
            y = next_y;
        }
        phase += dmath::two_pi * ds / bend;
        points.push_back({.x = x, .y = y});
    }
    if (x < length) {
        points.push_back({.x = length, .y = y});
    }

    // Whatever drift remains is taken out over the last stretch, so the channel ends on the axis,
    // and every point is held within the limit.
    const double drift = points.back().y;
    const double settle = std::min(length, 2.0 * station_at(stations, length).wavelength);
    for (MeanderPoint& p : points) {
        p.y -= drift * smoothstep((p.x - (length - settle)) / settle);
        p.y = within(p.y, station_at(stations, p.x).limit);
    }
    points.back().y = 0.0;
    return points;
}

} // namespace ws::world
