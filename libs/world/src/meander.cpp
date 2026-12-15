#include <ws/world/meander.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/noise/simplex.hpp>

#include <algorithm>
#include <cstddef>
#include <numbers>

namespace ws::world {

namespace {

// Ferguson's disturbed periodic model: the channel's heading is random noise through a damped
// oscillator tuned to the meander wavelength. Light damping keeps bend trains recognisable; any
// more and they dissolve into wiggles.
constexpr double damping = 0.2;
// The heading is smoothed above this many times the meander wavenumber, so the channel curves
// smoothly, and wanders below this fraction of it are taken out, so it stays near its axis.
constexpr double smoothest = 2.0;
constexpr double slowest = 0.3;
// Bends the heading runs before the channel starts, so it starts in stride.
constexpr int warmup_bends = 8;
// Bends over which the impulse response is summed to normalise it: long past its decay.
constexpr int response_bends = 128;
// Kinoshita's skewing and flattening of each bend, the skew varying in strength along the river.
constexpr double skewing = 1.0 / 32.0;
constexpr double flattening = 1.0 / 192.0;
constexpr double skew_bends = 6.0;
// How much the river meanders varies along it, from nearly straight reaches to strongly winding
// ones, as fractions of the stations' angle, over this many bends.
constexpr double calmest = 0.15;
constexpr double wildest = 1.25;
constexpr double vigour_bends = 8.0;
// Wavelengths from the axis at which the channel is steered back toward it.
constexpr double steering_wavelengths = 2.0;
// How far past its typical bend the channel's widest bends stray.
constexpr double reach_bends = 2.0;
constexpr double half_root2 = std::numbers::sqrt2 / 2.0;

double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - (2.0 * t));
}

// Bessel's J0: how far down its axis a sine-generated curve turning up to `angle` runs for each
// metre of its length.
double sine_progress(double angle) {
    const double q = 0.25 * angle * angle;
    double term = 1.0;
    double sum = 1.0;
    for (int k = 1; k < 16; ++k) {
        term *= -q / static_cast<double>(k * k);
        sum += term;
    }
    return sum;
}

// The same for a heading varying as a normal variable whose spread is that of a sine turning up
// to `angle`: the mean cosine of the heading.
double progress(double angle) {
    return dmath::exp(-0.25 * angle * angle);
}

// Noise through the oscillator, smoothed, its slow wander taken out.
class HeadingFilter {
public:
    explicit HeadingFilter(int steps_per_bend) {
        const double step = dmath::two_pi / steps_per_bend;
        const double decay = dmath::exp(-damping * step);
        b1_ = 2.0 * decay * dmath::cos(step * dmath::sqrt(1.0 - (damping * damping)));
        b2_ = -decay * decay;
        smooth_ = dmath::exp(-smoothest * step);
        slow_ = dmath::exp(-slowest * step);
    }

    double operator()(double noise) {
        const double u = (b1_ * u1_) + (b2_ * u2_) + noise;
        u2_ = u1_;
        u1_ = u;
        l1_ = (smooth_ * l1_) + ((1.0 - smooth_) * u);
        l2_ = (smooth_ * l2_) + ((1.0 - smooth_) * l1_);
        drift_ = (slow_ * drift_) + ((1.0 - slow_) * l2_);
        return l2_ - drift_;
    }

private:
    double b1_ = 0.0;
    double b2_ = 0.0;
    double smooth_ = 0.0;
    double slow_ = 0.0;
    double u1_ = 0.0;
    double u2_ = 0.0;
    double l1_ = 0.0;
    double l2_ = 0.0;
    double drift_ = 0.0;
};

// A smooth heading of unit spread, one value a step, a bend every `steps_per_bend`.
class Heading {
public:
    Heading(std::uint64_t seed, int steps_per_bend) : seed_(seed), filter_(steps_per_bend) {
        // Unit spread for unit noise: the filter's response to an impulse holds unit energy.
        HeadingFilter impulse = filter_;
        double energy = 0.0;
        for (int i = 0; i < response_bends * steps_per_bend; ++i) {
            const double v = impulse(i == 0 ? 1.0 : 0.0);
            energy += v * v;
        }
        gain_ = 1.0 / dmath::sqrt(energy);
    }

    double next() { return gain_ * filter_(normal()); }

private:
    // Box-Muller, from two hashed uniforms.
    double normal() {
        const double u = 1.0 - dmath::unit_double(dmath::hash(seed_, n_, 0));
        const double v = dmath::unit_double(dmath::hash(seed_, n_, 1));
        ++n_;
        return dmath::sqrt(-2.0 * dmath::log(u)) * dmath::cos(dmath::two_pi * v);
    }

    std::uint64_t seed_;
    std::uint64_t n_ = 0;
    HeadingFilter filter_;
    double gain_ = 1.0;
};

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
    return wavelength / sine_progress(angle) / dmath::two_pi * quarter;
}

double meander_reach(double wavelength, double angle) {
    return reach_bends *
           meander_amplitude(wavelength, std::min(max_meander_angle, wildest * angle));
}

std::vector<MeanderPoint> meander(std::span<const MeanderStation> stations, double length,
                                  std::uint64_t seed, int steps_per_bend) {
    std::vector<MeanderPoint> points{{.x = 0.0, .y = 0.0}};
    if (stations.empty() || !(length > 0.0) || steps_per_bend < 4) {
        points.push_back({.x = std::max(length, 0.0), .y = 0.0});
        return points;
    }
    Heading heading(dmath::hash(seed, 1), steps_per_bend);
    const std::uint64_t skew_seed = dmath::hash(seed, 2);
    const std::uint64_t vigour_seed = dmath::hash(seed, 3);
    const double step_angle = dmath::two_pi / steps_per_bend;
    for (int i = 0; i < warmup_bends * steps_per_bend; ++i) {
        (void)heading.next();
    }
    double previous = heading.next();

    double x = 0.0;
    double y = 0.0;
    // Bounds the walk however the stations are set: no stretch can take longer than the
    // channel's longest course at the largest angle.
    double shortest = stations.front().wavelength;
    for (const MeanderStation& s : stations) {
        shortest = std::min(shortest, s.wavelength);
    }
    const double most_steps =
        4.0 * steps_per_bend * (length / shortest + 1.0) / progress(max_meander_angle);
    std::size_t steps = 0;
    while (x < length && static_cast<double>(steps) < most_steps) {
        ++steps;
        const MeanderStation s = station_at(stations, x);
        const double bends = static_cast<double>(steps) / steps_per_bend;
        const double vigour =
            calmest + ((wildest - calmest) *
                       (0.5 + (0.5 * noise::simplex3(vigour_seed, bends / vigour_bends, 0, 0))));
        // Bends fade in from the source and out toward the end.
        const double fade = smoothstep(x / s.wavelength) * smoothstep((length - x) / s.wavelength);
        const double angle = std::min(max_meander_angle, s.angle * vigour) * fade;
        // The heading and its quarter-bend lead, each spread as a sine turning up to `angle`,
        // so Kinoshita's terms shape the bends as they would a sine-generated curve.
        const double u = heading.next();
        const double a = angle * half_root2 * u;
        const double b = angle * half_root2 * (u - previous) / step_angle;
        previous = u;
        const double skew = skewing * (1.0 + noise::simplex3(skew_seed, bends / skew_bends, 0, 0));
        const double turn = a + (skew * ((b * b * b) - (3.0 * a * a * b))) -
                            (flattening * ((3.0 * b * b * a) - (a * a * a))) -
                            dmath::atan(y / (steering_wavelengths * s.wavelength));
        // Along the channel a bend is longer than down the valley.
        const double ds = s.wavelength / progress(angle) / steps_per_bend;
        const dmath::SinCos t = dmath::sincos(turn);
        const double next_x = x + (ds * t.cos);
        const double next_y = y + (ds * t.sin);
        if (next_x >= length && next_x > x) {
            const double f = (length - x) / (next_x - x);
            y += f * (next_y - y);
            x = length;
        } else {
            x = next_x;
            y = next_y;
        }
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
