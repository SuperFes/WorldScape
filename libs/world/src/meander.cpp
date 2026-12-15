#include <ws/world/meander.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/noise/simplex.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>
#include <numbers>
#include <optional>
#include <utility>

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
// Where a bend closes until its centrelines lie this many channel widths apart across its neck,
// the river cuts through, so long as the loop runs at least this many wavelengths around.
constexpr double neck_widths = 1.5;
constexpr double loop_wavelengths = 0.5;
// The cut runs smoothly into the channel this many widths either side of the neck.
constexpr double join_widths = 1.0;
// Courses the river ran before its present one whose loops the floodplain still shows.
constexpr int generations = 12;
// Younger channels wear away abandoned ones within this many widths of their centrelines, and
// what is left shorter than this many wavelengths is lost.
constexpr double scar_clearance_widths = 1.5;
constexpr double shortest_scar_wavelengths = 0.25;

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
            .limit = mix(a.limit, b.limit),
            .width = mix(a.width, b.width)};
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

namespace {

// One course of the channel, before it cuts off any bends.
std::vector<MeanderPoint> wander(std::span<const MeanderStation> stations, double length,
                                 std::uint64_t seed, int steps_per_bend) {
    std::vector<MeanderPoint> points{{.x = 0.0, .y = 0.0}};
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

double distance(const MeanderPoint& a, const MeanderPoint& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    return dmath::sqrt((dx * dx) + (dy * dy));
}

// Distance along a course to each of its points.
std::vector<double> arcs(std::span<const MeanderPoint> points) {
    std::vector<double> s(points.size(), 0.0);
    for (std::size_t i = 1; i < points.size(); ++i) {
        s[i] = s[i - 1] + distance(points[i - 1], points[i]);
    }
    return s;
}

// Points sorted into slabs across the axis, each `size` long, for finding those within `size`
// of one another.
class Slabs {
public:
    Slabs(double size, double length)
        : size_(size), slabs_(static_cast<std::size_t>(length / size) + 1) {}

    void add(const MeanderPoint& p, std::size_t index) {
        slabs_[slab(p.x)].push_back({.point = p, .index = index});
    }

    // Visits every point added within `size` of `p`, and some beyond.
    template <typename Visit> void near(const MeanderPoint& p, const Visit& visit) const {
        const std::size_t s = slab(p.x);
        const std::size_t last = std::min(s + 1, slabs_.size() - 1);
        for (std::size_t k = s == 0 ? 0 : s - 1; k <= last; ++k) {
            for (const Entry& e : slabs_[k]) {
                visit(e.point, e.index);
            }
        }
    }

private:
    struct Entry {
        MeanderPoint point;
        std::size_t index = 0;
    };

    [[nodiscard]] std::size_t slab(double x) const {
        const double k = std::clamp(x / size_, 0.0, static_cast<double>(slabs_.size() - 1));
        return static_cast<std::size_t>(k);
    }

    double size_;
    std::vector<std::vector<Entry>> slabs_;
};

// The direction a course runs at one of its points.
MeanderPoint heading(std::span<const MeanderPoint> points, std::size_t i) {
    const MeanderPoint& a = points[i == 0 ? 0 : i - 1];
    const MeanderPoint& b = points[std::min(i + 1, points.size() - 1)];
    const double d = distance(a, b);
    return {.x = (b.x - a.x) / d, .y = (b.y - a.y) / d};
}

using Span = std::pair<std::size_t, std::size_t>;

// Where a course closes on itself across the necks of its bends.
class Necks {
public:
    Necks(std::span<const MeanderPoint> course, std::span<const MeanderStation> stations,
          double length, double widest)
        : course_(course), s_(arcs(course)), slabs_(neck_widths * widest, length),
          neck_(course.size()), loop_(course.size()) {
        for (std::size_t i = 0; i < course.size(); ++i) {
            slabs_.add(course[i], i);
            const MeanderStation at = station_at(stations, course[i].x);
            neck_[i] = neck_widths * at.width;
            loop_[i] = loop_wavelengths * at.wavelength;
        }
    }

    // The neck the course cuts through first: the first down it, or a bend within its loop,
    // which closes before the loop does; across its narrowest. Nothing when none closes.
    [[nodiscard]] std::optional<Span> next() const {
        const std::size_t n = course_.size();
        if (n < 3) {
            return std::nullopt;
        }
        auto found = first(0, n - 1);
        if (!found) {
            return std::nullopt;
        }
        found = narrowest(*found, 0, n - 1);
        for (;;) {
            const auto [i, j] = *found;
            std::size_t lo = i;
            while (lo < j && s_[lo] - s_[i] <= 2.0 * neck_[i]) {
                ++lo;
            }
            std::size_t hi = j;
            while (hi > lo && s_[j] - s_[hi] <= 2.0 * neck_[i]) {
                --hi;
            }
            const auto inner = lo < hi ? first(lo, hi) : std::nullopt;
            if (!inner) {
                return found;
            }
            found = narrowest(*inner, lo, hi);
        }
    }

    // Distance along the course to each of its points.
    [[nodiscard]] std::span<const double> along() const noexcept { return s_; }

private:
    [[nodiscard]] bool closes(std::size_t i, std::size_t j) const {
        return j > i && s_[j] - s_[i] > loop_[i] && distance(course_[i], course_[j]) < neck_[i];
    }

    // The first neck between `lo` and `hi`, and the farthest the channel loops back to it.
    [[nodiscard]] std::optional<Span> first(std::size_t lo, std::size_t hi) const {
        for (std::size_t i = lo; i <= hi; ++i) {
            std::size_t j = 0;
            slabs_.near(course_[i], [&](const MeanderPoint&, std::size_t k) {
                if (k <= hi && closes(i, k)) {
                    j = std::max(j, k);
                }
            });
            if (j != 0) {
                return Span{i, j};
            }
        }
        return std::nullopt;
    }

    // Across the narrowest of a neck near where it was found, between `lo` and `hi`.
    [[nodiscard]] Span narrowest(Span found, std::size_t lo, std::size_t hi) const {
        const auto [i, j] = found;
        const double reach = 2.0 * neck_[i];
        Span best = found;
        double least = distance(course_[i], course_[j]);
        std::size_t p = i;
        while (p > lo && s_[i] - s_[p - 1] <= reach) {
            --p;
        }
        std::size_t last = j;
        while (last < hi && s_[last + 1] - s_[j] <= reach) {
            ++last;
        }
        for (; p < course_.size() && s_[p] - s_[i] <= reach; ++p) {
            for (std::size_t q = last; q > p && s_[j] - s_[q] <= reach; --q) {
                const double d = distance(course_[p], course_[q]);
                if (closes(p, q) && d < least) {
                    least = d;
                    best = {p, q};
                }
            }
        }
        return best;
    }

    std::span<const MeanderPoint> course_;
    std::vector<double> s_;
    Slabs slabs_;
    std::vector<double> neck_;
    std::vector<double> loop_;
};

// A cubic from `from` across to `to`, leaving and meeting the channel along it, held within the
// limit: the loop it cuts across lay within it, so it barely strays past.
std::vector<MeanderPoint> cut_across(std::span<const MeanderPoint> course,
                                     std::span<const double> s, std::size_t from, std::size_t to,
                                     std::span<const MeanderStation> stations) {
    const MeanderPoint p0 = course[from];
    const MeanderPoint p1 = course[to];
    const double chord = distance(p0, p1);
    const MeanderPoint t0 = heading(course, from);
    const MeanderPoint t1 = heading(course, to);
    const double spacing = s[from + 1] - s[from];
    const auto steps = static_cast<std::size_t>(std::ceil(1.5 * chord / spacing)) + 1;
    std::vector<MeanderPoint> cut;
    cut.reserve(steps + 1);
    cut.push_back(p0);
    for (std::size_t k = 1; k < steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double h00 = (2.0 * t3) - (3.0 * t2) + 1.0;
        const double h10 = (t3 - (2.0 * t2) + t) * chord;
        const double h01 = (3.0 * t2) - (2.0 * t3);
        const double h11 = (t3 - t2) * chord;
        const double x = (h00 * p0.x) + (h10 * t0.x) + (h01 * p1.x) + (h11 * t1.x);
        const double y = (h00 * p0.y) + (h10 * t0.y) + (h01 * p1.y) + (h11 * t1.y);
        const double limit = station_at(stations, x).limit;
        cut.push_back({.x = x, .y = std::clamp(y, -limit, limit)});
    }
    cut.push_back(p1);
    return cut;
}

// What is left of the loop from `a` to `b` once sediment plugs its ends where `cut` passes them,
// and fills its arms where they close past it until they part. Nothing when the plugs meet.
std::optional<std::vector<MeanderPoint>> plugged(std::span<const MeanderPoint> course,
                                                 std::size_t a, std::size_t b,
                                                 std::span<const MeanderPoint> cut,
                                                 std::span<const MeanderStation> stations) {
    const auto clearance = [&](const MeanderPoint& p) {
        return scar_clearance_widths * station_at(stations, p.x).width;
    };
    const auto near_cut = [&](const MeanderPoint& p) {
        return std::ranges::any_of(
            cut, [&](const MeanderPoint& q) { return distance(p, q) < clearance(p); });
    };
    std::size_t first = a;
    std::size_t last = b;
    while (first < last && near_cut(course[first])) {
        ++first;
    }
    while (last > first && near_cut(course[last])) {
        --last;
    }
    while (last > first + 1 && distance(course[first], course[last]) < clearance(course[first])) {
        ++first;
        --last;
    }
    if (first >= last) {
        return std::nullopt;
    }
    return std::vector<MeanderPoint>(course.begin() + static_cast<long>(first),
                                     course.begin() + static_cast<long>(last) + 1);
}

// Cuts through every neck where the course loops back on itself, the cut curving smoothly into
// the channel either side, and returns the loops it abandons.
std::vector<std::vector<MeanderPoint>> cut_off(std::vector<MeanderPoint>& course,
                                               std::span<const MeanderStation> stations,
                                               double length, double widest) {
    std::vector<std::vector<MeanderPoint>> loops;
    if (!(widest > 0.0)) {
        return loops;
    }
    for (;;) {
        const Necks necks(course, stations, length, widest);
        const auto neck = necks.next();
        if (!neck) {
            return loops;
        }
        const auto [a, b] = *neck;
        const std::span<const double> s = necks.along();
        const double join = join_widths * station_at(stations, course[a].x).width;
        std::size_t from = a;
        while (from > 0 && s[a] - s[from] < join) {
            --from;
        }
        std::size_t to = b;
        while (to + 1 < course.size() && s[to] - s[b] < join) {
            ++to;
        }
        const std::vector<MeanderPoint> cut = cut_across(course, s, from, to, stations);
        if (auto loop = plugged(course, a, b, cut, stations)) {
            loops.push_back(std::move(*loop));
        }
        std::vector<MeanderPoint> next(course.begin(), course.begin() + static_cast<long>(from));
        next.insert(next.end(), cut.begin(), cut.end() - 1);
        next.insert(next.end(), course.begin() + static_cast<long>(to), course.end());
        course = std::move(next);
    }
}

// What younger channels leave of older ones, youngest first: they wear away whatever passes near
// them, and pieces left too short to show are lost.
std::vector<Oxbow> worn(std::span<const Oxbow> oxbows, std::span<const MeanderPoint> course,
                        std::span<const MeanderStation> stations, double length, double widest) {
    std::vector<Oxbow> kept;
    if (oxbows.empty()) {
        return kept;
    }
    Slabs younger(scar_clearance_widths * widest, length);
    for (const MeanderPoint& p : course) {
        younger.add(p, 0);
    }
    const auto clear = [&](const MeanderPoint& p) {
        const double clearance = scar_clearance_widths * station_at(stations, p.x).width;
        bool far = true;
        younger.near(p, [&](const MeanderPoint& q, std::size_t) {
            far = far && distance(p, q) >= clearance;
        });
        return far;
    };
    for (const Oxbow& oxbow : oxbows) {
        std::vector<Oxbow> pieces{{.points = {}, .age = oxbow.age}};
        for (const MeanderPoint& p : oxbow.points) {
            if (clear(p)) {
                pieces.back().points.push_back(p);
            } else if (!pieces.back().points.empty()) {
                pieces.push_back({.points = {}, .age = oxbow.age});
            }
        }
        for (Oxbow& piece : pieces) {
            if (piece.points.size() < 2 ||
                arcs(piece.points).back() <
                    shortest_scar_wavelengths *
                        station_at(stations, piece.points.front().x).wavelength) {
                continue;
            }
            for (const MeanderPoint& p : piece.points) {
                younger.add(p, 0);
            }
            kept.push_back(std::move(piece));
        }
    }
    return kept;
}

} // namespace

Meanders meander(std::span<const MeanderStation> stations, double length, std::uint64_t seed,
                 int steps_per_bend) {
    Meanders out;
    if (stations.empty() || !(length > 0.0) || steps_per_bend < 4) {
        out.course = {{.x = 0.0, .y = 0.0}, {.x = std::max(length, 0.0), .y = 0.0}};
        return out;
    }
    double widest = 0.0;
    for (const MeanderStation& s : stations) {
        widest = std::max(widest, s.width);
    }
    // The present course and the loops it cut off, then those the courses before it cut off,
    // each generation older.
    std::vector<Oxbow> oxbows;
    const std::uint64_t age_seed = dmath::hash(seed, 4);
    for (int g = 0; g < generations; ++g) {
        const auto generation = static_cast<std::uint64_t>(g);
        std::vector<MeanderPoint> course = wander(
            stations, length, g == 0 ? seed : dmath::hash(seed, 5, generation), steps_per_bend);
        std::vector<std::vector<MeanderPoint>> loops = cut_off(course, stations, length, widest);
        for (std::size_t k = 0; k < loops.size(); ++k) {
            const double u = dmath::unit_double(dmath::hash(age_seed, generation, k));
            oxbows.push_back({.points = std::move(loops[k]),
                              .age = (static_cast<double>(g) + u) / generations});
        }
        if (g == 0) {
            out.course = std::move(course);
        }
    }
    std::ranges::stable_sort(oxbows, {}, &Oxbow::age);
    out.oxbows = worn(oxbows, out.course, stations, length, widest);
    return out;
}

} // namespace ws::world
