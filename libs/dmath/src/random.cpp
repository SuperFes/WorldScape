#include <ws/dmath/random.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>

#include <bit>
#include <cstdint>

namespace ws::dmath {

Rng::Rng(std::uint64_t seed) noexcept {
    std::uint64_t s = seed;
    for (auto& word : state_) {
        s += 0x9e3779b97f4a7c15ULL;
        word = mix64(s);
    }
}

std::uint64_t Rng::next() noexcept {
    const std::uint64_t result = std::rotl(state_[1] * 5U, 7) * 9U;
    const std::uint64_t t = state_[1] << 17U;
    state_[2] ^= state_[0];
    state_[3] ^= state_[1];
    state_[1] ^= state_[2];
    state_[0] ^= state_[3];
    state_[2] ^= t;
    state_[3] = std::rotl(state_[3], 45);
    return result;
}

double Rng::uniform() noexcept {
    return unit_double(next());
}

double Rng::uniform(double lo, double hi) noexcept {
    return lo + ((hi - lo) * uniform());
}

std::uint64_t Rng::below(std::uint64_t n) noexcept {
    // Reject the low values that would make some results one more likely than others.
    const std::uint64_t threshold = (0U - n) % n;
    for (;;) {
        const std::uint64_t r = next();
        if (r >= threshold) {
            return r % n;
        }
    }
}

std::int64_t Rng::between(std::int64_t lo, std::int64_t hi) noexcept {
    const std::uint64_t span = static_cast<std::uint64_t>(hi) - static_cast<std::uint64_t>(lo);
    const std::uint64_t offset = span == UINT64_MAX ? next() : below(span + 1U);
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(lo) + offset);
}

bool Rng::chance(double probability) noexcept {
    return uniform() < probability;
}

double Rng::normal() noexcept {
    // Box-Muller; 1 - uniform() is in (0, 1], so the log is finite.
    const double radius = sqrt(-2.0 * log(1.0 - uniform()));
    return radius * cos(two_pi * uniform());
}

} // namespace ws::dmath
