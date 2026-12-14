#pragma once

#include <ws/core/checked.hpp>
#include <ws/core/result.hpp>

#include <concepts>
#include <cstdint>
#include <filesystem>
#include <format>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace ws {

// An immutable TOML document (or a table within one). Paths are dotted: "planet.radius_m".
// Copies share the parsed data.
class Config {
public:
    // An empty document.
    Config();

    static Result<Config> parse(std::string_view text, std::string_view source_name = "<text>");
    static Result<Config> load(const std::filesystem::path& path);

    [[nodiscard]] bool contains(std::string_view path) const;
    // Keys of the table at path ("" for the root), sorted. Order-sensitive settings use arrays.
    [[nodiscard]] Result<std::vector<std::string>> keys(std::string_view path = "") const;
    // InvalidArgument naming the first key of this table that is not in `known`, so a misspelt
    // setting is reported instead of ignored.
    [[nodiscard]] Status check_keys(std::span<const std::string_view> known) const;
    // The table at path as its own Config; errors name the full path from the original root.
    [[nodiscard]] Result<Config> section(std::string_view path) const;
    // Like section, but an absent table is an empty Config rather than an error.
    [[nodiscard]] Result<Config> section_or_empty(std::string_view path) const;

    // A missing key or a value of the wrong type is an error. Integers must fit T exactly.
    template <typename T>
    [[nodiscard]] Result<T> get(std::string_view path) const;

    // A missing key gives fallback; a present key of the wrong type is still an error, so a typo'd
    // value never passes silently as the default.
    template <typename T>
    [[nodiscard]] Result<T> get_or(std::string_view path, T fallback) const {
        if (!contains(path)) {
            return fallback;
        }
        return get<T>(path);
    }

    // Name of the file or text this came from, for messages.
    [[nodiscard]] const std::string& source() const noexcept;
    // Prefix of this section within its document ("" for the root).
    [[nodiscard]] const std::string& prefix() const noexcept;
    // The document re-serialised as TOML.
    [[nodiscard]] std::string dump() const;

    struct Impl;

private:
    explicit Config(std::shared_ptr<const Impl> impl);

    [[nodiscard]] Result<bool> get_bool(std::string_view path) const;
    [[nodiscard]] Result<std::int64_t> get_integer(std::string_view path) const;
    [[nodiscard]] Result<double> get_double(std::string_view path) const;
    [[nodiscard]] Result<std::string> get_string(std::string_view path) const;
    [[nodiscard]] Result<std::vector<std::string>> get_strings(std::string_view path) const;
    [[nodiscard]] std::string full_path(std::string_view path) const;

    std::shared_ptr<const Impl> impl_;
};

template <typename T>
Result<T> Config::get(std::string_view path) const {
    if constexpr (std::same_as<T, bool>) {
        return get_bool(path);
    } else if constexpr (std::integral<T>) {
        auto value = get_integer(path);
        if (!value) {
            return std::unexpected(std::move(value.error()));
        }
        if (auto fitted = checked_cast<T>(*value)) {
            return *fitted;
        }
        return make_error(ErrorCode::OutOfRange,
                          std::format("{}: {} does not fit the expected integer type ({})",
                                      full_path(path), *value, source()));
    } else if constexpr (std::floating_point<T>) {
        auto value = get_double(path);
        if (!value) {
            return std::unexpected(std::move(value.error()));
        }
        return static_cast<T>(*value);
    } else if constexpr (std::same_as<T, std::string>) {
        return get_string(path);
    } else if constexpr (std::same_as<T, std::vector<std::string>>) {
        return get_strings(path);
    } else {
        static_assert(sizeof(T) == 0, "unsupported config value type");
    }
}

} // namespace ws
