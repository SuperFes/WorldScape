#include <ws/core/config.hpp>

#include <toml++/toml.hpp>

#include <algorithm>
#include <sstream>
#include <utility>

namespace ws {

struct Config::Impl {
    toml::table table;
    std::string source;
    std::string prefix;
};

namespace {

std::string_view type_name(toml::node_type type) {
    switch (type) {
    case toml::node_type::none:
        return "nothing";
    case toml::node_type::table:
        return "table";
    case toml::node_type::array:
        return "array";
    case toml::node_type::string:
        return "string";
    case toml::node_type::integer:
        return "integer";
    case toml::node_type::floating_point:
        return "float";
    case toml::node_type::boolean:
        return "boolean";
    case toml::node_type::date:
        return "date";
    case toml::node_type::time:
        return "time";
    case toml::node_type::date_time:
        return "date-time";
    }
    return "unknown";
}

std::string where(const toml::node& node, const std::string& source) {
    const auto& begin = node.source().begin;
    if (begin.line == 0) {
        return source;
    }
    return std::format("{}:{}:{}", source, begin.line, begin.column);
}

} // namespace

Config::Config() : impl_(std::make_shared<const Impl>()) {}

Config::Config(std::shared_ptr<const Impl> impl) : impl_(std::move(impl)) {}

Result<Config> Config::parse(std::string_view text, std::string_view source_name) {
    toml::parse_result parsed = toml::parse(text, source_name);
    if (!parsed) {
        const auto& err = parsed.error();
        return make_error(ErrorCode::Parse,
                          std::format("{}:{}:{}: {}", source_name, err.source().begin.line,
                                      err.source().begin.column, err.description()));
    }
    return Config(std::make_shared<const Impl>(Impl{
        .table = std::move(parsed).table(), .source = std::string(source_name), .prefix = {}}));
}

Result<Config> Config::load(const std::filesystem::path& path) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
        return make_error(ErrorCode::NotFound,
                          std::format("config file '{}' does not exist", path.string()));
    }
    toml::parse_result parsed = toml::parse_file(path.string());
    if (!parsed) {
        const auto& err = parsed.error();
        return make_error(ErrorCode::Parse,
                          std::format("{}:{}:{}: {}", path.string(), err.source().begin.line,
                                      err.source().begin.column, err.description()));
    }
    return Config(std::make_shared<const Impl>(
        Impl{.table = std::move(parsed).table(), .source = path.string(), .prefix = {}}));
}

bool Config::contains(std::string_view path) const {
    return static_cast<bool>(impl_->table.at_path(path));
}

Status Config::check_keys(std::span<const std::string_view> known) const {
    auto present = keys();
    if (!present) {
        return std::unexpected(std::move(present.error()));
    }
    for (const auto& key : *present) {
        if (std::ranges::find(known, key) == known.end()) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("{}: unknown setting '{}'", source(), full_path(key)));
        }
    }
    return {};
}

Result<std::vector<std::string>> Config::keys(std::string_view path) const {
    const toml::table* table = path.empty() ? &impl_->table : impl_->table.at_path(path).as_table();
    if (table == nullptr) {
        return make_error(ErrorCode::NotFound,
                          std::format("{}: no table '{}'", impl_->source, full_path(path)));
    }
    std::vector<std::string> out;
    out.reserve(table->size());
    for (const auto& [key, value] : *table) {
        out.emplace_back(key.str());
    }
    return out;
}

Result<Config> Config::section(std::string_view path) const {
    const auto node = impl_->table.at_path(path);
    if (!node) {
        return make_error(ErrorCode::NotFound,
                          std::format("{}: no table '{}'", impl_->source, full_path(path)));
    }
    const toml::table* table = node.as_table();
    if (table == nullptr) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}' is a {}, expected a table",
                                      where(*node.node(), impl_->source), full_path(path),
                                      type_name(node.type())));
    }
    return Config(std::make_shared<const Impl>(
        Impl{.table = *table, .source = impl_->source, .prefix = full_path(path)}));
}

Result<Config> Config::section_or_empty(std::string_view path) const {
    if (!contains(path)) {
        return Config(std::make_shared<const Impl>(
            Impl{.table = {}, .source = impl_->source, .prefix = full_path(path)}));
    }
    return section(path);
}

const std::string& Config::source() const noexcept {
    return impl_->source;
}

const std::string& Config::prefix() const noexcept {
    return impl_->prefix;
}

std::string Config::dump() const {
    std::ostringstream out;
    out << toml::toml_formatter(impl_->table);
    return std::move(out).str();
}

std::string Config::full_path(std::string_view path) const {
    if (impl_->prefix.empty()) {
        return std::string(path);
    }
    if (path.empty()) {
        return impl_->prefix;
    }
    return std::format("{}.{}", impl_->prefix, path);
}

namespace {

template <typename T>
Result<T> typed(const toml::table& table, std::string_view path, const std::string& full,
                const std::string& source, std::string_view expected) {
    const auto node = table.at_path(path);
    if (!node) {
        return make_error(ErrorCode::NotFound, std::format("{}: missing '{}'", source, full));
    }
    if (auto value = node.value_exact<T>()) {
        return *value;
    }
    return make_error(ErrorCode::InvalidArgument,
                      std::format("{}: '{}' is a {}, expected {}", where(*node.node(), source),
                                  full, type_name(node.type()), expected));
}

} // namespace

Result<bool> Config::get_bool(std::string_view path) const {
    return typed<bool>(impl_->table, path, full_path(path), impl_->source, "a boolean");
}

Result<std::int64_t> Config::get_integer(std::string_view path) const {
    return typed<std::int64_t>(impl_->table, path, full_path(path), impl_->source, "an integer");
}

Result<double> Config::get_double(std::string_view path) const {
    // Integers are accepted where a number is expected: "radius = 12500" means 12500.0.
    const auto node = impl_->table.at_path(path);
    if (node && node.is_integer()) {
        return static_cast<double>(node.value_exact<std::int64_t>().value_or(0));
    }
    return typed<double>(impl_->table, path, full_path(path), impl_->source, "a number");
}

Result<std::string> Config::get_string(std::string_view path) const {
    return typed<std::string>(impl_->table, path, full_path(path), impl_->source, "a string");
}

Result<std::vector<std::string>> Config::get_strings(std::string_view path) const {
    const auto node = impl_->table.at_path(path);
    if (!node) {
        return make_error(ErrorCode::NotFound,
                          std::format("{}: missing '{}'", impl_->source, full_path(path)));
    }
    const toml::array* array = node.as_array();
    if (array == nullptr) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}' is a {}, expected an array of strings",
                                      where(*node.node(), impl_->source), full_path(path),
                                      type_name(node.type())));
    }
    std::vector<std::string> out;
    out.reserve(array->size());
    for (const auto& element : *array) {
        const auto* text = element.as_string();
        if (text == nullptr) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("{}: '{}' holds a {}, expected only strings",
                                          where(element, impl_->source), full_path(path),
                                          type_name(element.type())));
        }
        out.push_back(text->get());
    }
    return out;
}

} // namespace ws
