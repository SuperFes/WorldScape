#include <ws/core/log_config.hpp>

#include <ws/core/log_sinks.hpp>

#include <algorithm>
#include <array>
#include <format>
#include <memory>
#include <optional>
#include <utility>

namespace ws::log {

namespace {

constexpr std::array known_keys{"level", "console", "file",    "directory",
                                "stem",  "keep",    "channels"};

Result<Level> level_at(const Config& config, std::string_view path) {
    auto text = config.get<std::string>(path);
    if (!text) {
        return std::unexpected(std::move(text.error()));
    }
    Level level = Level::Info;
    if (!parse_level(*text, level)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}.{}' has unknown level '{}'", config.source(),
                                      config.prefix(), path, *text));
    }
    return level;
}

struct LevelPlan {
    std::optional<Level> global;
    std::vector<std::pair<std::string, Level>> channels;
};

Status check_keys(const Config& log_section) {
    auto keys = log_section.keys();
    if (!keys) {
        return std::unexpected(std::move(keys.error()));
    }
    for (const auto& key : *keys) {
        if (std::ranges::find(known_keys, key) == known_keys.end()) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("{}: unknown setting '{}.{}'", log_section.source(),
                                          log_section.prefix(), key));
        }
    }
    return {};
}

Result<LevelPlan> read_levels(const Config& log_section) {
    LevelPlan plan;
    if (log_section.contains("level")) {
        auto level = level_at(log_section, "level");
        if (!level) {
            return std::unexpected(std::move(level.error()));
        }
        plan.global = *level;
    }
    auto channels = log_section.section_or_empty("channels");
    if (!channels) {
        return std::unexpected(std::move(channels.error()));
    }
    auto names = channels->keys();
    if (!names) {
        return std::unexpected(std::move(names.error()));
    }
    for (const auto& name : *names) {
        auto level = level_at(*channels, name);
        if (!level) {
            return std::unexpected(std::move(level.error()));
        }
        plan.channels.emplace_back(name, *level);
    }
    return plan;
}

Result<std::shared_ptr<Sink>> open_file_sink(const Config& log_section,
                                             const std::filesystem::path& base_directory) {
    auto directory = log_section.get_or<std::string>("directory", "log");
    if (!directory) {
        return std::unexpected(std::move(directory.error()));
    }
    auto stem = log_section.get_or<std::string>("stem", "worldscape");
    if (!stem) {
        return std::unexpected(std::move(stem.error()));
    }
    auto keep = log_section.get_or<std::uint32_t>("keep", 5);
    if (!keep) {
        return std::unexpected(std::move(keep.error()));
    }
    auto sink = FileSink::open(FileSink::Options{
        .directory = base_directory / *directory,
        .stem = *stem,
        .keep = *keep,
        .min_level = Level::Trace,
    });
    if (!sink) {
        return std::unexpected(std::move(sink.error()));
    }
    return std::shared_ptr<Sink>(std::move(*sink));
}

// Opening the file rotates earlier logs, so it happens only after every other setting is valid.
Result<std::vector<std::shared_ptr<Sink>>> make_sinks(const Config& log_section,
                                                      const std::filesystem::path& base_directory) {
    auto console = log_section.get_or<bool>("console", true);
    if (!console) {
        return std::unexpected(std::move(console.error()));
    }
    auto file = log_section.get_or<bool>("file", true);
    if (!file) {
        return std::unexpected(std::move(file.error()));
    }
    std::vector<std::shared_ptr<Sink>> sinks;
    if (*console) {
        sinks.push_back(std::make_shared<ConsoleSink>());
    }
    if (*file) {
        auto sink = open_file_sink(log_section, base_directory);
        if (!sink) {
            return std::unexpected(std::move(sink.error()));
        }
        sinks.push_back(std::move(*sink));
    }
    return sinks;
}

} // namespace

Result<std::vector<std::shared_ptr<Sink>>>
apply_config(Logger& logger, const Config& log_section,
             const std::filesystem::path& base_directory) {
    if (auto checked = check_keys(log_section); !checked) {
        return std::unexpected(std::move(checked.error()));
    }
    auto levels = read_levels(log_section);
    if (!levels) {
        return std::unexpected(std::move(levels.error()));
    }
    auto sinks = make_sinks(log_section, base_directory);
    if (!sinks) {
        return std::unexpected(std::move(sinks.error()));
    }

    if (levels->global) {
        logger.set_level(*levels->global);
    }
    for (const auto& [name, level] : levels->channels) {
        logger.set_level(logger.channel(name), level);
    }
    for (const auto& sink : *sinks) {
        logger.add_sink(sink);
    }
    return sinks;
}

} // namespace ws::log
