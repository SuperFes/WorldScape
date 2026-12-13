#include <ws/core/log_config.hpp>
#include <ws/core/log_sinks.hpp>

#include <algorithm>
#include <array>
#include <format>
#include <memory>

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

} // namespace

Status apply_config(Logger& logger, const Config& log_section,
                    const std::filesystem::path& base_directory) {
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

    if (log_section.contains("level")) {
        auto level = level_at(log_section, "level");
        if (!level) {
            return std::unexpected(std::move(level.error()));
        }
        logger.set_level(*level);
    }

    auto channels = log_section.section_or_empty("channels");
    if (!channels) {
        return std::unexpected(std::move(channels.error()));
    }
    auto channel_keys = channels->keys();
    if (!channel_keys) {
        return std::unexpected(std::move(channel_keys.error()));
    }
    for (const auto& name : *channel_keys) {
        auto level = level_at(*channels, name);
        if (!level) {
            return std::unexpected(std::move(level.error()));
        }
        logger.set_level(logger.channel(name), *level);
    }

    auto console = log_section.get_or<bool>("console", true);
    if (!console) {
        return std::unexpected(std::move(console.error()));
    }
    if (*console) {
        logger.add_sink(std::make_shared<ConsoleSink>());
    }

    auto file = log_section.get_or<bool>("file", true);
    if (!file) {
        return std::unexpected(std::move(file.error()));
    }
    if (*file) {
        auto directory = log_section.get_or<std::string>("directory", "var/log");
        auto stem = log_section.get_or<std::string>("stem", "worldscape");
        auto keep = log_section.get_or<std::uint32_t>("keep", 5);
        if (!directory) {
            return std::unexpected(std::move(directory.error()));
        }
        if (!stem) {
            return std::unexpected(std::move(stem.error()));
        }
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
        logger.add_sink(*sink);
    }
    return {};
}

} // namespace ws::log
