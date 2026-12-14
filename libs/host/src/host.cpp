#include <ws/host/host.hpp>

#include <ws/core/config.hpp>
#include <ws/core/crash.hpp>
#include <ws/core/log_config.hpp>
#include <ws/core/log_sinks.hpp>
#include <ws/core/report.hpp>
#include <ws/engine/module_host.hpp>

#include <format>
#include <memory>
#include <print>
#include <vector>

namespace ws::host {

Result<Options> parse_args(std::span<const std::string> args) {
    Options options;
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg == "--config") {
            if (i + 1 >= args.size()) {
                return make_error(ErrorCode::InvalidArgument, "--config needs a path");
            }
            options.config = args[++i];
        } else if (arg == "--report") {
            options.report = true;
        } else if (arg == "--list-modules") {
            options.list_modules = true;
        } else if (arg == "--help" || arg == "-h") {
            options.help = true;
        } else {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("unknown argument '{}'", arg));
        }
    }
    return options;
}

std::string usage() {
    return "usage: worldscape [--config <file>] [--report] [--list-modules] [--help]\n"
           "  --config <file>   engine config (default config/worldscape.toml)\n"
           "  --report          write a diagnostic report when the run ends\n"
           "  --list-modules    print the modules built into this binary and exit\n";
}

namespace {

// Detaches sinks this run attached to the shared logger, whichever way the run ends.
class SinkScope {
public:
    explicit SinkScope(log::Logger& logger) : logger_(logger) {}
    SinkScope(const SinkScope&) = delete;
    SinkScope& operator=(const SinkScope&) = delete;
    SinkScope(SinkScope&&) = delete;
    SinkScope& operator=(SinkScope&&) = delete;
    ~SinkScope() {
        for (const auto& sink : sinks_) {
            logger_.remove_sink(sink);
        }
    }
    void attach(std::shared_ptr<log::Sink> sink) {
        logger_.add_sink(sink);
        sinks_.push_back(std::move(sink));
    }
    void adopt(std::vector<std::shared_ptr<log::Sink>> sinks) {
        for (auto& sink : sinks) {
            sinks_.push_back(std::move(sink));
        }
    }

private:
    log::Logger& logger_;
    std::vector<std::shared_ptr<log::Sink>> sinks_;
};

void write_report(const report::Reporter& reporter, log::Logger& logger, log::ChannelId channel,
                  const std::filesystem::path& directory, std::string_view reason) {
    logger.flush();
    if (auto path = reporter.write(directory, reason)) {
        logger.submit(log::Level::Info, channel, std::source_location::current(),
                      std::format("report written to {}", path->string()));
    } else {
        logger.submit(log::Level::Error, channel, std::source_location::current(),
                      std::format("could not write report: {}", path.error().describe()));
    }
}

} // namespace

int run(const Options& options, log::Logger& logger, const engine::ModuleCatalog& catalog) {
    if (options.help) {
        std::print("{}", usage());
        return 0;
    }
    if (options.list_modules) {
        for (const auto& name : catalog.names()) {
            std::println("{:<16} {}", name, catalog.find(name)->description);
        }
        return 0;
    }

    SinkScope sinks(logger);
    // Recent lines for crash dumps are kept from the very start, before config is read.
    sinks.attach(std::make_shared<crash::CrashLogSink>());
    const log::ChannelId channel = logger.channel("host");

    auto config = Config::load(options.config);
    if (!config) {
        // No [log] yet, so make sure the failure is visible.
        sinks.attach(std::make_shared<log::ConsoleSink>());
        logger.submit(log::Level::Error, channel, std::source_location::current(),
                      config.error().describe());
        return 2;
    }

    const auto base = std::filesystem::absolute(options.config).parent_path();
    auto var_name = config->get_or<std::string>("paths.var", "var");
    if (!var_name) {
        sinks.attach(std::make_shared<log::ConsoleSink>());
        logger.submit(log::Level::Error, channel, std::source_location::current(),
                      var_name.error().describe());
        return 2;
    }
    const auto var = (base / *var_name).lexically_normal();

    auto log_section = config->section_or_empty("log");
    if (!log_section) {
        sinks.attach(std::make_shared<log::ConsoleSink>());
        logger.submit(log::Level::Error, channel, std::source_location::current(),
                      log_section.error().describe());
        return 2;
    }
    auto attached = log::apply_config(logger, *log_section, var);
    if (!attached) {
        sinks.attach(std::make_shared<log::ConsoleSink>());
        logger.submit(log::Level::Error, channel, std::source_location::current(),
                      attached.error().describe());
        return 2;
    }
    sinks.adopt(std::move(*attached));

    auto guard = crash::CrashGuard::install({.directory = var / "crash"});
    if (!guard) {
        logger.submit(log::Level::Warn, channel, std::source_location::current(),
                      std::format("crash dumps disabled: {}", guard.error().describe()));
    }

    report::Reporter reporter(logger);
    const auto config_provider = reporter.add_provider([&config](report::Report& report) {
        auto& section = report.section("config");
        section.add("file", config->source());
        section.add_text(config->dump());
    });

    logger.submit(log::Level::Info, channel, std::source_location::current(),
                  std::format("WorldScape starting with {}", config->source()));

    int exit_code = 0;
    {
        engine::ModuleHost modules(catalog, logger, reporter, {.config_dir = base, .var = var});
        if (auto started = modules.start(*config); !started) {
            logger.submit(log::Level::Error, channel, std::source_location::current(),
                          started.error().describe());
            write_report(reporter, logger, channel, var / "reports", "startup-failure");
            exit_code = 1;
        } else {
            if (options.report) {
                write_report(reporter, logger, channel, var / "reports", "exit");
            }
            modules.stop();
        }
    }

    reporter.remove_provider(config_provider);
    logger.submit(log::Level::Info, channel, std::source_location::current(),
                  std::format("WorldScape stopped with exit code {}", exit_code));
    logger.flush();
    return exit_code;
}

} // namespace ws::host
