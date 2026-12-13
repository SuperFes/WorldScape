#include <ws/core/args.hpp>
#include <ws/core/log.hpp>
#include <ws/core/stderr.hpp>
#include <ws/engine/module.hpp>
#include <ws/host/host.hpp>

#include <exception>
#include <print>
#include <span>

namespace {

int run_main(int argc, char** argv) {
    const auto args = ws::collect_args(argc, argv);
    auto options = ws::host::parse_args(std::span(args).subspan(args.empty() ? 0 : 1));
    if (!options) {
        std::print(stderr, "{}\n{}", options.error().message, ws::host::usage());
        return 2;
    }

    ws::engine::ModuleCatalog catalog;
    if (auto registered = ws::host::register_builtin_modules(catalog); !registered) {
        std::println(stderr, "{}", registered.error().describe());
        return 2;
    }
    ws::log::set_thread_name("main");
    return ws::host::run(*options, ws::log::default_logger(), catalog);
}

} // namespace

int main(int argc, char** argv) {
    try {
        return run_main(argc, argv);
    } catch (const std::exception& e) {
        // Formatting could throw again here, so only raw writes.
        ws::write_stderr("fatal: uncaught exception: ");
        ws::write_stderr(e.what());
        ws::write_stderr("\n");
    } catch (...) {
        ws::write_stderr("fatal: uncaught exception of unknown type\n");
    }
    return 3;
}
