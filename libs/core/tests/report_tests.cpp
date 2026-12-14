#include <ws/core/report.hpp>

#include <ws/core/file.hpp>
#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace {

ws::log::Logger::Options sync_options() {
    ws::log::Logger::Options options;
    options.async = false;
    return options;
}

} // namespace

using ws::testing::unwrap;

TEST_CASE("sections render aligned entries and verbatim text", "[core][report]") {
    ws::report::Section section("planet");
    section.add("radius", "12500 m");
    section.add("seed", "42");
    section.add_text("free text");
    CHECK(section.render() == "== planet ==\nradius : 12500 m\nseed   : 42\nfree text\n");
}

TEST_CASE("reports keep section order and merge repeated names", "[core][report]") {
    ws::report::Report report;
    report.section("a").add("x", "1");
    report.section("b").add("y", "2");
    report.section("a").add("z", "3");
    CHECK(report.section_count() == 2);
    CHECK(report.render() == "== a ==\nx : 1\nz : 3\n\n== b ==\ny : 2\n\n");
}

TEST_CASE("the reporter gathers build, system, providers and recent log", "[core][report]") {
    ws::log::Logger logger(sync_options());
    logger.submit(ws::log::Level::Warn, logger.channel("world"), std::source_location::current(),
                  "something odd");

    ws::report::Reporter reporter(logger);
    const auto id = reporter.add_provider(
        [](ws::report::Report& report) { report.section("modules").add("world", "running"); });

    const std::string text = reporter.make("manual").render();
    CHECK(text.contains("== report ==\nreason : manual"));
    CHECK(text.contains("== build =="));
    CHECK(text.contains("== system =="));
    CHECK(text.contains("world : running"));
    CHECK(text.contains("channels  : general=info world=info"));
    CHECK(text.contains("[world] <"));
    CHECK(text.contains("something odd @ report_tests.cpp:"));

    reporter.remove_provider(id);
    CHECK_FALSE(reporter.make("again").render().contains("== modules =="));
}

TEST_CASE("the reporter writes a named file", "[core][report]") {
    std::random_device device;
    const auto dir =
        std::filesystem::temp_directory_path() / std::format("ws-report-test-{:08x}", device());
    const ws::log::Logger logger(sync_options());
    const ws::report::Reporter reporter(logger);

    auto path = reporter.write(dir, "unit test/1");
    REQUIRE(path);
    CHECK(path->filename().string().starts_with("report-"));
    CHECK(path->filename().string().ends_with("-unit_test_1.txt"));
    std::ifstream in(*path);
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    CHECK(text.contains("reason : unit test/1"));

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("reports write their attachments beside them", "[core][report]") {
    const ws::testing::TempDir dir{"report_attachments"};
    const ws::log::Logger logger(sync_options());
    ws::report::Reporter reporter(logger);
    const std::vector<std::byte> first{std::byte{1}, std::byte{2}};
    const std::vector<std::byte> second{std::byte{3}};
    const auto id = reporter.add_provider([&](ws::report::Report& report) {
        report.attach("map.png", first);
        report.attach("notes.bin", first);
        report.attach("map.png", second);
    });

    const auto path = unwrap(reporter.write(dir.path(), "attach"));
    reporter.remove_provider(id);
    const auto stem = path.stem().string();
    CHECK(unwrap(ws::read_file(dir.path() / (stem + "-map.png"))) == second);
    CHECK(unwrap(ws::read_file(dir.path() / (stem + "-notes.bin"))) == first);
    std::string text;
    for (const std::byte b : unwrap(ws::read_file(path))) {
        text += static_cast<char>(b);
    }
    CHECK(text.contains("== attachments =="));
    CHECK(text.contains(stem + "-map.png"));
}
