#include <ws/core/report.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/file.hpp>

#include <algorithm>
#include <chrono>
#include <format>
#include <fstream>
#include <ranges>
#include <span>
#include <thread>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/utsname.h>
#endif

namespace ws::report {

namespace {

#if defined(__unix__) || defined(__APPLE__)
// utsname fields are NUL-terminated C arrays.
template <std::size_t N>
std::string c_field(const char (&field)[N]) { // NOLINT(*-avoid-c-arrays)
    const std::span<const char, N> view(field);
    return {view.begin(), std::ranges::find(view, '\0')};
}
#endif

} // namespace

void Section::add(std::string key, std::string value) {
    entries_.push_back(Entry{.key = std::move(key), .value = std::move(value)});
}

void Section::add_text(std::string text) {
    texts_.push_back(std::move(text));
}

std::string Section::render() const {
    std::string out = std::format("== {} ==\n", name_);
    std::size_t width = 0;
    for (const auto& entry : entries_) {
        width = std::max(width, entry.key.size());
    }
    for (const auto& entry : entries_) {
        out += std::format("{:<{}} : {}\n", entry.key, width, entry.value);
    }
    for (const auto& text : texts_) {
        out += text;
        if (!text.ends_with('\n')) {
            out += '\n';
        }
    }
    return out;
}

Section& Report::section(std::string_view name) {
    const auto found =
        std::ranges::find_if(sections_, [&](const Section& s) { return s.name() == name; });
    if (found != sections_.end()) {
        return *found;
    }
    return sections_.emplace_back(std::string(name));
}

void Report::attach(std::string name, std::vector<std::byte> data) {
    const bool plain =
        !name.empty() && name.front() != '.' && std::ranges::all_of(name, [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                   c == '-';
        });
    WS_ASSERT(plain, "report attachment names are plain file names");
    const auto existing =
        std::ranges::find(attachments_, name, [](const Attachment& a) { return a.name; });
    if (existing != attachments_.end()) {
        existing->data = std::move(data);
        return;
    }
    attachments_.push_back({.name = std::move(name), .data = std::move(data)});
}

std::string Report::render() const {
    std::string out;
    for (const auto& section : sections_) {
        out += section.render();
        out += '\n';
    }
    return out;
}

void add_build_section(Report& report) {
    auto& section = report.section("build");
#if defined(WS_VERSION)
    section.add("version", WS_VERSION);
#endif
#if defined(WS_BUILD_TYPE)
    section.add("build type", WS_BUILD_TYPE);
#endif
#if defined(__clang__)
    section.add("compiler", std::format("clang {}", __clang_version__));
#elif defined(__GNUC__)
    section.add("compiler", std::format("gcc {}", __VERSION__));
#elif defined(_MSC_VER)
    section.add("compiler", std::format("msvc {}", _MSC_FULL_VER));
#endif
#if defined(_LIBCPP_VERSION)
    section.add("standard library", std::format("libc++ {}", _LIBCPP_VERSION));
#elif defined(__GLIBCXX__)
    section.add("standard library", std::format("libstdc++ {}", __GLIBCXX__));
#elif defined(_MSVC_STL_VERSION)
    section.add("standard library", std::format("msvc stl {}", _MSVC_STL_VERSION));
#endif
    section.add("c++", std::format("{}", __cplusplus));
#if defined(__SANITIZE_ADDRESS__)
    section.add("sanitizers", "address");
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
    section.add("sanitizers", "address");
#elif __has_feature(thread_sanitizer)
    section.add("sanitizers", "thread");
#endif
#endif
}

void add_system_section(Report& report) {
    auto& section = report.section("system");
#if defined(__unix__) || defined(__APPLE__)
    utsname name{};
    if (uname(&name) == 0) {
        section.add("os", std::format("{} {} {}", c_field(name.sysname), c_field(name.release),
                                      c_field(name.machine)));
        section.add("host", c_field(name.nodename));
    }
#elif defined(_WIN32)
    section.add("os", "windows");
#endif
    section.add("hardware threads", std::format("{}", std::thread::hardware_concurrency()));
}

void add_log_section(Report& report, const log::Logger& logger, std::size_t lines) {
    auto& section = report.section("log");
    section.add("submitted", std::format("{}", logger.submitted()));
    section.add("dropped", std::format("{}", logger.dropped()));
    std::string levels;
    const auto names = logger.channel_names();
    for (std::size_t i = 0; i < names.size(); ++i) {
        const log::ChannelId id{static_cast<std::uint16_t>(i)};
        levels += std::format("{}{}={}", levels.empty() ? "" : " ", names.at(i),
                              log::to_string(logger.level(id)));
    }
    section.add("channels", levels);

    const auto recent = logger.recent();
    const std::size_t skip = recent.size() > lines ? recent.size() - lines : 0;
    std::string text = std::format("-- last {} records --\n", recent.size() - skip);
    for (const auto& record : recent | std::views::drop(skip)) {
        text += log::format_record(record, true);
        text += '\n';
    }
    section.add_text(std::move(text));
}

Reporter::Reporter(const log::Logger& logger, std::size_t log_lines)
    : logger_(logger), log_lines_(log_lines) {}

Reporter::ProviderId Reporter::add_provider(Provider provider) {
    const std::scoped_lock lock(mutex_);
    const std::uint64_t id = next_id_++;
    providers_.emplace(id, std::move(provider));
    return ProviderId{id};
}

void Reporter::remove_provider(ProviderId id) {
    const std::scoped_lock lock(mutex_);
    providers_.erase(id.value);
}

Report Reporter::make(std::string_view reason) const {
    Report report;
    auto& header = report.section("report");
    header.add("reason", std::string(reason));
    header.add("time", std::format("{:%F %T}Z", std::chrono::floor<std::chrono::milliseconds>(
                                                    std::chrono::system_clock::now())));
    add_build_section(report);
    add_system_section(report);
    {
        const std::scoped_lock lock(mutex_);
        for (const auto& provider : providers_ | std::views::values) {
            provider(report);
        }
    }
    add_log_section(report, logger_, log_lines_);
    return report;
}

Result<std::filesystem::path> Reporter::write(const std::filesystem::path& directory,
                                              std::string_view reason) const {
    std::error_code ec;
    std::filesystem::create_directories(directory, ec);
    if (ec) {
        return make_error(ErrorCode::Io, std::format("cannot create report directory '{}': {}",
                                                     directory.string(), ec.message()));
    }
    std::string slug;
    for (const char c : reason) {
        const bool plain = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                           (c >= '0' && c <= '9') || c == '-' || c == '_';
        slug += plain ? c : '_';
    }
    const auto now =
        std::chrono::floor<std::chrono::milliseconds>(std::chrono::system_clock::now());
    const auto stem = std::format("report-{:%Y%m%d-%H%M%S}Z-{}", now, slug);
    auto path = directory / (stem + ".txt");

    Report report = make(reason);
    if (!report.attachments().empty()) {
        auto& listed = report.section("attachments");
        for (const auto& attachment : report.attachments()) {
            const auto file = directory / std::format("{}-{}", stem, attachment.name);
            const Status written = write_file(file, attachment.data);
            listed.add(attachment.name,
                       written ? file.filename().string() : written.error().describe());
        }
    }

    std::ofstream out(path, std::ios::out | std::ios::trunc);
    if (!out) {
        return make_error(ErrorCode::Io, std::format("cannot write report '{}'", path.string()));
    }
    out << report.render();
    if (!out) {
        return make_error(ErrorCode::Io, std::format("failed writing report '{}'", path.string()));
    }
    return path;
}

} // namespace ws::report
