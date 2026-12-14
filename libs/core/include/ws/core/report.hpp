#pragma once

#include <ws/core/log.hpp>
#include <ws/core/result.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace ws::report {

class Section {
public:
    explicit Section(std::string name) : name_(std::move(name)) {}

    void add(std::string key, std::string value);
    // A block of free text (a config dump, a table), kept verbatim.
    void add_text(std::string text);

    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] std::string render() const;

private:
    struct Entry {
        std::string key;
        std::string value;
    };

    std::string name_;
    std::vector<Entry> entries_;
    std::vector<std::string> texts_;
};

class Report {
public:
    struct Attachment {
        std::string name;
        std::vector<std::byte> data;
    };

    // Sections keep the order they were first requested in.
    Section& section(std::string_view name);
    [[nodiscard]] std::string render() const;
    [[nodiscard]] std::size_t section_count() const noexcept { return sections_.size(); }

    // A file written beside the report, such as an image. Names are file names made of
    // [a-z0-9._-] not starting with '.'; attaching a name again replaces the earlier file.
    void attach(std::string name, std::vector<std::byte> data);
    [[nodiscard]] const std::vector<Attachment>& attachments() const noexcept {
        return attachments_;
    }

private:
    std::vector<Section> sections_;
    std::vector<Attachment> attachments_;
};

// What any build of the engine knows about itself and the machine it runs on.
void add_build_section(Report& report);
void add_system_section(Report& report);
// Log totals, channel levels and the last `lines` records.
void add_log_section(Report& report, const log::Logger& logger, std::size_t lines);

// Collects report sections from whoever registered a provider: modules add their state, the
// app adds config. Providers must be removed before whatever they capture is destroyed.
class Reporter {
public:
    using Provider = std::function<void(Report&)>;
    struct ProviderId {
        std::uint64_t value = 0;
    };

    explicit Reporter(const log::Logger& logger, std::size_t log_lines = 200);

    ProviderId add_provider(Provider provider);
    void remove_provider(ProviderId id);

    [[nodiscard]] Report make(std::string_view reason) const;
    // Writes <directory>/report-<UTC timestamp>-<reason>.txt and returns its path. Attachments go
    // beside it as report-<UTC timestamp>-<reason>-<name>; one that cannot be written is noted in
    // the report instead of failing it.
    [[nodiscard]] Result<std::filesystem::path> write(const std::filesystem::path& directory,
                                                      std::string_view reason) const;

private:
    const log::Logger& logger_;
    std::size_t log_lines_;
    mutable std::mutex mutex_;
    std::map<std::uint64_t, Provider> providers_;
    std::uint64_t next_id_ = 1;
};

} // namespace ws::report
