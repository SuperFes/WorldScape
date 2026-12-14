#include <ws/core/parallel.hpp>

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <cstddef>
#include <set>
#include <thread>
#include <vector>

TEST_CASE("parallel_for runs every index once", "[parallel]") {
    for (const unsigned threads : {1U, 2U, 7U, 0U}) {
        std::vector<std::atomic<int>> runs(1000);
        const ws::Status done = ws::parallel_for(runs.size(), threads, "test", [&](std::size_t i) {
            runs.at(i).fetch_add(1);
            return ws::Status{};
        });
        REQUIRE(done.has_value());
        for (const auto& r : runs) {
            CHECK(r.load() == 1);
        }
    }
}

TEST_CASE("parallel_for with nothing to do runs nothing", "[parallel]") {
    int runs = 0;
    const ws::Status done = ws::parallel_for(0, 4, "test", [&](std::size_t) {
        ++runs;
        return ws::Status{};
    });
    CHECK(done.has_value());
    CHECK(runs == 0);
}

TEST_CASE("parallel_for spreads work over threads", "[parallel]") {
    std::mutex mutex;
    std::set<std::thread::id> seen;
    std::atomic<int> waiting{0};
    // Each of the first four indices waits for the others, so no thread can take two of them.
    const ws::Status done = ws::parallel_for(4, 4, "test", [&](std::size_t) {
        {
            const std::scoped_lock lock{mutex};
            seen.insert(std::this_thread::get_id());
        }
        waiting.fetch_add(1);
        while (waiting.load() < 4) {
            std::this_thread::yield();
        }
        return ws::Status{};
    });
    CHECK(done.has_value());
    CHECK(seen.size() == 4);
}

TEST_CASE("parallel_for reports the lowest index that failed", "[parallel]") {
    for (const unsigned threads : {1U, 3U, 8U}) {
        const ws::Status done = ws::parallel_for(100, threads, "test", [](std::size_t i) {
            if (i == 10 || i == 11 || i == 50) {
                return ws::Status{
                    ws::make_error(ws::ErrorCode::InvalidArgument, std::format("index {}", i))};
            }
            return ws::Status{};
        });
        REQUIRE_FALSE(done.has_value());
        CHECK(done.error().message == "index 10");
    }
}

TEST_CASE("zero threads means one per hardware thread", "[parallel]") {
    CHECK(ws::resolve_threads(3) == 3);
    CHECK(ws::resolve_threads(0) >= 1);
}
