#include <ws/terrain_store/terrain_store.hpp>

#include <ws/sqlite/sqlite.hpp>
#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <atomic>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

namespace spatial = ws::spatial;
namespace terrain = ws::terrain;
using ws::terrain_store::PlanetIdentity;
using ws::terrain_store::TerrainStore;
using ws::testing::unwrap;

namespace {

PlanetIdentity first_planet() {
    return {.frame = unwrap(spatial::OctreeFrame::for_planet(
                {}, {.radius_m = 12'500.0, .headroom_m = 3'000.0, .leaf_size_m = 0.25})),
            .seed = 0xFEEDFACECAFEBEEFULL};
}

spatial::CellKey key_at(std::uint8_t depth, std::uint64_t x, std::uint64_t y, std::uint64_t z) {
    return unwrap(spatial::CellKey::from_coord({.depth = depth, .x = x, .y = y, .z = z}));
}

terrain::Chunk rock_chunk(spatial::CellKey key, std::uint64_t edit = 0) {
    return {.key = key,
            .stamp = {.generator = 1, .edit_sequence = edit},
            .samples = terrain::ChunkSamples::filled({.distance = -1000, .material = 4})};
}

terrain::Chunk surface_chunk(spatial::CellKey key) {
    auto samples = terrain::ChunkSamples::filled(terrain::open_space);
    for (unsigned x = 0; x < terrain::chunk_edge; ++x) {
        for (unsigned y = 0; y < terrain::chunk_edge; ++y) {
            for (unsigned z = 0; z < 10 + (x % 3); ++z) {
                samples.set(x, y, z,
                            {.distance = terrain::quantize_distance(z - 10.0), .material = 2});
            }
        }
    }
    return {.key = key, .stamp = {.generator = 3, .edit_sequence = 17}, .samples = samples};
}

TerrainStore memory_store() {
    return unwrap(TerrainStore::create_in_memory(first_planet()));
}

// Opens the store's file directly, to change what the store itself never would.
ws::sqlite::Database raw(const std::filesystem::path& file) {
    return unwrap(ws::sqlite::Database::open(file, {.mode = ws::sqlite::OpenMode::ReadWrite}));
}

} // namespace

TEST_CASE("terrain store records its planet", "[terrain_store]") {
    auto store = memory_store();
    CHECK(store.planet() == first_planet());
    CHECK(store.layout().finest_depth() == 12);
    const auto stats = unwrap(store.stats());
    CHECK(stats.schema_version == ws::terrain_store::schema_version);
    CHECK(stats.chunk_count == 0);
    CHECK(stats.database_bytes > 0);
    CHECK_THAT(store.describe(), Catch::Matchers::ContainsSubstring("schema v1, 0 chunks"));
}

TEST_CASE("terrain store puts, replaces, gets and erases chunks", "[terrain_store]") {
    auto store = memory_store();
    const auto key = key_at(12, 100, 200, 300);

    CHECK_FALSE(unwrap(store.get_chunk(key)).has_value());

    REQUIRE(store.put_chunk(rock_chunk(key)));
    CHECK(unwrap(unwrap(store.get_chunk(key))) == rock_chunk(key));

    const auto surface = surface_chunk(key);
    REQUIRE(store.put_chunk(surface));
    const auto back = unwrap(unwrap(store.get_chunk(key)));
    CHECK(back == surface);
    CHECK(back.stamp == surface.stamp);
    CHECK(unwrap(store.stats()).chunk_count == 1);

    CHECK(unwrap(store.erase_chunk(key)));
    CHECK_FALSE(unwrap(store.erase_chunk(key)));
    CHECK_FALSE(unwrap(store.get_chunk(key)).has_value());
}

TEST_CASE("terrain store refuses chunks it cannot hold", "[terrain_store]") {
    auto store = memory_store();

    auto too_fine = store.put_chunk(rock_chunk(key_at(13, 1, 1, 1)));
    REQUIRE_FALSE(too_fine);
    CHECK(too_fine.error().code == ws::ErrorCode::InvalidArgument);

    auto too_late = store.put_chunk(rock_chunk(
        key_at(12, 1, 1, 1), std::uint64_t{std::numeric_limits<std::int64_t>::max()} + 1));
    REQUIRE_FALSE(too_late);
    CHECK(too_late.error().code == ws::ErrorCode::OutOfRange);
}

TEST_CASE("terrain store writes a batch all or nothing", "[terrain_store]") {
    auto store = memory_store();
    const std::vector<terrain::Chunk> good{rock_chunk(key_at(12, 0, 0, 0)),
                                           rock_chunk(key_at(12, 0, 0, 1))};
    REQUIRE(store.put_chunks(good));
    CHECK(unwrap(store.stats()).chunk_count == 2);

    const std::vector<terrain::Chunk> mixed{rock_chunk(key_at(12, 5, 5, 5)),
                                            rock_chunk(key_at(13, 0, 0, 0))};
    CHECK_FALSE(store.put_chunks(mixed));
    CHECK(unwrap(store.stats()).chunk_count == 2);
    CHECK_FALSE(unwrap(store.get_chunk(key_at(12, 5, 5, 5))).has_value());
}

TEST_CASE("terrain store lists stored chunks inside a region", "[terrain_store]") {
    auto store = memory_store();
    const auto region = key_at(10, 3, 4, 5);
    // Depth-12 chunks inside the region span x, y, z in [4 * coord, 4 * coord + 4).
    const auto inside_a = key_at(12, 12, 16, 20);
    const auto inside_b = key_at(12, 15, 19, 23);
    const auto outside = key_at(12, 16, 16, 20);
    const auto coarser = key_at(11, 6, 8, 10);
    for (const auto key : {inside_b, outside, coarser, inside_a}) {
        REQUIRE(store.put_chunk(rock_chunk(key)));
    }

    const auto found = unwrap(store.chunks_within(region, 12));
    REQUIRE(found.size() == 2);
    CHECK(found.at(0) == inside_a);
    CHECK(found.at(1) == inside_b);
    CHECK(unwrap(store.chunks_within(region, 11)) == std::vector{coarser});
    CHECK(unwrap(store.chunks_within(spatial::CellKey::root(), 12)).size() == 3);

    CHECK_FALSE(store.chunks_within(region, 9));
    CHECK_FALSE(store.chunks_within(region, 13));
}

TEST_CASE("terrain store persists across reopen", "[terrain_store]") {
    const ws::testing::TempDir dir{"terrain_store_persist"};
    const auto file = dir.path() / "planet.wsterrain";
    const auto key = key_at(12, 7, 8, 9);
    {
        auto store = unwrap(TerrainStore::create(file, first_planet()));
        REQUIRE(store.put_chunk(surface_chunk(key)));
    }
    auto store = unwrap(TerrainStore::open(file));
    CHECK(store.planet() == first_planet());
    CHECK(unwrap(unwrap(store.get_chunk(key))) == surface_chunk(key));
}

TEST_CASE("terrain store refuses files that are not its own", "[terrain_store]") {
    const ws::testing::TempDir dir{"terrain_store_refuse"};
    const auto file = dir.path() / "planet.wsterrain";

    SECTION("missing") {
        auto opened = TerrainStore::open(file);
        REQUIRE_FALSE(opened);
        CHECK(opened.error().code == ws::ErrorCode::Io);
    }
    SECTION("created twice") {
        REQUIRE(TerrainStore::create(file, first_planet()));
        auto again = TerrainStore::create(file, first_planet());
        REQUIRE_FALSE(again);
        CHECK(again.error().code == ws::ErrorCode::AlreadyExists);
    }
    SECTION("another database") {
        {
            auto other = unwrap(ws::sqlite::Database::open(file));
            REQUIRE(other.execute("CREATE TABLE unrelated (x INTEGER)"));
        }
        auto created = TerrainStore::create(file, first_planet());
        REQUIRE_FALSE(created);
        CHECK(created.error().code == ws::ErrorCode::InvalidArgument);
        auto opened = TerrainStore::open(file);
        REQUIRE_FALSE(opened);
        CHECK(opened.error().code == ws::ErrorCode::InvalidArgument);
    }
    SECTION("newer schema") {
        REQUIRE(TerrainStore::create(file, first_planet()));
        REQUIRE(raw(file).set_user_version(ws::terrain_store::schema_version + 1));
        auto opened = TerrainStore::open(file);
        REQUIRE_FALSE(opened);
        CHECK(opened.error().code == ws::ErrorCode::Unsupported);
    }
}

TEST_CASE("terrain store detects damaged chunks", "[terrain_store]") {
    const ws::testing::TempDir dir{"terrain_store_damage"};
    const auto file = dir.path() / "planet.wsterrain";
    const auto key = key_at(12, 1, 2, 3);
    auto store = unwrap(TerrainStore::create(file, first_planet()));
    REQUIRE(store.put_chunk(surface_chunk(key)));

    SECTION("damaged data") {
        REQUIRE(raw(file).execute("UPDATE chunks SET data = CAST(substr(data, 1, 44) || "
                                  "zeroblob(length(data) - 44) AS BLOB)"));
        auto got = store.get_chunk(key);
        REQUIRE_FALSE(got);
        CHECK(got.error().code == ws::ErrorCode::Corrupt);
    }
    SECTION("row disagrees with its data") {
        REQUIRE(raw(file).execute("UPDATE chunks SET generator = generator + 1"));
        auto got = store.get_chunk(key);
        REQUIRE_FALSE(got);
        CHECK(got.error().code == ws::ErrorCode::Corrupt);
    }
}

TEST_CASE("terrain store is safe to share between threads", "[terrain_store]") {
    auto store = memory_store();
    std::atomic<int> failures{0};
    std::vector<std::jthread> workers;
    workers.reserve(4);
    for (std::uint64_t t = 0; t < 4; ++t) {
        workers.emplace_back([&store, &failures, t] {
            for (std::uint64_t i = 0; i < 50; ++i) {
                const auto key = key_at(12, t, i, 0);
                if (!store.put_chunk(rock_chunk(key, i))) {
                    ++failures;
                }
                auto got = store.get_chunk(key);
                if (!got || !got->has_value()) {
                    ++failures;
                }
            }
        });
    }
    workers.clear();
    CHECK(failures == 0);
    CHECK(unwrap(store.stats()).chunk_count == 200);
}
