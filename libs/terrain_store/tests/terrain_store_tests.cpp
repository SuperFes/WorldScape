#include <ws/terrain_store/terrain_store.hpp>

#include <ws/sqlite/sqlite.hpp>
#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <atomic>
#include <cstdint>
#include <format>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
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

// A box given in metres from the root's minimum corner, which every cell boundary is aligned to.
spatial::WorldBox box_m(const TerrainStore& store, double x0, double y0, double z0, double x1,
                        double y1, double z1) {
    const auto origin = store.planet().frame.root_box().min;
    auto at = [&origin](double x, double y, double z) {
        return origin + unwrap(spatial::offset_from_metres({.x = x, .y = y, .z = z}));
    };
    return {.min = at(x0, y0, z0), .max = at(x1, y1, z1)};
}

std::vector<std::byte> payload_of(std::initializer_list<std::uint8_t> bytes) {
    std::vector<std::byte> out;
    out.reserve(bytes.size());
    for (const auto b : bytes) {
        out.push_back(static_cast<std::byte>(b));
    }
    return out;
}

ws::terrain_store::EditRequest edit_in(spatial::WorldBox bounds) {
    return {.author = 0, .kind = 0, .bounds = bounds, .payload = {}};
}

std::vector<std::uint64_t> sequences(const std::vector<ws::terrain_store::EditRecord>& edits) {
    std::vector<std::uint64_t> out;
    out.reserve(edits.size());
    for (const auto& e : edits) {
        out.push_back(e.sequence);
    }
    return out;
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
    CHECK(stats.edit_count == 0);
    CHECK_THAT(store.describe(),
               Catch::Matchers::ContainsSubstring(std::format(
                   "schema v{}, 0 chunks, 0 patches, 0 edits", ws::terrain_store::schema_version)));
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

TEST_CASE("another connection to a store sees what each writes", "[terrain_store]") {
    const ws::testing::TempDir dir{"terrain_store_connect"};
    auto store = unwrap(TerrainStore::create(dir.path() / "planet.wsterrain", first_planet()));
    auto other = unwrap(store.connect());
    CHECK(other.planet() == store.planet());
    const auto key = key_at(12, 7, 8, 9);
    REQUIRE(other.put_chunk(surface_chunk(key)));
    CHECK(unwrap(unwrap(store.get_chunk(key))) == surface_chunk(key));
    const auto sequence = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2))));
    CHECK(unwrap(other.latest_edit_sequence()) == sequence);

    // A store in memory is reached through its one connection alone.
    CHECK(memory_store().connect().error().code == ws::ErrorCode::Unsupported);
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

TEST_CASE("terrain store appends and reads back edits", "[terrain_store][edits]") {
    auto store = memory_store();
    CHECK(unwrap(store.latest_edit_sequence()) == 0);
    CHECK_FALSE(unwrap(store.get_edit(1)).has_value());

    const ws::terrain_store::EditRequest request{.author = 42,
                                                 .kind = 3,
                                                 .bounds = box_m(store, 1, 1, 1, 2, 2, 2),
                                                 .payload = payload_of({1, 2, 3})};
    CHECK(unwrap(store.append_edit(request)) == 1);
    CHECK(unwrap(store.append_edit(request)) == 2);
    CHECK(unwrap(store.latest_edit_sequence()) == 2);
    CHECK(unwrap(store.stats()).edit_count == 2);

    const auto edit = unwrap(unwrap(store.get_edit(2)));
    CHECK(edit.sequence == 2);
    CHECK(edit.author == 42);
    CHECK(edit.kind == 3);
    CHECK(edit.bounds == request.bounds);
    CHECK(edit.payload == request.payload);
    CHECK(edit.recorded_at_ms > 0);
    CHECK_FALSE(unwrap(store.get_edit(0)).has_value());
    CHECK_FALSE(unwrap(store.get_edit(3)).has_value());
}

TEST_CASE("terrain store refuses edits it cannot place", "[terrain_store][edits]") {
    auto store = memory_store();
    auto code_of = [&store](const ws::terrain_store::EditRequest& request) {
        auto result = store.append_edit(request);
        REQUIRE_FALSE(result);
        return result.error().code;
    };
    CHECK(code_of(edit_in(box_m(store, 1, 1, 1, 1, 2, 2))) == ws::ErrorCode::InvalidArgument);
    CHECK(code_of(edit_in(box_m(store, -10, 0, 0, -1, 1, 1))) == ws::ErrorCode::OutOfRange);
    CHECK(code_of({.author = 0,
                   .kind = 0,
                   .bounds = box_m(store, 1, 1, 1, 2, 2, 2),
                   .payload = std::vector<std::byte>(ws::terrain_store::max_edit_payload + 1)}) ==
          ws::ErrorCode::InvalidArgument);
    CHECK(unwrap(store.latest_edit_sequence()) == 0);
}

TEST_CASE("terrain store finds exactly the edits that reach a chunk", "[terrain_store][edits]") {
    auto store = memory_store();
    const auto& layout = store.layout();
    const auto chunk_at_m = [&](double x, double y, double z, std::uint8_t depth) {
        return unwrap(layout.chunk_at(box_m(store, x, y, z, x + 1, y + 1, z + 1).min, depth));
    };
    // Finest chunks are 8 m and the next depth up 16 m, all aligned to the root's corner.
    const auto small = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2))));
    // Spans three 8 m chunks along x but only two 16 m cells, so it is indexed one depth up.
    const auto wide = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 17, 2, 2))));
    // Covers much of the planet, so it is indexed near the root.
    const auto huge =
        unwrap(store.append_edit(edit_in(box_m(store, 0, 0, 0, 20000, 20000, 20000))));

    const auto first = chunk_at_m(0, 0, 0, 12);
    CHECK(sequences(unwrap(store.edits_affecting(first, 0))) == std::vector{small, wide, huge});
    CHECK(sequences(unwrap(store.edits_affecting(first, small))) == std::vector{wide, huge});
    CHECK(unwrap(store.edits_affecting(first, huge)).empty());

    // In the index cell of the wide edit but beyond its bounds.
    CHECK(sequences(unwrap(store.edits_affecting(chunk_at_m(24, 0, 0, 12), 0))) ==
          std::vector{huge});
    CHECK(sequences(unwrap(store.edits_affecting(chunk_at_m(16, 0, 0, 12), 0))) ==
          std::vector{wide, huge});

    // A coarse chunk sees the edits of every chunk inside it.
    CHECK(sequences(unwrap(store.edits_affecting(chunk_at_m(0, 0, 0, 8), 0))) ==
          std::vector{small, wide, huge});
    CHECK(sequences(unwrap(store.edits_affecting(spatial::CellKey::root(), 0))) ==
          std::vector{small, wide, huge});

    // Far from everything but the huge edit.
    CHECK(sequences(unwrap(store.edits_affecting(chunk_at_m(30000, 30000, 30000, 12), 0))).empty());

    CHECK_FALSE(store.edits_affecting(key_at(13, 0, 0, 0), 0));
}

TEST_CASE("terrain store finds exactly the edits that overlap a region", "[terrain_store][edits]") {
    auto store = memory_store();
    const auto small = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2))));
    const auto wide = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 17, 2, 2))));
    const auto far = unwrap(store.append_edit(edit_in(box_m(store, 500, 500, 500, 501, 501, 501))));
    const auto huge =
        unwrap(store.append_edit(edit_in(box_m(store, 0, 0, 0, 20000, 20000, 20000))));

    // A small region next to the small edit, off any cell boundary.
    CHECK(sequences(unwrap(store.edits_overlapping(box_m(store, 1.5, 1.5, 1.5, 3, 3, 3), 0))) ==
          std::vector{small, wide, huge});
    CHECK(sequences(unwrap(store.edits_overlapping(box_m(store, 2.5, 2.5, 2.5, 3, 3, 3), 0))) ==
          std::vector{huge});
    // A region spanning many cells finds small edits inside it.
    CHECK(sequences(unwrap(store.edits_overlapping(box_m(store, 0, 0, 0, 600, 600, 600), 0))) ==
          std::vector{small, wide, far, huge});
    CHECK(sequences(unwrap(store.edits_overlapping(box_m(store, 0, 0, 0, 600, 600, 600), wide))) ==
          std::vector{far, huge});
    // Outside the planet's octree.
    CHECK(unwrap(store.edits_overlapping(box_m(store, -50, -50, -50, -40, -40, -40), 0)).empty());

    // A chunk's own bounds find what edits_affecting() does.
    const auto& layout = store.layout();
    for (const std::uint8_t depth : {std::uint8_t{6}, std::uint8_t{10}, std::uint8_t{12}}) {
        for (const double x : {0.0, 9.0, 300.0, 500.0}) {
            const auto key =
                unwrap(layout.chunk_at(box_m(store, x, x, x, x + 1, x + 1, x + 1).min, depth));
            CHECK(sequences(unwrap(store.edits_overlapping(layout.frame().bounds(key), 0))) ==
                  sequences(unwrap(store.edits_affecting(key, 0))));
        }
    }

    // Headers name the same edits, with the kind and bounds their records hold.
    for (const std::uint64_t after : {std::uint64_t{0}, wide}) {
        const auto region = box_m(store, 0, 0, 0, 600, 600, 600);
        const auto records = unwrap(store.edits_overlapping(region, after));
        const auto headers = unwrap(store.edit_headers_overlapping(region, after));
        REQUIRE(headers.size() == records.size());
        for (std::size_t i = 0; i < headers.size(); ++i) {
            CHECK(headers[i] == ws::terrain_store::EditHeader{.sequence = records[i].sequence,
                                                              .kind = records[i].kind,
                                                              .bounds = records[i].bounds});
        }
    }
    CHECK(unwrap(store.edit_headers_overlapping(box_m(store, -50, -50, -50, -40, -40, -40), 0))
              .empty());
}

TEST_CASE("terrain store commits a batch whole or not at all", "[terrain_store][edits]") {
    auto store = memory_store();
    const auto first = unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2))));

    const auto sequences =
        unwrap(store.commit({.edits = {edit_in(box_m(store, 3, 3, 3, 4, 4, 4)),
                                       edit_in(box_m(store, 5, 5, 5, 6, 6, 6))},
                             .data = {{.name = "generation", .data = payload_of({1, 2})}}}));
    CHECK(sequences == std::vector<std::uint64_t>{first + 1, first + 2});
    CHECK(unwrap(store.get_planet_data("generation")) == payload_of({1, 2}));

    // The second edit is refused, so neither it, the first, nor the data is kept.
    CHECK(store
              .commit({.edits = {edit_in(box_m(store, 7, 7, 7, 8, 8, 8)),
                                 edit_in(box_m(store, 9, 9, 9, 9, 9, 9))},
                       .data = {{.name = "generation", .data = payload_of({3})}}})
              .error()
              .code == ws::ErrorCode::InvalidArgument);
    CHECK(unwrap(store.latest_edit_sequence()) == first + 2);
    CHECK(unwrap(store.get_planet_data("generation")) == payload_of({1, 2}));
    CHECK(store.commit({.edits = {}, .data = {{.name = "Bad Name", .data = {}}}}).error().code ==
          ws::ErrorCode::InvalidArgument);

    CHECK(unwrap(store.commit({})).empty());
}

TEST_CASE("terrain store never reuses an edit sequence", "[terrain_store][edits]") {
    const ws::testing::TempDir dir{"terrain_store_sequence"};
    const auto file = dir.path() / "planet.wsterrain";
    {
        auto store = unwrap(TerrainStore::create(file, first_planet()));
        for (int i = 0; i < 3; ++i) {
            REQUIRE(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2))));
        }
    }
    REQUIRE(raw(file).execute("DELETE FROM edits WHERE sequence = 3"));

    auto store = unwrap(TerrainStore::open(file));
    CHECK(unwrap(store.latest_edit_sequence()) == 3);
    CHECK(unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2)))) == 4);
    CHECK(unwrap(store.stats()).edit_count == 3);
}

TEST_CASE("terrain store migrates a schema v1 file", "[terrain_store][migration]") {
    const ws::testing::TempDir dir{"terrain_store_migrate"};
    const auto file = dir.path() / "planet.wsterrain";
    {
        // What schema v1 wrote: the planet and chunks, no edit log.
        auto db = unwrap(ws::sqlite::Database::open(file));
        REQUIRE(db.execute(R"sql(
            PRAGMA application_id = 1465078866;
            CREATE TABLE planet (
                id INTEGER PRIMARY KEY CHECK (id = 1), centre_x INTEGER NOT NULL,
                centre_y INTEGER NOT NULL, centre_z INTEGER NOT NULL,
                root_exponent INTEGER NOT NULL, leaf_depth INTEGER NOT NULL,
                chunk_log2 INTEGER NOT NULL, seed INTEGER NOT NULL) STRICT;
            CREATE TABLE chunks (
                key BLOB PRIMARY KEY CHECK (length(key) = 16), generator INTEGER NOT NULL,
                edit_sequence INTEGER NOT NULL, data BLOB NOT NULL) STRICT;
            INSERT INTO planet VALUES (1, 0, 0, 0, 31, 17, 5, 7);
        )sql"));
        REQUIRE(db.set_user_version(1));
    }

    auto store = unwrap(TerrainStore::open(file));
    CHECK(unwrap(store.stats()).schema_version == ws::terrain_store::schema_version);
    CHECK(store.planet().seed == 7);
    CHECK(store.planet().frame == first_planet().frame);
    CHECK(unwrap(store.append_edit(edit_in(box_m(store, 1, 1, 1, 2, 2, 2)))) == 1);
    const std::vector<std::byte> blob{std::byte{1}, std::byte{2}};
    REQUIRE(store.put_planet_data("fields", blob));
    CHECK(unwrap(store.get_planet_data("fields")) == blob);
    REQUIRE(store.put_patch({.key = key_at(10, 1, 2, 3), .recipe = 1, .data = blob}));
    CHECK(unwrap(store.stats()).patch_count == 1);
}

TEST_CASE("patches are kept by cell", "[terrain_store][patch]") {
    auto store = unwrap(TerrainStore::create_in_memory(first_planet()));
    const auto key = key_at(12, 100, 200, 300);
    CHECK(unwrap(store.get_patch(key)) == std::nullopt);
    // The recipe keeps all 64 bits, the high one included.
    const ws::terrain_store::StoredPatch first{.key = key,
                                               .recipe = 0xF00DCAFE12345678ULL,
                                               .edit_sequence = 9,
                                               .data = std::vector<std::byte>(5000, std::byte{3})};
    REQUIRE(store.put_patch(first));
    CHECK(unwrap(store.get_patch(key)) == first);
    // A put replaces.
    ws::terrain_store::StoredPatch second = first;
    second.recipe = 2;
    second.edit_sequence = 10;
    second.data = {std::byte{1}};
    REQUIRE(store.put_patch(second));
    CHECK(unwrap(store.get_patch(key)) == second);
    CHECK(unwrap(store.stats()).patch_count == 1);
    // Separate from chunks under the same key.
    CHECK(unwrap(store.get_chunk(key)) == std::nullopt);
    CHECK(unwrap(store.erase_patch(key)));
    CHECK_FALSE(unwrap(store.erase_patch(key)));
    CHECK(unwrap(store.get_patch(key)) == std::nullopt);
}

TEST_CASE("patches finer than the planet's leaves are refused", "[terrain_store][patch]") {
    auto store = unwrap(TerrainStore::create_in_memory(first_planet()));
    const std::uint8_t deeper = store.planet().frame.leaf_depth() + 1;
    CHECK_FALSE(store.put_patch({.key = key_at(deeper, 0, 0, 0), .recipe = 1}));
    CHECK_FALSE(store.put_patch(
        {.key = key_at(4, 0, 0, 0), .recipe = 1, .edit_sequence = std::uint64_t{1} << 63U}));
}

TEST_CASE("planet data is kept by name", "[terrain_store]") {
    auto store = unwrap(TerrainStore::create_in_memory(first_planet()));
    const std::vector<std::byte> first(1000, std::byte{7});
    const std::vector<std::byte> second{std::byte{1}, std::byte{2}, std::byte{3}};
    CHECK(unwrap(store.get_planet_data("planet.fields")) == std::nullopt);
    REQUIRE(store.put_planet_data("planet.fields", first));
    REQUIRE(store.put_planet_data("climate", second));
    CHECK(unwrap(store.get_planet_data("planet.fields")) == first);
    CHECK(unwrap(store.get_planet_data("climate")) == second);
    REQUIRE(store.put_planet_data("planet.fields", second));
    CHECK(unwrap(store.get_planet_data("planet.fields")) == second);
    REQUIRE(store.put_planet_data("empty", {}));
    CHECK(unwrap(store.get_planet_data("empty")) == std::vector<std::byte>{});
}

TEST_CASE("planet data names are restricted", "[terrain_store]") {
    auto store = unwrap(TerrainStore::create_in_memory(first_planet()));
    const std::vector<std::byte> blob{std::byte{1}};
    const std::string too_long(65, 'a');
    for (const std::string_view name :
         {std::string_view{}, std::string_view{"Fields"}, std::string_view{"a b"},
          std::string_view{"x;DROP"}, std::string_view{too_long}}) {
        INFO("name '" << name << "'");
        CHECK(store.put_planet_data(name, blob).error().code == ws::ErrorCode::InvalidArgument);
        CHECK(store.get_planet_data(name).error().code == ws::ErrorCode::InvalidArgument);
    }
    CHECK(store.put_planet_data(std::string(64, 'a'), blob));
    CHECK(store.put_planet_data("tectonics.v1-final_0", blob));
}

TEST_CASE("planet data survives reopening", "[terrain_store]") {
    const ws::testing::TempDir dir{"terrain_store_planet_data"};
    const auto file = dir.path() / "planet.wsterrain";
    const std::vector<std::byte> blob(70'000, std::byte{0x5A});
    {
        auto store = unwrap(TerrainStore::create(file, first_planet()));
        REQUIRE(store.put_planet_data("planet.fields", blob));
    }
    auto store = unwrap(TerrainStore::open(file));
    CHECK(unwrap(store.get_planet_data("planet.fields")) == blob);
}

TEST_CASE("level-of-detail groups are kept by level and cell", "[terrain_store][lod]") {
    auto store = unwrap(TerrainStore::create_in_memory(first_planet()));
    const std::array<std::int64_t, 3> cell{-7, 0, 123456789012};
    CHECK(unwrap(store.get_lod_group(3, cell)) == std::nullopt);
    const ws::terrain_store::StoredLodGroup first{.level = 3,
                                                  .cell = cell,
                                                  .recipe = 0xF00DCAFE12345678ULL,
                                                  .edit_sequence = 4,
                                                  .data =
                                                      std::vector<std::byte>(700, std::byte{9})};
    REQUIRE(store.put_lod_group(first));
    CHECK(unwrap(store.get_lod_group(3, cell)) == first);
    // Another level, or a neighbouring cell, is another group.
    CHECK(unwrap(store.get_lod_group(4, cell)) == std::nullopt);
    CHECK(unwrap(store.get_lod_group(3, {-6, 0, 123456789012})) == std::nullopt);
    ws::terrain_store::StoredLodGroup second = first;
    second.edit_sequence = 5;
    second.data = {std::byte{1}};
    REQUIRE(store.put_lod_group(second));
    CHECK(unwrap(store.get_lod_group(3, cell)) == second);
}
