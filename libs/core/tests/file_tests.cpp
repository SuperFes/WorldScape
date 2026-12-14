#include <ws/core/file.hpp>

#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <vector>

using ws::testing::unwrap;

TEST_CASE("files hold exactly the bytes written", "[core][file]") {
    const ws::testing::TempDir dir{"core_file"};
    const auto path = dir.path() / "bytes.bin";
    std::vector<std::byte> data(300);
    for (std::size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<std::byte>(i);
    }
    REQUIRE(ws::write_file(path, data));
    CHECK(unwrap(ws::read_file(path)) == data);

    REQUIRE(ws::write_file(path, std::vector<std::byte>{std::byte{7}}));
    CHECK(unwrap(ws::read_file(path)) == std::vector<std::byte>{std::byte{7}});

    REQUIRE(ws::write_file(path, {}));
    CHECK(unwrap(ws::read_file(path)).empty());
}

TEST_CASE("file errors are reported", "[core][file]") {
    const ws::testing::TempDir dir{"core_file_errors"};
    CHECK(ws::read_file(dir.path() / "missing").error().code == ws::ErrorCode::Io);
    CHECK(ws::write_file(dir.path() / "no" / "such" / "dir", {}).error().code == ws::ErrorCode::Io);
}
