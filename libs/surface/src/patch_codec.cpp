#include <ws/surface/patch_codec.hpp>

#include <ws/core/bytes.hpp>

#include <array>
#include <bit>
#include <cstdint>
#include <format>
#include <utility>

namespace ws::surface {

namespace {

constexpr std::uint32_t magic = 0x31505357; // "WSP1"
constexpr std::uint8_t format = 2;
constexpr std::size_t vertex_bytes = 3 * sizeof(std::uint64_t);
constexpr std::size_t triangle_bytes = (3 * sizeof(std::uint32_t)) + sizeof(std::uint16_t);

constexpr std::size_t header_bytes =
    sizeof(std::uint32_t) + sizeof(std::uint8_t) + sizeof(std::uint32_t);
constexpr std::size_t count_bytes = sizeof(std::uint8_t) + (2 * sizeof(std::uint32_t));

} // namespace

Result<std::vector<std::byte>> encode_patch(const Patch& patch, zstd::Compressor& compressor) {
    const mesh::TriangleMesh& mesh = patch.ground;
    if (mesh.positions.size() > max_patch_elements || mesh.triangles.size() > max_patch_elements) {
        return make_error(
            ErrorCode::OutOfRange,
            std::format("a patch of {} vertices and {} triangles is too large to store",
                        mesh.positions.size(), mesh.triangles.size()));
    }
    ByteWriter body;
    body.write(patch.solid_corners);
    body.write(static_cast<std::uint32_t>(mesh.positions.size()));
    body.write(static_cast<std::uint32_t>(mesh.triangles.size()));
    for (const dmath::Vec3& p : mesh.positions) {
        for (const double v : {p.x, p.y, p.z}) {
            body.write(std::bit_cast<std::uint64_t>(v));
        }
    }
    for (const mesh::Triangle& t : mesh.triangles) {
        for (const std::uint32_t c : t.corners) {
            body.write(c);
        }
        body.write(t.material);
    }
    auto packed = compressor.compress(body.view());
    if (!packed) {
        return std::unexpected{std::move(packed.error())};
    }
    ByteWriter out;
    out.write(magic);
    out.write(format);
    out.write(static_cast<std::uint32_t>(body.size()));
    out.write_bytes(*packed);
    return std::move(out).take();
}

Result<Patch> decode_patch(std::span<const std::byte> data, zstd::Decompressor& decompressor) {
    // Every read below is of bytes already counted, so cannot fail.
    if (data.size() < header_bytes) {
        return make_error(ErrorCode::Parse, "stored patch is cut short in its header");
    }
    ByteReader header{data};
    const auto m = header.read<std::uint32_t>().value_or(0);
    const auto f = header.read<std::uint8_t>().value_or(0);
    const auto size = header.read<std::uint32_t>().value_or(0);
    if (m != magic || f != format) {
        return make_error(ErrorCode::Unsupported,
                          std::format("stored patch has magic {:#x} format {}", m, f));
    }
    constexpr std::size_t most =
        count_bytes + (max_patch_elements * (vertex_bytes + triangle_bytes));
    if (size < count_bytes || size > most) {
        return make_error(ErrorCode::Parse,
                          std::format("stored patch claims {} bytes, which no patch holds", size));
    }
    auto body = decompressor.decompress(data.subspan(header_bytes), size);
    if (!body) {
        return std::unexpected{std::move(body.error())};
    }
    ByteReader r{*body};
    const auto corners = r.read<mesh::CornerMask>().value_or(0);
    const auto vertices = r.read<std::uint32_t>().value_or(0);
    const auto triangles = r.read<std::uint32_t>().value_or(0);
    if (vertices > max_patch_elements || triangles > max_patch_elements ||
        r.remaining() !=
            (std::size_t{vertices} * vertex_bytes) + (std::size_t{triangles} * triangle_bytes)) {
        return make_error(ErrorCode::Parse,
                          std::format("stored patch of {} vertices and {} triangles holds {} bytes",
                                      vertices, triangles, r.remaining()));
    }
    Patch patch{.ground = {}, .solid_corners = corners};
    mesh::TriangleMesh& out = patch.ground;
    out.positions.reserve(vertices);
    out.triangles.reserve(triangles);
    for (std::uint32_t k = 0; k < vertices; ++k) {
        std::array<double, 3> p{};
        for (double& v : p) {
            v = std::bit_cast<double>(r.read<std::uint64_t>().value_or(0));
        }
        out.positions.push_back({.x = p[0], .y = p[1], .z = p[2]});
    }
    for (std::uint32_t k = 0; k < triangles; ++k) {
        mesh::Triangle t;
        for (std::uint32_t& c : t.corners) {
            c = r.read<std::uint32_t>().value_or(0);
        }
        t.material = r.read<std::uint16_t>().value_or(0);
        out.triangles.push_back(t);
    }
    if (auto valid = mesh::validate(out); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return patch;
}

} // namespace ws::surface
