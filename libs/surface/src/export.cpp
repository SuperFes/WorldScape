#include <ws/surface/export.hpp>

#include <ws/core/bytes.hpp>
#include <ws/dmath/math.hpp>

#include <bit>
#include <cmath>
#include <format>
#include <map>
#include <string>
#include <tuple>

namespace ws::surface {

using dmath::Vec3;

namespace {

struct VertexKey {
    std::uint64_t x = 0;
    std::uint64_t y = 0;
    std::uint64_t z = 0;
    mesh::MaterialId material = 0;
    friend auto operator<=>(const VertexKey&, const VertexKey&) = default;
};

// Patches' shown faces over one set of vertices.
struct Joined {
    std::map<VertexKey, std::uint32_t> index;
    std::vector<VertexKey> vertices;
    std::vector<std::array<std::uint32_t, 3>> faces;
    std::size_t shared = 0;

    void add(const mesh::TriangleMesh& m, mesh::MaterialId cap) {
        // Within a patch a shared corner is already one vertex, so each is counted once.
        std::map<std::uint32_t, bool> seen;
        for (const mesh::Triangle& t : m.triangles) {
            if (t.material == cap) {
                continue;
            }
            std::array<std::uint32_t, 3> face{};
            for (std::size_t k = 0; k < 3; ++k) {
                const std::uint32_t c = t.corners.at(k);
                face.at(k) =
                    vertex(m.positions.at(c), t.material, seen.try_emplace(c, true).second);
            }
            faces.push_back(face);
        }
    }

    std::uint32_t vertex(const Vec3& p, mesh::MaterialId material, bool first_in_patch) {
        const VertexKey key{.x = std::bit_cast<std::uint64_t>(p.x),
                            .y = std::bit_cast<std::uint64_t>(p.y),
                            .z = std::bit_cast<std::uint64_t>(p.z),
                            .material = material};
        const auto [at, added] =
            index.try_emplace(key, static_cast<std::uint32_t>(vertices.size()));
        if (added) {
            vertices.push_back(key);
        } else if (first_in_patch) {
            ++shared;
        }
        return at->second;
    }
};

} // namespace

Result<Exported> export_ply(std::span<const mesh::TriangleMesh> patches, const Vec3& origin,
                            mesh::MaterialId cap, const Palette& palette) {
    const double distance = dmath::length(origin);
    if (!(distance > 0.0) || !std::isfinite(distance)) {
        return make_error(ErrorCode::InvalidArgument,
                          "an export's origin must lie away from the planet's centre");
    }
    const Vec3 up = origin * (1.0 / distance);
    const Vec3 pole = std::abs(up.z) < 0.9 ? Vec3{.z = 1.0} : Vec3{.x = 1.0};
    const Vec3 east = dmath::normalized(dmath::cross(pole, up));
    const Vec3 north = dmath::cross(up, east);

    Joined joined;
    for (const mesh::TriangleMesh& m : patches) {
        joined.add(m, cap);
    }
    const std::vector<VertexKey>& vertices = joined.vertices;
    const std::vector<std::array<std::uint32_t, 3>>& faces = joined.faces;

    const std::string header = std::format("ply\nformat binary_little_endian 1.0\n"
                                           "comment WorldScape ground\n"
                                           "element vertex {}\n"
                                           "property float x\nproperty float y\nproperty float z\n"
                                           "property uchar red\nproperty uchar green\n"
                                           "property uchar blue\n"
                                           "element face {}\n"
                                           "property list uchar int vertex_indices\n"
                                           "end_header\n",
                                           vertices.size(), faces.size());
    ByteWriter out;
    for (const char ch : header) {
        out.write(static_cast<std::uint8_t>(ch));
    }
    for (const VertexKey& v : vertices) {
        const Vec3 p{.x = std::bit_cast<double>(v.x),
                     .y = std::bit_cast<double>(v.y),
                     .z = std::bit_cast<double>(v.z)};
        const Vec3 d = p - origin;
        for (const double coordinate :
             {dmath::dot(d, east), dmath::dot(d, north), dmath::dot(d, up)}) {
            out.write(std::bit_cast<std::uint32_t>(static_cast<float>(coordinate)));
        }
        for (const std::uint8_t channel : palette(v.material)) {
            out.write(channel);
        }
    }
    for (const auto& f : faces) {
        out.write(std::uint8_t{3});
        for (const std::uint32_t c : f) {
            out.write(static_cast<std::int32_t>(c));
        }
    }
    return Exported{.ply = std::move(out).take(),
                    .vertices = vertices.size(),
                    .triangles = faces.size(),
                    .joined = joined.shared};
}

} // namespace ws::surface
