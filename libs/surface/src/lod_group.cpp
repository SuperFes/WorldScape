#include <ws/surface/lod_group.hpp>

#include <ws/core/bytes.hpp>
#include <ws/dmath/hash.hpp>

#include <bit>
#include <format>
#include <limits>
#include <utility>

namespace ws::surface {

namespace {

constexpr std::uint32_t magic = 0x31474C57; // "WLG1"
constexpr std::uint8_t format = 1;
constexpr std::size_t header_bytes =
    sizeof(std::uint32_t) + sizeof(std::uint8_t) + sizeof(std::uint32_t);
// Clusters are small: vertex indices fit a byte.
constexpr std::size_t max_cluster_vertices = 256;
constexpr std::size_t max_cluster_triangles = 512;
constexpr std::size_t cluster_bytes_most =
    (2 * sizeof(std::uint16_t)) + (max_cluster_vertices * 24) + (max_cluster_triangles * 5);
constexpr std::size_t body_bytes_most =
    256 + (max_lod_group_clusters * (sizeof(std::uint32_t) * 2 + 24)) +
    (max_lod_group_clusters * cluster_bytes_most);

std::uint64_t bits(double v) noexcept {
    return std::bit_cast<std::uint64_t>(v);
}

void write_vec(ByteWriter& out, const dmath::Vec3& v) {
    out.write(bits(v.x));
    out.write(bits(v.y));
    out.write(bits(v.z));
}

// Reads in sequence, remembering whether any read ran past the end so callers check once.
class Reader {
public:
    explicit Reader(std::span<const std::byte> data) : reader_(data) {}

    template <typename T>
    T take() {
        auto v = reader_.read<T>();
        if (!v) {
            ok_ = false;
            return T{};
        }
        return *v;
    }
    double real() { return std::bit_cast<double>(take<std::uint64_t>()); }
    dmath::Vec3 vec() {
        const double x = real();
        const double y = real();
        const double z = real();
        return {.x = x, .y = y, .z = z};
    }
    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] std::size_t remaining() const noexcept { return reader_.remaining(); }

private:
    ByteReader reader_;
    bool ok_ = true;
};

void write_cluster(ByteWriter& out, const mesh::TriangleMesh& mesh) {
    out.write(static_cast<std::uint16_t>(mesh.positions.size()));
    out.write(static_cast<std::uint16_t>(mesh.triangles.size()));
    for (const dmath::Vec3& p : mesh.positions) {
        write_vec(out, p);
    }
    for (const mesh::Triangle& t : mesh.triangles) {
        for (const std::uint32_t c : t.corners) {
            out.write(static_cast<std::uint8_t>(c));
        }
        out.write(t.material);
    }
}

Result<mesh::TriangleMesh> read_cluster(Reader& in) {
    const auto vertices = in.take<std::uint16_t>();
    const auto triangles = in.take<std::uint16_t>();
    if (!in.ok() || vertices > max_cluster_vertices || triangles > max_cluster_triangles ||
        in.remaining() < (std::size_t{vertices} * 24) + (std::size_t{triangles} * 5)) {
        return make_error(ErrorCode::Parse, "stored group has a damaged cluster");
    }
    mesh::TriangleMesh out;
    out.positions.reserve(vertices);
    out.triangles.reserve(triangles);
    for (std::uint16_t v = 0; v < vertices; ++v) {
        out.positions.push_back(in.vec());
    }
    for (std::uint16_t t = 0; t < triangles; ++t) {
        mesh::Triangle triangle;
        for (std::uint32_t& c : triangle.corners) {
            c = in.take<std::uint8_t>();
        }
        triangle.material = in.take<mesh::MaterialId>();
        out.triangles.push_back(triangle);
    }
    if (auto valid = mesh::validate(out); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return out;
}

Status check_sizes(const LodGroup& group) {
    if (group.members.size() > max_lod_group_clusters ||
        group.made.size() > max_lod_group_clusters) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("a group of {} members making {} clusters is too large",
                                      group.members.size(), group.made.size()));
    }
    for (const mesh::Cluster& c : group.made) {
        if (c.mesh.positions.size() > max_cluster_vertices ||
            c.mesh.triangles.size() > max_cluster_triangles) {
            return make_error(ErrorCode::OutOfRange,
                              std::format("a cluster of {} vertices and {} triangles is too large "
                                          "to store",
                                          c.mesh.positions.size(), c.mesh.triangles.size()));
        }
    }
    return {};
}

} // namespace

std::uint64_t hash_clusters(std::span<const mesh::Cluster> clusters) noexcept {
    std::uint64_t h = dmath::hash(0, clusters.size());
    const auto vec = [&h](const dmath::Vec3& v) {
        h = dmath::hash(h, bits(v.x), bits(v.y), bits(v.z));
    };
    for (const mesh::Cluster& c : clusters) {
        h = dmath::hash(h, c.mesh.positions.size(), c.mesh.triangles.size(), bits(c.error),
                        bits(c.bounds.radius));
        vec(c.bounds.centre);
        for (const dmath::Vec3& p : c.mesh.positions) {
            vec(p);
        }
        for (const mesh::Triangle& t : c.mesh.triangles) {
            h = dmath::hash(h, t.corners[0], t.corners[1], t.corners[2], t.material);
        }
    }
    return h;
}

Result<std::vector<std::byte>> encode_lod_group(const LodGroup& group,
                                                zstd::Compressor& compressor) {
    if (Status sizes = check_sizes(group); !sizes) {
        return std::unexpected{std::move(sizes).error()};
    }
    ByteWriter body;
    body.write(group.level);
    for (const std::int64_t c : group.cell) {
        body.write(c);
    }
    for (const std::int64_t c : {group.reach.min.x, group.reach.min.y, group.reach.min.z,
                                 group.reach.max.x, group.reach.max.y, group.reach.max.z}) {
        body.write(c);
    }
    body.write(group.inputs);
    body.write(static_cast<std::uint32_t>(group.members.size()));
    for (const ClusterRef& m : group.members) {
        body.write(m.level);
        for (const std::int64_t c : m.place) {
            body.write(c);
        }
        body.write(m.index);
    }
    body.write(static_cast<std::uint8_t>(group.simplified ? 1 : 0));
    body.write(bits(group.error));
    write_vec(body, group.bounds.centre);
    body.write(bits(group.bounds.radius));
    body.write(static_cast<std::uint32_t>(group.made.size()));
    for (const mesh::Cluster& c : group.made) {
        write_cluster(body, c.mesh);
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

Result<LodGroup> decode_lod_group(std::span<const std::byte> data,
                                  zstd::Decompressor& decompressor) {
    Reader header{data};
    const auto m = header.take<std::uint32_t>();
    const auto f = header.take<std::uint8_t>();
    const auto size = header.take<std::uint32_t>();
    if (!header.ok()) {
        return make_error(ErrorCode::Parse, "stored group is cut short in its header");
    }
    if (m != magic || f != format) {
        return make_error(ErrorCode::Unsupported,
                          std::format("stored group has magic {:#x} format {}", m, f));
    }
    if (size > body_bytes_most) {
        return make_error(ErrorCode::Parse,
                          std::format("stored group claims {} bytes, which no group holds", size));
    }
    auto body = decompressor.decompress(data.subspan(header_bytes), size);
    if (!body) {
        return std::unexpected{std::move(body.error())};
    }
    Reader in{*body};
    LodGroup out;
    out.level = in.take<std::uint32_t>();
    for (std::int64_t& c : out.cell) {
        c = in.take<std::int64_t>();
    }
    out.reach.min = {
        .x = in.take<std::int64_t>(), .y = in.take<std::int64_t>(), .z = in.take<std::int64_t>()};
    out.reach.max = {
        .x = in.take<std::int64_t>(), .y = in.take<std::int64_t>(), .z = in.take<std::int64_t>()};
    out.inputs = in.take<std::uint64_t>();
    const auto members = in.take<std::uint32_t>();
    if (!in.ok() || members > max_lod_group_clusters) {
        return make_error(ErrorCode::Parse, std::format("stored group has {} members", members));
    }
    out.members.reserve(members);
    for (std::uint32_t k = 0; k < members; ++k) {
        ClusterRef ref;
        ref.level = in.take<std::uint32_t>();
        for (std::int64_t& c : ref.place) {
            c = in.take<std::int64_t>();
        }
        ref.index = in.take<std::uint32_t>();
        out.members.push_back(ref);
    }
    const auto simplified = in.take<std::uint8_t>();
    out.simplified = simplified != 0;
    out.error = in.real();
    out.bounds.centre = in.vec();
    out.bounds.radius = in.real();
    const auto made = in.take<std::uint32_t>();
    if (!in.ok() || simplified > 1 || made > max_lod_group_clusters ||
        (!out.simplified && made != 0)) {
        return make_error(ErrorCode::Parse, "stored group is damaged");
    }
    for (std::uint32_t k = 0; k < made; ++k) {
        auto cluster = read_cluster(in);
        if (!cluster) {
            return std::unexpected{std::move(cluster).error()};
        }
        out.made.push_back(
            mesh::Cluster{.mesh = std::move(*cluster), .error = out.error, .bounds = out.bounds});
    }
    if (!in.ok() || in.remaining() != 0) {
        return make_error(ErrorCode::Parse, "stored group's length does not match its content");
    }
    return out;
}

} // namespace ws::surface
