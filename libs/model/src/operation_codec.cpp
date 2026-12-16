#include <ws/model/operation_codec.hpp>

#include "overloaded.hpp"

#include <ws/core/bytes.hpp>

#include <bit>
#include <format>
#include <memory>
#include <optional>

namespace ws::model {

using detail::Overloaded;

namespace {

enum class ShapeTag : std::uint8_t { Sphere = 0, Capsule = 1 };

void write_f64(ByteWriter& w, double v) {
    w.write(std::bit_cast<std::uint64_t>(v));
}

void write_vec(ByteWriter& w, const Vec3& v) {
    write_f64(w, v.x);
    write_f64(w, v.y);
    write_f64(w, v.z);
}

void write_shape(ByteWriter& w, const Shape& shape) {
    std::visit(Overloaded{
                   [&](const Sphere& s) {
                       w.write(static_cast<std::uint8_t>(ShapeTag::Sphere));
                       write_vec(w, s.centre);
                       write_f64(w, s.radius);
                   },
                   [&](const Capsule& c) {
                       w.write(static_cast<std::uint8_t>(ShapeTag::Capsule));
                       write_vec(w, c.a);
                       write_vec(w, c.b);
                       write_f64(w, c.radius);
                   },
               },
               shape);
}

// Reads in order, remembering the first failure; later reads then return zeros, so a decoder
// can read every field and check once.
class Reader {
public:
    explicit Reader(std::span<const std::byte> data) noexcept : reader_{data} {}

    template <typename T>
    T read() {
        auto v = reader_.read<T>();
        if (!v) {
            if (!error_) {
                error_ = std::move(v.error());
            }
            return T{};
        }
        return *v;
    }
    double f64() { return std::bit_cast<double>(read<std::uint64_t>()); }
    Vec3 vec() {
        const double x = f64();
        const double y = f64();
        const double z = f64();
        return Vec3{.x = x, .y = y, .z = z};
    }
    Shape shape() {
        switch (static_cast<ShapeTag>(read<std::uint8_t>())) {
        case ShapeTag::Sphere: {
            const Vec3 centre = vec();
            return Sphere{.centre = centre, .radius = f64()};
        }
        case ShapeTag::Capsule: {
            const Vec3 a = vec();
            const Vec3 b = vec();
            return Capsule{.a = a, .b = b, .radius = f64()};
        }
        }
        bad_tag_ = true;
        return Sphere{};
    }

    // Parse for running short, Corrupt for an unknown shape or bytes left over.
    [[nodiscard]] std::size_t remaining() const noexcept { return reader_.remaining(); }

    [[nodiscard]] Status finish() const {
        if (error_) {
            return std::unexpected{*error_};
        }
        if (bad_tag_) {
            return make_error(ErrorCode::Corrupt, "operation has an unknown shape");
        }
        if (!reader_.at_end()) {
            return make_error(ErrorCode::Corrupt, "operation payload has trailing bytes");
        }
        return {};
    }

private:
    ByteReader reader_;
    std::optional<Error> error_;
    bool bad_tag_ = false;
};

void write_ramp(ByteWriter& w, std::span<const RampStop> ramp) {
    w.write(static_cast<std::uint8_t>(ramp.size()));
    for (const RampStop& stop : ramp) {
        write_f64(w, stop.height);
        write_f64(w, stop.scale);
    }
}

void write_warp(ByteWriter& w, const Warp& warp) {
    w.write(warp.seed);
    write_f64(w, warp.amplitude);
    write_f64(w, warp.wavelength);
    w.write(static_cast<std::uint8_t>(warp.octaves));
}

// A vertex count, zero for no loop, then each vertex.
void write_loop(ByteWriter& w, const SurfaceLoop* loop) {
    if (loop == nullptr) {
        w.write(std::uint32_t{0});
        return;
    }
    const auto vertices = loop->vertices();
    w.write(static_cast<std::uint32_t>(vertices.size()));
    for (const SurfaceLoop::Vertex& v : vertices) {
        write_vec(w, v.direction);
        write_f64(w, v.width);
    }
}

// A vertex count, zero for no course, then each vertex.
void write_course(ByteWriter& w, const SurfacePath* course) {
    if (course == nullptr) {
        w.write(std::uint32_t{0});
        return;
    }
    const auto vertices = course->vertices();
    w.write(static_cast<std::uint32_t>(vertices.size()));
    for (const SurfacePath::Vertex& v : vertices) {
        write_vec(w, v.direction);
        write_f64(w, v.width);
    }
}

OperationKind write_body(ByteWriter& w, const Operation& op) {
    return std::visit(Overloaded{
                          [&](const ShapeOp& o) {
                              w.write(static_cast<std::uint8_t>(o.combine));
                              w.write(o.material);
                              write_f64(w, o.blend);
                              write_shape(w, o.shape);
                              return OperationKind::Boolean;
                          },
                          [&](const Displace& o) {
                              w.write(static_cast<std::uint8_t>(o.anchor));
                              w.write(static_cast<std::uint8_t>(o.pattern));
                              w.write(static_cast<std::uint8_t>(o.octaves));
                              w.write(o.seed);
                              write_f64(w, o.amplitude);
                              write_f64(w, o.wavelength);
                              write_f64(w, o.gain);
                              write_f64(w, o.reference_radius);
                              write_ramp(w, o.ramp);
                              write_warp(w, o.warp);
                              return OperationKind::Displace;
                          },
                          [&](const Paint& o) {
                              w.write(o.material);
                              write_shape(w, o.shape);
                              return OperationKind::Paint;
                          },
                          [&](const Uplift& o) {
                              write_f64(w, o.height);
                              write_f64(w, o.reference_radius);
                              write_f64(w, o.band);
                              write_loop(w, o.loop.get());
                              write_warp(w, o.warp);
                              return OperationKind::Uplift;
                          },
                          [&](const SurfacePaint& o) {
                              w.write(o.material);
                              w.write(static_cast<std::uint8_t>(o.octaves));
                              w.write(o.seed);
                              write_f64(w, o.depth);
                              write_f64(w, o.reference_radius);
                              write_f64(w, o.band);
                              write_f64(w, o.wavelength);
                              write_loop(w, o.loop.get());
                              write_course(w, o.course.get());
                              return OperationKind::SurfacePaint;
                          },
                          [&](const Valley& o) {
                              write_f64(w, o.reference_radius);
                              write_f64(w, o.top_radius);
                              const auto vertices = o.course->vertices();
                              w.write(static_cast<std::uint32_t>(vertices.size()));
                              for (std::size_t i = 0; i < vertices.size(); ++i) {
                                  const ValleySection& s = (*o.sections)[i];
                                  write_vec(w, vertices[i].direction);
                                  write_f64(w, vertices[i].width);
                                  write_f64(w, s.bed_radius);
                                  write_f64(w, s.floor);
                                  write_f64(w, s.rise);
                              }
                              return OperationKind::Valley;
                          },
                          [&](const Hollow& o) {
                              write_f64(w, o.reference_radius);
                              write_f64(w, o.band);
                              const auto vertices = o.course->vertices();
                              w.write(static_cast<std::uint32_t>(vertices.size()));
                              for (std::size_t i = 0; i < vertices.size(); ++i) {
                                  const HollowSection& s = (*o.sections)[i];
                                  write_vec(w, vertices[i].direction);
                                  write_f64(w, vertices[i].width);
                                  write_f64(w, s.depth);
                                  write_f64(w, s.floor);
                              }
                              return OperationKind::Hollow;
                          },
                          [&](const Erode& o) {
                              w.write(static_cast<std::uint8_t>(o.octaves));
                              w.write(o.seed);
                              for (const double v :
                                   {o.amplitude, o.wavelength, o.gain, o.full_slope, o.foot_height,
                                    o.peak_height, o.reference_radius}) {
                                  write_f64(w, v);
                              }
                              write_ramp(w, o.ramp);
                              return OperationKind::Erode;
                          },
                      },
                      op);
}

// A loop written by write_loop, null for none; the count is checked against the bytes left
// before anything is allocated for it.
Result<std::shared_ptr<const SurfaceLoop>> read_loop(Reader& r) {
    constexpr std::size_t vertex_bytes = 4 * sizeof(std::uint64_t);
    const auto count = r.read<std::uint32_t>();
    if (auto read = r.finish(); !read && read.error().code == ErrorCode::Parse) {
        return std::unexpected{std::move(read.error())};
    }
    if (count == 0) {
        return nullptr;
    }
    if (count > r.remaining() / vertex_bytes) {
        return make_error(ErrorCode::Parse, "surface loop is cut short");
    }
    std::vector<SurfaceLoop::Vertex> vertices;
    vertices.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const Vec3 direction = r.vec();
        vertices.push_back({.direction = direction, .width = r.f64()});
    }
    auto loop = SurfaceLoop::create(std::move(vertices));
    if (!loop) {
        return make_error(ErrorCode::Corrupt,
                          std::format("surface loop is not valid: {}", loop.error().message));
    }
    return std::make_shared<const SurfaceLoop>(std::move(*loop));
}

Warp read_warp(Reader& r) {
    Warp warp;
    warp.seed = r.read<std::uint64_t>();
    warp.amplitude = r.f64();
    warp.wavelength = r.f64();
    warp.octaves = r.read<std::uint8_t>();
    return warp;
}

// Everything but the version; uplifts from before warps were recorded have none.
Result<Uplift> decode_uplift(Reader& r, std::uint8_t version) {
    Uplift o;
    o.height = r.f64();
    o.reference_radius = r.f64();
    o.band = r.f64();
    auto loop = read_loop(r);
    if (!loop) {
        return std::unexpected{std::move(loop.error())};
    }
    if (*loop == nullptr) {
        return make_error(ErrorCode::Corrupt, "uplift has no loop");
    }
    o.loop = std::move(*loop);
    if (version >= 4) {
        o.warp = read_warp(r);
    }
    return o;
}

// A course written by write_course, null for none; the count is checked against the bytes left
// before anything is allocated for it.
Result<std::shared_ptr<const SurfacePath>> read_course(Reader& r) {
    constexpr std::size_t vertex_bytes = 4 * sizeof(std::uint64_t);
    const auto count = r.read<std::uint32_t>();
    if (auto read = r.finish(); !read && read.error().code == ErrorCode::Parse) {
        return std::unexpected{std::move(read.error())};
    }
    if (count == 0) {
        return nullptr;
    }
    if (count > r.remaining() / vertex_bytes) {
        return make_error(ErrorCode::Parse, "surface course is cut short");
    }
    std::vector<SurfacePath::Vertex> vertices;
    vertices.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const Vec3 direction = r.vec();
        vertices.push_back({.direction = direction, .width = r.f64()});
    }
    auto course = SurfacePath::create(std::move(vertices));
    if (!course) {
        return make_error(ErrorCode::Corrupt,
                          std::format("surface course is not valid: {}", course.error().message));
    }
    return std::make_shared<const SurfacePath>(std::move(*course));
}

Result<SurfacePaint> decode_surface_paint(Reader& r, std::uint8_t version) {
    SurfacePaint o;
    o.material = r.read<terrain::MaterialId>();
    o.octaves = r.read<std::uint8_t>();
    o.seed = r.read<std::uint64_t>();
    o.depth = r.f64();
    o.reference_radius = r.f64();
    o.band = r.f64();
    o.wavelength = r.f64();
    auto loop = read_loop(r);
    if (!loop) {
        return std::unexpected{std::move(loop.error())};
    }
    o.loop = std::move(*loop);
    if (version >= 3) {
        auto course = read_course(r);
        if (!course) {
            return std::unexpected{std::move(course.error())};
        }
        o.course = std::move(*course);
    }
    return o;
}

// The vertex count is checked against the bytes left before anything is allocated for them.
Result<Valley> decode_valley(Reader& r) {
    constexpr std::size_t vertex_bytes = 7 * sizeof(std::uint64_t);
    Valley o;
    o.reference_radius = r.f64();
    o.top_radius = r.f64();
    const auto count = r.read<std::uint32_t>();
    if (auto read = r.finish(); !read && read.error().code == ErrorCode::Parse) {
        return std::unexpected{std::move(read.error())};
    }
    if (count > r.remaining() / vertex_bytes) {
        return make_error(ErrorCode::Parse, "valley course is cut short");
    }
    std::vector<SurfacePath::Vertex> vertices;
    std::vector<ValleySection> sections;
    vertices.reserve(count);
    sections.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const Vec3 direction = r.vec();
        const double width = r.f64();
        vertices.push_back({.direction = direction, .width = width});
        const double bed = r.f64();
        const double floor = r.f64();
        sections.push_back({.bed_radius = bed, .floor = floor, .rise = r.f64()});
    }
    auto course = SurfacePath::create(std::move(vertices));
    if (!course) {
        return make_error(ErrorCode::Corrupt,
                          std::format("valley course is not valid: {}", course.error().message));
    }
    o.course = std::make_shared<const SurfacePath>(std::move(*course));
    o.sections = std::make_shared<const std::vector<ValleySection>>(std::move(sections));
    return o;
}

// The vertex count is checked against the bytes left before anything is allocated for them.
Result<std::vector<RampStop>> read_ramp(Reader& r) {
    const auto stops = r.read<std::uint8_t>();
    if (stops > max_ramp_stops) {
        return make_error(ErrorCode::Corrupt, "ramp has too many stops");
    }
    std::vector<RampStop> ramp(stops);
    for (RampStop& stop : ramp) {
        stop.height = r.f64();
        stop.scale = r.f64();
    }
    return ramp;
}

Result<Erode> decode_erode(Reader& r) {
    Erode o;
    o.octaves = r.read<std::uint8_t>();
    o.seed = r.read<std::uint64_t>();
    for (double* v : {&o.amplitude, &o.wavelength, &o.gain, &o.full_slope, &o.foot_height,
                      &o.peak_height, &o.reference_radius}) {
        *v = r.f64();
    }
    auto ramp = read_ramp(r);
    if (!ramp) {
        return std::unexpected{std::move(ramp.error())};
    }
    o.ramp = std::move(*ramp);
    return o;
}

Result<Hollow> decode_hollow(Reader& r) {
    constexpr std::size_t vertex_bytes = 6 * sizeof(std::uint64_t);
    Hollow o;
    o.reference_radius = r.f64();
    o.band = r.f64();
    const auto count = r.read<std::uint32_t>();
    if (auto read = r.finish(); !read && read.error().code == ErrorCode::Parse) {
        return std::unexpected{std::move(read.error())};
    }
    if (count > r.remaining() / vertex_bytes) {
        return make_error(ErrorCode::Parse, "hollow course is cut short");
    }
    std::vector<SurfacePath::Vertex> vertices;
    std::vector<HollowSection> sections;
    vertices.reserve(count);
    sections.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const Vec3 direction = r.vec();
        const double width = r.f64();
        vertices.push_back({.direction = direction, .width = width});
        const double depth = r.f64();
        sections.push_back({.depth = depth, .floor = r.f64()});
    }
    auto course = SurfacePath::create(std::move(vertices));
    if (!course) {
        return make_error(ErrorCode::Corrupt,
                          std::format("hollow course is not valid: {}", course.error().message));
    }
    o.course = std::make_shared<const SurfacePath>(std::move(*course));
    o.sections = std::make_shared<const std::vector<HollowSection>>(std::move(sections));
    return o;
}

} // namespace

Result<EncodedOperation> encode(const Operation& op) {
    if (!is_valid(op)) {
        return make_error(ErrorCode::InvalidArgument, "operation is not valid");
    }
    ByteWriter w;
    w.write(operation_format_version);
    const OperationKind kind = write_body(w, op);
    return EncodedOperation{.kind = kind, .payload = std::move(w).take()};
}

Result<Operation> decode(std::uint16_t kind, std::span<const std::byte> payload) {
    if (payload.empty()) {
        return make_error(ErrorCode::Parse, "operation payload is empty");
    }
    Reader r{payload};
    const auto version = r.read<std::uint8_t>();
    if (version < oldest_operation_format_version || version > operation_format_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("operation format version {}", version));
    }
    Operation op;
    switch (static_cast<OperationKind>(kind)) {
    case OperationKind::Boolean: {
        const auto combine = static_cast<Combine>(r.read<std::uint8_t>());
        const auto material = r.read<terrain::MaterialId>();
        const double blend = r.f64();
        op = ShapeOp{.shape = r.shape(), .combine = combine, .blend = blend, .material = material};
        break;
    }
    case OperationKind::Displace: {
        Displace d;
        d.anchor = static_cast<Anchor>(r.read<std::uint8_t>());
        d.pattern = static_cast<Pattern>(r.read<std::uint8_t>());
        d.octaves = r.read<std::uint8_t>();
        d.seed = r.read<std::uint64_t>();
        d.amplitude = r.f64();
        d.wavelength = r.f64();
        d.gain = r.f64();
        d.reference_radius = r.f64();
        auto ramp = read_ramp(r);
        if (!ramp) {
            return std::unexpected{std::move(ramp.error())};
        }
        d.ramp = std::move(*ramp);
        if (version >= 5) {
            d.warp = read_warp(r);
        }
        op = std::move(d);
        break;
    }
    case OperationKind::Paint: {
        const auto material = r.read<terrain::MaterialId>();
        op = Paint{.shape = r.shape(), .material = material};
        break;
    }
    case OperationKind::Uplift: {
        auto uplift = decode_uplift(r, version);
        if (!uplift) {
            return std::unexpected{std::move(uplift.error())};
        }
        op = std::move(*uplift);
        break;
    }
    case OperationKind::SurfacePaint: {
        auto paint = decode_surface_paint(r, version);
        if (!paint) {
            return std::unexpected{std::move(paint.error())};
        }
        op = std::move(*paint);
        break;
    }
    case OperationKind::Valley: {
        auto valley = decode_valley(r);
        if (!valley) {
            return std::unexpected{std::move(valley.error())};
        }
        op = std::move(*valley);
        break;
    }
    case OperationKind::Hollow: {
        auto hollow = decode_hollow(r);
        if (!hollow) {
            return std::unexpected{std::move(hollow.error())};
        }
        op = std::move(*hollow);
        break;
    }
    case OperationKind::Erode: {
        auto erode = decode_erode(r);
        if (!erode) {
            return std::unexpected{std::move(erode.error())};
        }
        op = std::move(*erode);
        break;
    }
    default:
        return make_error(ErrorCode::Unsupported, std::format("operation kind {}", kind));
    }
    if (auto read = r.finish(); !read) {
        return std::unexpected{std::move(read.error())};
    }
    if (!is_valid(op)) {
        return make_error(ErrorCode::Corrupt, "operation holds values no valid operation has");
    }
    return op;
}

} // namespace ws::model
