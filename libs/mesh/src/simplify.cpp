#include <ws/mesh/simplify.hpp>

#include <ws/core/unsafe.hpp>

#include <meshoptimizer.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace ws::mesh {

namespace {

// meshoptimizer measures in floats; positions relative to the mesh's own corner keep that
// accurate however far from the origin the mesh sits.
std::vector<float> local_positions(const TriangleMesh& mesh) {
    dmath::Vec3 low = mesh.positions.front();
    for (const dmath::Vec3& p : mesh.positions) {
        low = dmath::Vec3{
            .x = std::min(low.x, p.x), .y = std::min(low.y, p.y), .z = std::min(low.z, p.z)};
    }
    std::vector<float> out;
    out.reserve(mesh.positions.size() * 3);
    for (const dmath::Vec3& p : mesh.positions) {
        out.push_back(static_cast<float>(p.x - low.x));
        out.push_back(static_cast<float>(p.y - low.y));
        out.push_back(static_cast<float>(p.z - low.z));
    }
    return out;
}

struct Pass {
    std::vector<std::uint32_t> indices;
    float error = 0.0F;
};

Pass simplify_region(const std::vector<std::uint32_t>& indices, const std::vector<float>& positions,
                     std::size_t target_indices, float max_error) {
    Pass out;
    out.indices.resize(indices.size());
    // A region's border is where it meets another material or the mesh's own edge; locking it
    // keeps both fixed.
    constexpr unsigned options =
        meshopt_SimplifyLockBorder | meshopt_SimplifyErrorAbsolute | meshopt_SimplifySparse;
    WS_UNSAFE_BUFFER_BEGIN
    const std::size_t kept = meshopt_simplify(
        out.indices.data(), indices.data(), indices.size(), positions.data(), positions.size() / 3,
        sizeof(float) * 3, target_indices, max_error, options, &out.error);
    WS_UNSAFE_BUFFER_END
    out.indices.resize(kept);
    return out;
}

} // namespace

Result<Simplified> simplify(const TriangleMesh& mesh, const SimplifyOptions& options) {
    if (Status valid = validate(mesh); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (!std::isfinite(options.max_error) || options.max_error < 0.0) {
        return make_error(ErrorCode::InvalidArgument, "max_error must be finite and not negative");
    }
    if (mesh.triangles.empty()) {
        return Simplified{.mesh = mesh, .error = 0.0};
    }

    // Ordered by material so the result never depends on hashing.
    std::map<MaterialId, std::vector<std::uint32_t>> regions;
    for (const Triangle& t : mesh.triangles) {
        auto& indices = regions[t.material];
        indices.insert(indices.end(), t.corners.begin(), t.corners.end());
    }

    const std::vector<float> positions = local_positions(mesh);
    const auto max_error = static_cast<float>(options.max_error);
    const std::size_t total = mesh.triangles.size();

    TriangleMesh out{.positions = mesh.positions, .triangles = {}};
    double error = 0.0;
    for (const auto& [material, indices] : regions) {
        const std::size_t triangles = indices.size() / 3;
        // Each region gets its share of the target.
        const std::size_t target = options.target_triangles * triangles / total;
        const Pass pass = simplify_region(indices, positions, target * 3, max_error);
        error = std::max(error, static_cast<double>(pass.error));
        for (std::size_t i = 0; i + 2 < pass.indices.size(); i += 3) {
            out.triangles.push_back(
                Triangle{.corners = {pass.indices[i], pass.indices[i + 1], pass.indices[i + 2]},
                         .material = material});
        }
    }
    return Simplified{.mesh = canonical(out), .error = error};
}

} // namespace ws::mesh
