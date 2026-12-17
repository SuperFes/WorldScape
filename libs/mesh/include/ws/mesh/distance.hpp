#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace ws::mesh {

// Distance from a point to the closest point of triangle abc.
[[nodiscard]] double point_triangle_distance(const dmath::Vec3& p, const dmath::Vec3& a,
                                             const dmath::Vec3& b, const dmath::Vec3& c) noexcept;

// A mesh's triangles arranged for nearest-triangle queries. Keeps its own copy of the corners, so
// the mesh need not outlive it.
class NearestTriangles {
public:
    explicit NearestTriangles(const TriangleMesh& mesh);

    struct Hit {
        double distance = 0.0;
        // Index into the mesh's triangles.
        std::uint32_t triangle = 0;
    };

    // Empty only when the mesh has no triangles.
    [[nodiscard]] std::optional<Hit> nearest(const dmath::Vec3& p) const;
    [[nodiscard]] double distance_to(const dmath::Vec3& p, std::uint32_t triangle) const;
    [[nodiscard]] std::size_t size() const noexcept { return corners_.size(); }

private:
    struct Box {
        dmath::Vec3 low;
        dmath::Vec3 high;
    };
    struct Node {
        Box box;
        // A leaf holds `count` triangles from `first` in order_; an inner node's children are
        // nodes `first` and `first + 1`.
        std::uint32_t first = 0;
        std::uint32_t count = 0;
    };

    std::vector<std::array<dmath::Vec3, 3>> corners_;
    std::vector<std::uint32_t> order_;
    std::vector<Node> nodes_;
};

struct FurthestOptions {
    // The answer is exact to within the larger of these: mesh units, and a fraction of the
    // distance found.
    double absolute_tolerance = 1e-3;
    double relative_tolerance = 0.01;
};

struct Furthest {
    // The furthest point of `from` lies at least, and at most, this far from `to`.
    double at_least = 0.0;
    double at_most = 0.0;
};

// How far the furthest point of `from` lies from the surface of `to`: one side of the Hausdorff
// distance. `at_most` is a guaranteed bound, not an estimate from samples.
[[nodiscard]] Result<Furthest> furthest_distance(const TriangleMesh& from,
                                                 const NearestTriangles& to,
                                                 const FurthestOptions& options = {});

} // namespace ws::mesh
