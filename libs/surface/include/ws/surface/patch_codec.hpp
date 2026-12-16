#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/triangle_mesh.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace ws::surface {

// Most vertices or triangles a stored patch may hold.
inline constexpr std::size_t max_patch_elements = std::size_t{1} << 22;

// A patch's mesh as stored: positions to the bit, as neighbouring patches meet on identical
// vertices, compressed.
[[nodiscard]] Result<std::vector<std::byte>> encode_patch(const mesh::TriangleMesh& mesh,
                                                          zstd::Compressor& compressor);
// Safe on untrusted input: what it gives is a valid mesh, though not necessarily a closed one.
[[nodiscard]] Result<mesh::TriangleMesh> decode_patch(std::span<const std::byte> data,
                                                      zstd::Decompressor& decompressor);

} // namespace ws::surface
