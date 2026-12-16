ws_add_library(mesh
    SOURCES
        src/triangle_mesh.cpp
        src/solid.cpp
        src/simplify.cpp
    DEPENDS
        ws::core
        ws::dmath
    PRIVATE_DEPENDS
        ws_ext_manifold
        ws_ext_meshoptimizer)

ws_add_tests(mesh
    tests/triangle_mesh_tests.cpp
    tests/solid_tests.cpp
    tests/simplify_tests.cpp)
