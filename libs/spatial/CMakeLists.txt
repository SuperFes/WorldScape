ws_add_library(spatial
    SOURCES
        src/cell_key.cpp
        src/neighbours.cpp
        src/octree_frame.cpp
        src/units.cpp
    DEPENDS
        ws::core
        ws::dmath)

ws_add_tests(spatial
    tests/cell_key_tests.cpp
    tests/neighbours_tests.cpp
    tests/octree_frame_tests.cpp
    tests/units_tests.cpp)
