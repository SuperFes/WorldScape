ws_add_library(geodesic
    SOURCES
        src/contours.cpp
        src/grid.cpp
        src/lattice.cpp
        src/regions.cpp
    DEPENDS
        ws::core
        ws::dmath)

ws_add_tests(geodesic
    tests/contours_tests.cpp
    tests/grid_tests.cpp
    tests/lattice_tests.cpp
    tests/regions_tests.cpp)
