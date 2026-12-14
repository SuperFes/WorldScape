ws_add_library(geodesic
    SOURCES
        src/grid.cpp
    DEPENDS
        ws::core
        ws::dmath)

ws_add_tests(geodesic
    tests/grid_tests.cpp)
