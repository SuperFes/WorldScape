ws_add_library(hydrology
    SOURCES
        src/drainage.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::geodesic)

ws_add_tests(hydrology
    tests/drainage_tests.cpp)
