ws_add_library(spatial
    SOURCES
        src/units.cpp
    DEPENDS
        ws::core)

ws_add_tests(spatial
    tests/units_tests.cpp)
