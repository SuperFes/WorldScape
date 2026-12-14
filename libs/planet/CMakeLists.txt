ws_add_library(planet
    SOURCES
        src/fields.cpp
        src/fields_codec.cpp
    DEPENDS
        ws::core
        ws::geodesic
        ws::tectonics
        ws::zstd)

ws_add_tests(planet
    tests/fields_codec_tests.cpp
    tests/fields_tests.cpp)
