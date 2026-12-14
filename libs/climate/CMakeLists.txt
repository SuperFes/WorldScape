ws_add_library(climate
    SOURCES
        src/biome.cpp
        src/climate.cpp
        src/settings.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::geodesic)

ws_add_tests(climate
    tests/biome_tests.cpp
    tests/climate_tests.cpp)
