ws_add_library(tectonics
    SOURCES
        src/crust.cpp
        src/reorganize.cpp
        src/settings.cpp
        src/simulation.cpp
        src/step.cpp
        src/surface.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::geodesic
    PRIVATE_DEPENDS
        ws::noise)

ws_add_tests(tectonics
    tests/crust_tests.cpp
    tests/simulation_tests.cpp)
