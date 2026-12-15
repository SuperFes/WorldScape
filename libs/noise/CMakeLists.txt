ws_add_library(noise
    SOURCES
        src/erosion.cpp
        src/fractal.cpp
        src/simplex.cpp
    DEPENDS
        ws::core
        ws::dmath)

ws_add_tests(noise
    tests/erosion_tests.cpp
    tests/fractal_tests.cpp
    tests/simplex_tests.cpp)
