ws_add_library(noise
    SOURCES
        src/fractal.cpp
        src/simplex.cpp
    DEPENDS
        ws::core
        ws::dmath)

ws_add_tests(noise
    tests/fractal_tests.cpp
    tests/simplex_tests.cpp)
