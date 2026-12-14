ws_add_library(world
    SOURCES
        src/generation.cpp
        src/history.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::model
        ws::spatial
        ws::terrain
        ws::terrain_store)

ws_add_tests(world
    tests/generation_tests.cpp
    tests/history_tests.cpp)
