ws_add_library(world
    SOURCES
        src/history.cpp
    DEPENDS
        ws::core
        ws::model
        ws::spatial
        ws::terrain
        ws::terrain_store)

ws_add_tests(world
    tests/history_tests.cpp)
