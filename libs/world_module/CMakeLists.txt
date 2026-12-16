ws_add_library(world_module
    SOURCES
        src/world_module.cpp
    DEPENDS
        ws::core
        ws::engine
        ws::image
        ws::spatial
        ws::surface
        ws::terrain_store
        ws::world)

ws_add_tests(world_module
    tests/world_module_tests.cpp)
