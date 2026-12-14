ws_add_library(terrain_store
    SOURCES
        src/terrain_store.cpp
    DEPENDS
        ws::core
        ws::spatial
        ws::terrain
    PRIVATE_DEPENDS
        ws::sqlite)

ws_add_tests(terrain_store
    tests/terrain_store_tests.cpp)

if(TARGET ws_terrain_store_tests)
    # Tests reach into the file to damage it and to fake other schema versions.
    target_link_libraries(ws_terrain_store_tests PRIVATE ws::sqlite)
endif()
