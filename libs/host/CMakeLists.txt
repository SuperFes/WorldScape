ws_add_library(host
    SOURCES
        src/builtin_modules.cpp
        src/host.cpp
    DEPENDS
        ws::core
        ws::engine
        ws::world_module)

ws_add_tests(host
    tests/host_tests.cpp)

if(TARGET ws_host_tests)
    target_compile_definitions(ws_host_tests PRIVATE WS_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
endif()
