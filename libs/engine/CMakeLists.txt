ws_add_library(engine
    SOURCES
        src/module.cpp
        src/module_host.cpp
    DEPENDS
        ws::core)

ws_add_tests(engine
    tests/module_host_tests.cpp)
