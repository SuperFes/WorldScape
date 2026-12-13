ws_add_library(core
    SOURCES
        src/result.cpp)

ws_add_tests(core
    tests/checked_tests.cpp
    tests/result_tests.cpp)
