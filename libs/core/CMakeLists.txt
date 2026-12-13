ws_add_library(core
    SOURCES
        src/assert.cpp
        src/config.cpp
        src/log.cpp
        src/log_config.cpp
        src/log_sinks.cpp
        src/result.cpp
    PRIVATE_DEPENDS
        tomlplusplus)

ws_add_tests(core
    tests/assert_tests.cpp
    tests/checked_tests.cpp
    tests/config_tests.cpp
    tests/log_tests.cpp
    tests/result_tests.cpp)
