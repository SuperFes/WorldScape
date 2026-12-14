ws_add_library(core
    SOURCES
        src/args.cpp
        src/assert.cpp
        src/bytes.cpp
        src/config.cpp
        src/crash.cpp
        src/file.cpp
        src/log.cpp
        src/log_config.cpp
        src/log_sinks.cpp
        src/parallel.cpp
        src/report.cpp
        src/result.cpp
        src/stderr.cpp
    PRIVATE_DEPENDS
        tomlplusplus)

ws_add_tests(core
    tests/assert_tests.cpp
    tests/bytes_tests.cpp
    tests/checked_tests.cpp
    tests/config_tests.cpp
    tests/crash_tests.cpp
    tests/file_tests.cpp
    tests/log_tests.cpp
    tests/parallel_tests.cpp
    tests/report_tests.cpp
    tests/result_tests.cpp
    tests/u128_tests.cpp)

target_compile_definitions(ws_core PRIVATE
    WS_VERSION="${PROJECT_VERSION}"
    WS_BUILD_TYPE="$<CONFIG>")
