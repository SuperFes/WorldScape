ws_add_library(zstd
    SOURCES
        src/zstd.cpp
    DEPENDS
        ws::core
    PRIVATE_DEPENDS
        ws_ext_zstd)

ws_add_tests(zstd
    tests/zstd_tests.cpp)
