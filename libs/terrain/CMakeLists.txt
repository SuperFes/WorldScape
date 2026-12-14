ws_add_library(terrain
    SOURCES
        src/chunk.cpp
        src/chunk_codec.cpp
        src/chunk_layout.cpp
        src/sample.cpp
    DEPENDS
        ws::core
        ws::spatial
        ws::zstd)

ws_add_tests(terrain
    tests/chunk_codec_tests.cpp
    tests/chunk_layout_tests.cpp
    tests/chunk_tests.cpp
    tests/sample_tests.cpp)
