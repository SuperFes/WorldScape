ws_add_library(model
    SOURCES
        src/chunk.cpp
        src/evaluate.cpp
        src/operation.cpp
        src/shape.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::spatial
        ws::terrain
    PRIVATE_DEPENDS
        ws::noise)

ws_add_tests(model
    tests/chunk_tests.cpp
    tests/evaluate_tests.cpp
    tests/shape_tests.cpp)
