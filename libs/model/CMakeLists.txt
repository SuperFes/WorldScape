ws_add_library(model
    SOURCES
        src/evaluate.cpp
        src/operation.cpp
        src/shape.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::terrain
    PRIVATE_DEPENDS
        ws::noise)

ws_add_tests(model
    tests/evaluate_tests.cpp
    tests/shape_tests.cpp)
