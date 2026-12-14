ws_add_library(image
    SOURCES
        src/image.cpp
    DEPENDS
        ws::core)

ws_add_tests(image
    tests/image_tests.cpp)
