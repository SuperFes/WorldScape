ws_add_library(surface
    SOURCES
        src/column.cpp
        src/patch.cpp
    DEPENDS
        ws::core
        ws::dmath
        ws::geodesic
        ws::mesh
        ws::model)

ws_add_tests(surface
    tests/column_tests.cpp
    tests/patch_tests.cpp)
