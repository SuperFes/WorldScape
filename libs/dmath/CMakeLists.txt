ws_add_library(dmath
    SOURCES
        src/math.cpp
        src/quat.cpp
        src/random.cpp)

ws_add_tests(dmath
    tests/hash_tests.cpp
    tests/math_tests.cpp
    tests/quat_tests.cpp
    tests/random_tests.cpp
    tests/vec3_tests.cpp)
