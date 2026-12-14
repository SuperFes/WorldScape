ws_add_library(sqlite
    SOURCES
        src/sqlite.cpp
    DEPENDS
        ws::core
    PRIVATE_DEPENDS
        ws_ext_sqlite3)

ws_add_tests(sqlite
    tests/sqlite_tests.cpp)
