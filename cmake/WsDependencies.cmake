# Third-party packages, pinned. WS_USE_SYSTEM_PACKAGES prefers installed copies where they exist.
# Each is exposed to WorldScape code only through its wrapper library.

# Header-only; MIT. Parse errors come back as values, matching ws::Result.
CPMAddPackage(
    NAME tomlplusplus
    GITHUB_REPOSITORY marzer/tomlplusplus
    VERSION 3.4.0
    DOWNLOAD_ONLY YES)
add_library(tomlplusplus INTERFACE)
target_include_directories(tomlplusplus SYSTEM INTERFACE "${tomlplusplus_SOURCE_DIR}/include")
target_compile_definitions(tomlplusplus INTERFACE TOML_EXCEPTIONS=0)

if(WS_BUILD_TESTS)
    enable_testing()
    # BSL-1.0.
    CPMAddPackage(
        NAME Catch2
        GITHUB_REPOSITORY catchorg/Catch2
        VERSION 3.16.1
        SYSTEM YES)
    # A downloaded Catch2 keeps its CMake helpers in extras/; an installed one beside its config.
    if(Catch2_SOURCE_DIR)
        list(APPEND CMAKE_MODULE_PATH "${Catch2_SOURCE_DIR}/extras")
    else()
        list(APPEND CMAKE_MODULE_PATH "${Catch2_DIR}")
    endif()
    include(Catch)
endif()

# zstd: BSD-3-Clause. Chunk payloads and, later, network messages.
if(WS_USE_SYSTEM_PACKAGES)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(libzstd QUIET IMPORTED_TARGET libzstd>=1.5.0)
    endif()
endif()
add_library(ws_ext_zstd INTERFACE)
if(TARGET PkgConfig::libzstd)
    target_link_libraries(ws_ext_zstd INTERFACE PkgConfig::libzstd)
else()
    CPMAddPackage(
        NAME zstd
        URL https://github.com/facebook/zstd/releases/download/v1.6.0/zstd-1.6.0.tar.gz
        URL_HASH SHA256=2ba599ae2a257976278e7e71e998433a387bfd18aa7b78678229fd5d84f5e9b8
        VERSION 1.6.0
        SOURCE_SUBDIR build/cmake
        SYSTEM YES
        EXCLUDE_FROM_ALL YES
        OPTIONS
            "ZSTD_BUILD_PROGRAMS OFF"
            "ZSTD_BUILD_TESTS OFF"
            "ZSTD_BUILD_SHARED OFF"
            "ZSTD_BUILD_STATIC ON"
            "ZSTD_BUILD_DICTBUILDER OFF"
            "ZSTD_LEGACY_SUPPORT OFF"
            "ZSTD_MULTITHREAD_SUPPORT OFF")
    target_link_libraries(ws_ext_zstd INTERFACE libzstd_static)
endif()

# SQLite: public domain. Built from the amalgamation with SQLite's recommended options.
if(WS_USE_SYSTEM_PACKAGES)
    find_package(SQLite3 3.45 QUIET)
endif()
add_library(ws_ext_sqlite3 INTERFACE)
if(TARGET SQLite3::SQLite3)
    target_link_libraries(ws_ext_sqlite3 INTERFACE SQLite3::SQLite3)
elseif(TARGET SQLite::SQLite3)
    target_link_libraries(ws_ext_sqlite3 INTERFACE SQLite::SQLite3)
else()
    CPMAddPackage(
        NAME sqlite3
        URL https://www.sqlite.org/2026/sqlite-amalgamation-3550000.zip
        URL_HASH SHA3_256=d1ae05ff834bde94ce8d795034d3727ea12fae09711b96703539ba580b824214
        VERSION 3.55.0
        DOWNLOAD_ONLY YES)
    find_package(Threads REQUIRED)
    add_library(ws_sqlite3_amalgamation STATIC "${sqlite3_SOURCE_DIR}/sqlite3.c")
    target_include_directories(ws_sqlite3_amalgamation SYSTEM PUBLIC "${sqlite3_SOURCE_DIR}")
    target_compile_definitions(ws_sqlite3_amalgamation PRIVATE
        SQLITE_DQS=0
        SQLITE_DEFAULT_MEMSTATUS=0
        SQLITE_DEFAULT_WAL_SYNCHRONOUS=1
        SQLITE_LIKE_DOESNT_MATCH_BLOBS
        SQLITE_OMIT_DEPRECATED
        SQLITE_OMIT_LOAD_EXTENSION
        SQLITE_OMIT_SHARED_CACHE
        SQLITE_ENABLE_RTREE
        SQLITE_ENABLE_MATH_FUNCTIONS)
    target_link_libraries(ws_sqlite3_amalgamation PUBLIC Threads::Threads)
    if(UNIX)
        target_link_libraries(ws_sqlite3_amalgamation PUBLIC m)
    endif()
    target_link_libraries(ws_ext_sqlite3 INTERFACE ws_sqlite3_amalgamation)
endif()

# Manifold: Apache-2.0. Robust mesh booleans with guaranteed manifold output; edits to the world's
# solids go through it. Sequential only: results must not depend on thread scheduling.
CPMAddPackage(
    NAME manifold
    URL https://github.com/elalish/manifold/archive/refs/tags/v4.0.0.tar.gz
    URL_HASH SHA256=9de660d74004d2fd0ee13f5c05638069130e3ca9afc4ef75d2089283788ab13e
    VERSION 4.0.0
    SYSTEM YES
    EXCLUDE_FROM_ALL YES
    OPTIONS
        "BUILD_SHARED_LIBS OFF"
        "MANIFOLD_PAR OFF"
        "MANIFOLD_TEST OFF"
        "MANIFOLD_CBIND OFF"
        "MANIFOLD_PYBIND OFF"
        "MANIFOLD_DOWNLOADS OFF"
        "MANIFOLD_NO_IOSTREAM ON")
add_library(ws_ext_manifold INTERFACE)
target_link_libraries(ws_ext_manifold INTERFACE manifold)

# meshoptimizer: MIT. Level-of-detail simplification and mesh-shader clusters.
CPMAddPackage(
    NAME meshoptimizer
    URL https://github.com/zeux/meshoptimizer/archive/refs/tags/v1.3.tar.gz
    URL_HASH SHA256=ca4f47d451201593904b9e3067fa54b65db94bc34ab5173864950862b748a145
    VERSION 1.3
    SYSTEM YES
    EXCLUDE_FROM_ALL YES
    OPTIONS
        "MESHOPT_BUILD_SHARED_LIBS OFF"
        "MESHOPT_INSTALL OFF")
add_library(ws_ext_meshoptimizer INTERFACE)
target_link_libraries(ws_ext_meshoptimizer INTERFACE meshoptimizer)
