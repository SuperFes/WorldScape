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
    list(APPEND CMAKE_MODULE_PATH "${Catch2_SOURCE_DIR}/extras")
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
