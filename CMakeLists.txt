cmake_minimum_required(VERSION 3.28)

project(WorldScape
    VERSION 0.0.1
    DESCRIPTION "A modular Vulkan engine for editable planets"
    LANGUAGES C CXX)

if(PROJECT_SOURCE_DIR STREQUAL PROJECT_BINARY_DIR)
    message(FATAL_ERROR "In-source builds are not supported; use a preset, e.g. cmake --preset debug")
endif()

# Project-wide so dependencies match our ABI.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# No C++ modules yet; scanning adds flags that clang-tidy and older tools reject.
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(WsOptions)
include(WsTargets)
include(GetCPM)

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

if(WS_BUILD_TESTS)
    add_subdirectory(libs/testing)
endif()
add_subdirectory(libs/core)
add_subdirectory(libs/spatial)
add_subdirectory(libs/engine)
add_subdirectory(libs/host)
add_subdirectory(apps/worldscape)
