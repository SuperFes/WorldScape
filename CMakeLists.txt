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

include(WsDependencies)

if(WS_BUILD_TESTS)
    add_subdirectory(libs/testing)
endif()
add_subdirectory(libs/core)
add_subdirectory(libs/dmath)
add_subdirectory(libs/image)
add_subdirectory(libs/noise)
add_subdirectory(libs/geodesic)
add_subdirectory(libs/tectonics)
add_subdirectory(libs/climate)
add_subdirectory(libs/hydrology)
add_subdirectory(libs/spatial)
add_subdirectory(libs/mesh)
add_subdirectory(libs/surface)
add_subdirectory(libs/zstd)
add_subdirectory(libs/sqlite)
add_subdirectory(libs/terrain)
add_subdirectory(libs/model)
add_subdirectory(libs/terrain_store)
add_subdirectory(libs/world)
add_subdirectory(libs/engine)
add_subdirectory(libs/world_module)
add_subdirectory(libs/host)
add_subdirectory(apps/worldscape)
