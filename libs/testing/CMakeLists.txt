# Header-only helpers shared by every test executable.
add_library(ws_testing INTERFACE)
add_library(ws::testing ALIAS ws_testing)
target_include_directories(ws_testing INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ws_testing INTERFACE ws::core Catch2::Catch2)
