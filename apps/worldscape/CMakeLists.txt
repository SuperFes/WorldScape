add_executable(worldscape main.cpp)
target_link_libraries(worldscape PRIVATE ws::host)
ws_target_defaults(worldscape)
