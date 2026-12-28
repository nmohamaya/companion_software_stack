add_executable(flight_recorder main.cpp)
target_link_libraries(flight_recorder PRIVATE drone_ipc drone_util drone_recorder Threads::Threads
                                              spdlog::spdlog)
