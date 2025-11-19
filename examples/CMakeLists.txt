cmake_minimum_required(VERSION 3.10)

add_executable(kcfTracker runtracker.cpp)
target_link_libraries(kcfTracker PUBLIC kcf)
