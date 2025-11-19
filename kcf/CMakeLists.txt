cmake_minimum_required(VERSION 3.10)

project(kcfTracker)

# OpenCV bul
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# Gazebo Transport
find_package(gz-transport13 QUIET)
if(gz-transport13_FOUND)
    set(GZ_TRANSPORT gz-transport13)
    message(STATUS "Found gz-transport13")
else()
    find_package(gz-transport12 QUIET)
    if(gz-transport12_FOUND)
        set(GZ_TRANSPORT gz-transport12)
        message(STATUS "Found gz-transport12")
    else()
        find_package(ignition-transport11 REQUIRED)
        set(GZ_TRANSPORT ignition-transport11)
        message(STATUS "Found ignition-transport11")
    endif()
endif()

# Gazebo Msgs
find_package(gz-msgs10 QUIET)
if(gz-msgs10_FOUND)
    set(GZ_MSGS gz-msgs10)
    message(STATUS "Found gz-msgs10")
else()
    find_package(gz-msgs9 QUIET)
    if(gz-msgs9_FOUND)
        set(GZ_MSGS gz-msgs9)
        message(STATUS "Found gz-msgs9")
    else()
        find_package(ignition-msgs8 REQUIRED)
        set(GZ_MSGS ignition-msgs8)
        message(STATUS "Found ignition-msgs8")
    endif()
endif()

# Define sources
FILE(GLOB SOURCES src/*.cpp)

# Include directories
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../mavlink)

# Define libraries
set(LIBRARIES ${OpenCV_LIBRARIES})

if(UNIX)
    list(APPEND LIBRARIES pthread stdc++fs)
endif()

find_package(OpenMP REQUIRED)
if(OPENMP_FOUND)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
else()
    message("!!! openmp not found !!!")
endif()

# Define library target
add_library(kcf SHARED ${SOURCES})
target_link_libraries(kcf PUBLIC ${LIBRARIES})

# Executable (runtracker) - Gazebo version
add_executable(kcfTracker runtracker.cpp)
target_link_libraries(kcfTracker 
    PUBLIC 
    kcf
    ${GZ_TRANSPORT}::core
    ${GZ_MSGS}::core
)
target_include_directories(kcfTracker PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
