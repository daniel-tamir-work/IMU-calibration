cmake_minimum_required(VERSION 3.18.1)

project(imu_recorder)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Create the executable
add_executable(imu_recorder src/main.cpp src/imu.cpp)

# Link against Android libraries
target_link_libraries(imu_recorder 
    android
    log) 