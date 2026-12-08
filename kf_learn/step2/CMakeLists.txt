cmake_minimum_required(VERSION 3.16)
project(kf_learn CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(kf STATIC src/ekf.cpp)
target_include_directories(kf PUBLIC include)
target_link_libraries(kf PUBLIC Eigen3::Eigen)

add_executable(step2 src/main.cpp)
target_link_libraries(step2 PRIVATE kf)
