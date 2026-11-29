cmake_minimum_required(VERSION 3.16)
project(kf_learn_step3 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(step3 src/main.cpp src/iekf.cpp)
target_include_directories(step3 PRIVATE include)
target_link_libraries(step3 PRIVATE Eigen3::Eigen)
