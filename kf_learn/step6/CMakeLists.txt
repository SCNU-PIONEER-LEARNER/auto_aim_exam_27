cmake_minimum_required(VERSION 3.16)
project(kf_learn_step6 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(step6 src/main.cpp)
target_include_directories(step6 PRIVATE include)
target_link_libraries(step6 PRIVATE Eigen3::Eigen)
