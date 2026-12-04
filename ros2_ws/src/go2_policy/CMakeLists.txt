cmake_minimum_required(VERSION 3.8)
project(go2_policy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

# Core library: plain C++, no ROS
add_library(go2_policy_core
  src/observation_builder.cpp
)
target_include_directories(go2_policy_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_observation_builder test/test_observation_builder.cpp)
  target_link_libraries(test_observation_builder go2_policy_core)
  target_compile_definitions(test_observation_builder PRIVATE
    GOLDEN_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/golden/go2_flat_e001.csv")
endif()

ament_package()