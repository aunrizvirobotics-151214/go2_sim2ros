cmake_minimum_required(VERSION 3.8)
project(go2_policy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

set(ONNXRUNTIME_ROOT "/workspace/third_party/onnxruntime-1.23.1"
  CACHE PATH "Folder containing ONNX Runtime's include/ and lib/")

# Core library: plain C++, no ROS
add_library(go2_policy_core
  src/observation_builder.cpp
  src/policy_runner.cpp
)
target_include_directories(go2_policy_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(go2_policy_core PUBLIC
  $<BUILD_INTERFACE:${ONNXRUNTIME_ROOT}/include>
)
target_link_libraries(go2_policy_core PUBLIC
  ${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so
)
# ROS 2 node
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(policy_node src/policy_node.cpp)
ament_target_dependencies(policy_node rclcpp sensor_msgs nav_msgs geometry_msgs)
target_link_libraries(policy_node go2_policy_core)
set_target_properties(policy_node PROPERTIES INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib")
install(TARGETS policy_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_observation_builder test/test_observation_builder.cpp)
  target_link_libraries(test_observation_builder go2_policy_core)
  target_compile_definitions(test_observation_builder PRIVATE
    GOLDEN_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/golden/go2_flat_e001.csv")

  ament_add_gtest(test_policy_runner test/test_policy_runner.cpp)
  target_link_libraries(test_policy_runner go2_policy_core)
  target_compile_definitions(test_policy_runner PRIVATE
    GOLDEN_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/golden/go2_flat_e001.csv"
    POLICY_ONNX="${CMAKE_CURRENT_SOURCE_DIR}/../../../models/go2_flat_e001.onnx")
endif()

ament_package()