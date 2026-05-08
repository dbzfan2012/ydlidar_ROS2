cmake_minimum_required(VERSION 3.8)
project(ydlidar)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

set(SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/sdk")

file(GLOB SDK_SRC
  "${SDK_PATH}/src/impl/unix/*.cpp"
  "${SDK_PATH}/src/*.cpp"
)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${SDK_PATH}/include
  ${SDK_PATH}/src
)

add_executable(ydlidar_node
  src/ydlidar_node.cpp
  ${SDK_SRC}
)
ament_target_dependencies(ydlidar_node rclcpp sensor_msgs)

add_executable(ydlidar_client src/ydlidar_client.cpp)
ament_target_dependencies(ydlidar_client rclcpp sensor_msgs)

add_executable(ydlidar_sdk_test
  test/main.cpp
  test/laser_test.cpp
  ${SDK_SRC}
)
target_include_directories(ydlidar_sdk_test PRIVATE
  ${SDK_PATH}/include
  ${SDK_PATH}/src
)
if(NOT WIN32)
  target_link_libraries(ydlidar_sdk_test rt pthread)
endif()

install(TARGETS
  ydlidar_node
  ydlidar_client
  ydlidar_sdk_test
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  startup
  sdk
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_package()
