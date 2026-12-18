cmake_minimum_required(VERSION 3.8)
project(topic_merger)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(topic_merger src/topic_merger.cpp)
ament_target_dependencies(topic_merger rclcpp)

install(TARGETS topic_merger DESTINATION lib/${PROJECT_NAME})

ament_package()