cmake_minimum_required(VERSION 3.22)
project(assembly_station_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(mtc_node src/mtc_node.cpp)
ament_target_dependencies(
  mtc_node
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  tf2_geometry_msgs
  tf2_eigen
)

add_executable(reach_analyzer src/reach_analyzer.cpp)
ament_target_dependencies(
  reach_analyzer
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  tf2_geometry_msgs
  tf2_eigen
)

add_executable(move_arm_to_pose src/move_arm_to_pose.cpp)
ament_target_dependencies(
  move_arm_to_pose
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  tf2_geometry_msgs
  tf2_eigen
)

add_executable(move_arm_sequence src/move_arm_sequence.cpp)
ament_target_dependencies(
  move_arm_sequence
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  tf2_geometry_msgs
  tf2_eigen
  control_msgs
  std_srvs
  std_msgs
)

install(TARGETS move_arm_sequence
  DESTINATION lib/${PROJECT_NAME}
)


# add_executable(gripper_bridge src/gripper_bridge.cpp)
# ament_target_dependencies(
#   gripper_bridge
#   rclcpp
#   moveit_core
#   moveit_ros_planning_interface
#   moveit_task_constructor_core
#   tf2_geometry_msgs
#   tf2_eigen
#   sensor_msgs
# )

install(TARGETS move_arm_to_pose 
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS reach_analyzer 
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS mtc_node
  DESTINATION lib/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY src DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sequence_ui_server.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
