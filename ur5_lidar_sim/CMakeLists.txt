cmake_minimum_required(VERSION 3.8)
project(ur5_lidar_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED system filesystem date_time thread)
find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_perception REQUIRED)
find_package(moveit_servo REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(rviz_visual_tools REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(xacro REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(casadi REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  rclcpp
  rclcpp_action
  tf2_geometry_msgs
  tf2_ros
  moveit_core
  rviz_visual_tools
  moveit_visual_tools
  moveit_ros_planning_interface
  interactive_markers
  tf2_geometry_msgs
  moveit_ros_planning
  pluginlib
  Eigen3
  Boost
  control_msgs
  moveit_servo
  moveit_task_constructor_core
)

include_directories(${Python3_INCLUDE_DIRS})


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


# add_executable(test_move_group
#     src/test_move_group.cpp src/pugixml.cpp)

# install(TARGETS test_move_group
#     DESTINATION lib/${PROJECT_NAME}
# )

# target_link_libraries(test_move_group Eigen3::Eigen ${OpenCV_LIBS} )

# target_include_directories(test_move_group
#     PUBLIC include )


# ament_target_dependencies(
#   test_move_group
#   "rclcpp"
#   "std_msgs"
#   "sensor_msgs"
#   "pcl_conversions"
#   ${THIS_PACKAGE_INCLUDE_DEPENDS}
# )

add_executable(test_action_server
    src/test_action_server.cpp src/pugixml.cpp)

install(TARGETS test_action_server
    DESTINATION lib/${PROJECT_NAME}
)

target_link_libraries(test_action_server Eigen3::Eigen ${OpenCV_LIBS} )

target_include_directories(test_action_server
    PUBLIC include )


ament_target_dependencies(
  test_action_server
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "pcl_conversions"
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)



#### Test Manip

add_executable(test_manip
    src/test_manip.cpp src/pugixml.cpp)

install(TARGETS test_manip
    DESTINATION lib/${PROJECT_NAME}
)

target_link_libraries(test_manip Eigen3::Eigen ${OpenCV_LIBS} casadi::casadi ${Python3_LIBRARIES})

target_include_directories(test_manip
    PUBLIC include )


ament_target_dependencies(
  test_manip
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "pcl_conversions"
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
  "tf2_sensor_msgs"
)




install(DIRECTORY launch urdf config meshes worlds rviz
  DESTINATION share/${PROJECT_NAME}/
)





ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()
