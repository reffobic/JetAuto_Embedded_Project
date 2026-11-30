cmake_minimum_required(VERSION 3.0.2)
project(jetauto_ultrasonic)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp rospy sensor_msgs std_msgs std_srvs geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy sensor_msgs std_msgs std_srvs geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(ultrasonic_driver_node src/ultrasonic_driver_node.cpp)
target_link_libraries(ultrasonic_driver_node ${catkin_LIBRARIES})

add_executable(low_obstacle_guard_node src/low_obstacle_guard_node.cpp)
target_link_libraries(low_obstacle_guard_node ${catkin_LIBRARIES})

add_executable(cmd_vel_safety_gate_node src/cmd_vel_safety_gate_node.cpp)
target_link_libraries(cmd_vel_safety_gate_node ${catkin_LIBRARIES})

add_executable(obstacle_marker_node src/obstacle_marker_node.cpp)
target_link_libraries(obstacle_marker_node ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS scripts/obstacle_feedback_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(TARGETS ultrasonic_driver_node low_obstacle_guard_node cmd_vel_safety_gate_node obstacle_marker_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_range_filter test/test_range_filter.cpp)
  catkin_add_gtest(test_safety_logic test/test_safety_logic.cpp)
endif()
