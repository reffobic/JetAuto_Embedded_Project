cmake_minimum_required(VERSION 3.0.2)
project(jetauto_ultrasonic)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs std_msgs)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(ultrasonic_driver_node src/ultrasonic_driver_node.cpp)
target_link_libraries(ultrasonic_driver_node ${catkin_LIBRARIES})

add_executable(low_obstacle_guard_node src/low_obstacle_guard_node.cpp)
target_link_libraries(low_obstacle_guard_node ${catkin_LIBRARIES})

install(TARGETS ultrasonic_driver_node low_obstacle_guard_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_range_filter test/test_range_filter.cpp)
endif()
