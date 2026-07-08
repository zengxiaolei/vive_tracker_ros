cmake_minimum_required(VERSION 3.8)
project(vive_tracker_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS2 dependencies
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)


include_directories(
  ${catkin_INCLUDE_DIRS}
  /usr/local/include
  /usr/local/include/libsurvive
  /usr/local/include/libsurvive/redist
)

link_directories(/usr/local/lib)


add_executable(vive_tracker_node src/vive_tracker_node.cpp)
target_link_libraries(vive_tracker_node
  survive
  pthread
)
ament_target_dependencies(vive_tracker_node
  rclcpp
  geometry_msgs
)

install(TARGETS
  vive_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()