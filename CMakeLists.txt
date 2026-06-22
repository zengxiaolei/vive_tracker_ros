cmake_minimum_required(VERSION 3.12)
project(vive_tracker_ros LANGUAGES C CXX)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
)

set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(Threads REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp geometry_msgs
)


include_directories(
  ${catkin_INCLUDE_DIRS}
  /usr/local/include
  /usr/local/include/libsurvive
  /usr/local/include/libsurvive/redist
)

link_directories(/usr/local/lib)


add_executable(vive_tracker_node src/vive_tracker_node.cpp)

target_link_libraries(vive_tracker_node
  ${catkin_LIBRARIES}
  survive
  ${CMAKE_THREAD_LIBS_INIT}
)

if(UNIX)
  set_target_properties(vive_tracker_node PROPERTIES COMPILE_FLAGS "-fPIC")
endif()

SET(CMAKE_SKIP_BUILD_RPATH  FALSE)
SET(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)