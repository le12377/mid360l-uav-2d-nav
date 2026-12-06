cmake_minimum_required(VERSION 3.0.2)
project(lidar_to_mavros)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  mavros_msgs
  tf2
  tf2_geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    rospy
    std_msgs
    geometry_msgs
    nav_msgs
    mavros_msgs
    tf2
    tf2_geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(lidar_to_mavros src/lidar_to_mavros.cpp)
target_link_libraries(lidar_to_mavros ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/one_target_nav.py
  scripts/nav_fly.py
  scripts/925.py
  scripts/raceeye.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
