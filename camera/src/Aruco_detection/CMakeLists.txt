cmake_minimum_required(VERSION 3.0.2)
project(Aruco_detection)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  message_generation
  cv_bridge
  tf2_ros
)

add_message_files(
  FILES
  ArucoMarker.msg
  ArucoMarkers.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs sensor_msgs message_runtime cv_bridge tf2_ros
)

catkin_install_python(PROGRAMS
  scripts/aruco_detection_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
