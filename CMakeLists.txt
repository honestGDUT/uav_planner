cmake_minimum_required(VERSION 3.0.2)
project(uav_planner)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  tf
  tf2
  message_generation
)

add_message_files(
  FILES
  AlvarMarker.msg
  AlvarMarkers.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

find_package(Eigen3 REQUIRED)

set(EIGEN3_INCLUDE_DIRS "/usr/include/eigen3")

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES uav_planner
 CATKIN_DEPENDS roscpp rospy std_msgs message_runtime geometry_msgs sensor_msgs 
#  DEPENDS system_lib
)

include_directories(
 include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
)
add_definitions(${EIGEN_DEFINITIONS})

add_executable(landing_control_p200_node src/landing_control_p200.cpp )
# add_executable(landing_servicer_node src/landing_servicer.cpp )


add_dependencies(landing_control_p200_node ${PROJECT_NAME}_generate_messages_cpp )

target_link_libraries(landing_control_p200_node
  ${catkin_LIBRARIES}
)

# target_link_libraries(landing_servicer_node
#   ${catkin_LIBRARIES}
# )