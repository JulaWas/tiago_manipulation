cmake_minimum_required(VERSION 3.0.2)
project(tiago_manipulation)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  gazebo_ros
  rospy
  std_msgs
  moveit_ros_planning_interface
  moveit_core
  geometry_msgs
  image_transport
  pal_detection_msgs
  cv_bridge
  message_generation
  tf2_ros
  pcl_conversions
  pcl_ros
)

add_message_files(
  FILES
  BallState.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

find_package(OpenCV 4 REQUIRED COMPONENTS highgui features2d calib3d)
if(NOT OpenCV_FOUND)
  message(FATAL_ERROR "OpenCV not found. Please check your installation.")
endif()

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES tiago_manipulation
  CATKIN_DEPENDS moveit_core moveit_ros_planning_interface roscpp rospy std_msgs message_runtime geometry_msgs image_transport pal_detection_msgs cv_bridge message_generation tf2_ros
#  DEPENDS system_lib
)

find_package(gazebo REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${SDFormat_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")

link_directories(
                ${GAZEBO_LIBRARY_DIRS}
                ${PCL_LIBRARY_DIRS})

add_library(ball_bounce_plugin plugins/ball_bounce_plugin.cc)
target_link_libraries(ball_bounce_plugin ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})

add_executable(tiago_CSV src/tiago_CSV.cpp)
add_dependencies(tiago_CSV ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(tiago_CSV
   ${catkin_LIBRARIES}
 )

add_executable(plan_arm_torso_ik src/plan_arm_torso_ik.cpp)
add_dependencies(plan_arm_torso_ik ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(plan_arm_torso_ik
   ${catkin_LIBRARIES}
 )

add_executable(plan_arm_ik src/plan_arm_ik.cpp)
add_dependencies(plan_arm_ik ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(plan_arm_ik
  ${catkin_LIBRARIES}
)

add_executable(look_at src/look_at.cpp)
add_dependencies(look_at ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(look_at
  ${catkin_LIBRARIES}
)

add_executable(kalman_estimation src/kalman_estimation.cpp)
add_dependencies(kalman_estimation ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(kalman_estimation
   ${catkin_LIBRARIES}
 )

add_executable(kalman_estimation_kamera src/kalman_estimation_kamera.cpp)
add_dependencies(kalman_estimation_kamera ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(kalman_estimation_kamera
   ${catkin_LIBRARIES}
 )

add_executable(control_node src/control_node.cpp)
add_dependencies(control_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(control_node
   ${catkin_LIBRARIES}
 )

 add_executable(path_CSV src/path_CSV.cpp)
 add_dependencies(path_CSV ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
 target_link_libraries(path_CSV
    ${catkin_LIBRARIES}
  )

add_executable(track_sequential src/track_sequential.cpp)
  target_link_libraries(track_sequential ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

install(TARGETS tiago_CSV plan_arm_torso_ik kalman_estimation control_node track_sequential look_at plan_arm_ik kalman_estimation_kamera path_CSV
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
 )

install(TARGETS
 ball_bounce_plugin
 DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
 LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
 )

install(DIRECTORY launch config scripts rviz worlds models plugins msg
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(PROGRAMS scripts/run_node_sequence.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

