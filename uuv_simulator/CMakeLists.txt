cmake_minimum_required(VERSION 3.0.2)
project(uuv_simulator)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(gazebo_DIR "/usr/lib/x86_64-linux-gnu/cmake/gazebo")
find_package(catkin REQUIRED COMPONENTS
  dynamic_reconfigure
  gazebo_ros
  gazebo
  gazebo_plugins
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  tf
  uuv_msgs
  message_generation
  geometry_msgs
  octomap_msgs
  octomap_ros
  visualization_msgs
)
find_package(Eigen3 REQUIRED)

# Gazebo依赖
find_package(gazebo REQUIRED)

# OctoMap依赖
find_package(octomap REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
  include
  ${EIGEN3_INCLUDE_DIR}
  ${OCTOMAP_INCLUDE_DIRS}
)

# PCL依赖
find_package(PCL REQUIRED COMPONENTS common filters)
include_directories(${PCL_INCLUDE_DIRS})

# 插件库
add_library(uuv_state_plugin plugins/uuv_state_plugin.cpp)
target_link_libraries(uuv_state_plugin
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
)

add_library(sonar_sensor plugins/sonar_sensor.cpp)
target_link_libraries(sonar_sensor
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
  ${PCL_LIBRARIES}
)

# add_library(left_sonar_sensor plugins/sonar_sensor.cpp)
# target_link_libraries(left_sonar_sensor
#   ${catkin_LIBRARIES}
#   ${GAZEBO_LIBRARIES}
#   ${PCL_LIBRARIES}
# )

# add_library(underwater_effects plugins/underwater_effects.cpp)
# target_link_libraries(underwater_effects
#   ${catkin_LIBRARIES}
#   ${GAZEBO_LIBRARIES}
# )

# 节点
# add_executable(sonar_processor src/sonar_processor.cpp)
# target_link_libraries(sonar_processor
#   ${catkin_LIBRARIES}
#   ${PCL_LIBRARIES}
# )

add_executable(uuv_simulator
  src/uuv_simulator.cpp
)
target_link_libraries(uuv_simulator
  ${catkin_LIBRARIES}
)
set_target_properties(uuv_simulator PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME uuv_simulator
)

add_executable(params_pub_server
  src/params_pub_server.cpp
)
target_link_libraries(params_pub_server
  ${catkin_LIBRARIES}
)
set_target_properties(params_pub_server PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME params_pub_server
)

add_executable(sonar_pub_server
  src/sonar_pub_server.cpp
)
target_link_libraries(sonar_pub_server
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
set_target_properties(sonar_pub_server PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME sonar_pub_server
)

add_executable(tf_pub_server
  src/tf_pub_server.cpp
)
target_link_libraries(tf_pub_server
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
set_target_properties(tf_pub_server PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME tf_pub_server
)

add_executable(trajectory_generator
  src/trajectory_generator.cpp
)
target_link_libraries(trajectory_generator
  ${catkin_LIBRARIES}
)
set_target_properties(trajectory_generator PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME trajectory_generator
)

add_executable(tracking_controller
  src/tracking_controller.cpp
)
add_dependencies(tracking_controller ${catkin_EXPORTED_TARGETS})
target_link_libraries(tracking_controller
  ${catkin_LIBRARIES}
)
set_target_properties(tracking_controller PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME tracking_controller
)

add_executable(reference_path_visualizer
  src/reference_path_visualizer.cpp
)
target_link_libraries(reference_path_visualizer
  ${catkin_LIBRARIES}
)
set_target_properties(reference_path_visualizer PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME reference_path_visualizer
)

# 栅格建图节点
add_executable(grid_map_node
  src/grid_map_node.cpp
)
target_link_libraries(grid_map_node
  ${catkin_LIBRARIES}
  ${OCTOMAP_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(grid_map_node ${catkin_EXPORTED_TARGETS})
set_target_properties(grid_map_node PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME grid_map_node
)

# APF局部规划器
add_executable(apf_local_planner
  src/apf_local_planner.cpp
)
target_link_libraries(apf_local_planner
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(apf_local_planner ${catkin_EXPORTED_TARGETS})
set_target_properties(apf_local_planner PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME apf_local_planner
)

# 带APF的跟踪控制器
add_executable(tracking_controller_with_apf
  src/tracking_controller_with_apf.cpp
)
target_link_libraries(tracking_controller_with_apf
  ${catkin_LIBRARIES}
)
add_dependencies(tracking_controller_with_apf ${catkin_EXPORTED_TARGETS})
set_target_properties(tracking_controller_with_apf PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME}
  OUTPUT_NAME tracking_controller_with_apf
)

catkin_package(
  INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR}
  INCLUDE_DIRS include
  LIBRARIES uuv_state_plugin sonar_sensor
  CATKIN_DEPENDS roscpp nav_msgs sensor_msgs gazebo_ros uuv_msgs geometry_msgs message_runtime octomap_msgs octomap_ros visualization_msgs
  DEPENDS EIGEN3 OCTOMAP
)

# 安装
install(TARGETS 
  uuv_state_plugin
  sonar_sensor
  # left_sonar_sensor
  # sonar_processor
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS uuv_simulator
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS params_pub_server
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS sonar_pub_server
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS tf_pub_server
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS grid_map_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 安装资源文件
install(DIRECTORY 
  launch 
  urdf 
  worlds 
  config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
