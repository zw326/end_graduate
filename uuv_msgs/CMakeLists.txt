cmake_minimum_required(VERSION 3.16)
project(uuv_msgs)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
  geometry_msgs
)


add_message_files(
  DIRECTORY msg
  FILES
  UuvCmd.msg
  UuvState.msg
  UuvParam.msg
  GMCurrent.msg
  BasicParams.msg
  LinearSpeed.msg
  Vfh.msg
  Vfhs.msg
  Request.msg
  ReferenceState.msg
  Path.msg
)

# add_service_files(
#   FILES
#   Position.srv
# )

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  uuv_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)