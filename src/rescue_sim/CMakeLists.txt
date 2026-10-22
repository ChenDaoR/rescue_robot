cmake_minimum_required(VERSION 3.0.2)
project(rescue_sim)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  geometry_msgs
  message_generation
)

catkin_python_setup()

add_message_files(
  FILES
  RefereeState.msg
  TargetStatus.msg
  MatchEvent.msg
)

add_service_files(
  FILES
  EnvCommand.srv
  StartMatch.srv
  ControlMatch.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs std_srvs geometry_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/referee_node
  scripts/env_controller
  scripts/spawn_robot
  scripts/referee_report
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch models worlds urdf meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
