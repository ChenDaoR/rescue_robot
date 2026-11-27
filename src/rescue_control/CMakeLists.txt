cmake_minimum_required(VERSION 3.0.2)
project(rescue_control)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  std_srvs
  diagnostic_msgs
  sensor_msgs
  image_transport
  camera_info_manager
  usb_cam
)
find_package(Threads REQUIRED)

include_directories(${catkin_INCLUDE_DIRS})

catkin_package(
  CATKIN_DEPENDS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    std_srvs
    diagnostic_msgs
    sensor_msgs
    image_transport
    camera_info_manager
    usb_cam
)

# 双 USB 相机节点：基于 usb_cam 的内部采集实现。
add_executable(dual_usb_cam_node src/dual_usb_cam_node.cpp)
target_link_libraries(dual_usb_cam_node
  ${catkin_LIBRARIES}
  ${usb_cam_LIBRARIES}
  Threads::Threads
)

install(TARGETS dual_usb_cam_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
