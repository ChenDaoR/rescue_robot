cmake_minimum_required(VERSION 3.0.2)
project(rescue_control)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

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
  message_generation
)
find_package(Threads REQUIRED)

add_message_files(FILES
  Detection2D.msg
  Detection2DArray.msg
)
generate_messages(DEPENDENCIES
  std_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include/yolo
  /usr/include/rga
)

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
    message_runtime
)

# 双 USB 相机节点：基于 usb_cam 的内部采集实现。
add_executable(dual_usb_cam_node src/dual_usb_cam_node.cpp)
target_link_libraries(dual_usb_cam_node
  ${catkin_LIBRARIES}
  ${usb_cam_LIBRARIES}
  Threads::Threads
)

# YOLO11 RKNN 检测节点。推理代码取自 Rockchip RKNN 样例（Apache-2.0），
# 只做三处改动：类别数 80->4、标签路径参数化、置信度/NMS 阈值参数化。
add_executable(yolo11_detector
  src/yolo11_node.cpp
  src/yolo/yolo11.cc
  src/yolo/postprocess.cc
  src/yolo/image_utils.c
  src/yolo/file_utils.c
)
target_compile_definitions(yolo11_detector PRIVATE DISABLE_LIBJPEG)
target_link_libraries(yolo11_detector
  ${catkin_LIBRARIES}
  rknnrt
  rga
  dl
  Threads::Threads
)
add_dependencies(yolo11_detector
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

install(TARGETS dual_usb_cam_node yolo11_detector
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
