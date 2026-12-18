cmake_minimum_required(VERSION 3.0.2)
project(rescue_control)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  rescue_planning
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
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# BehaviorTree.CPP 4.11：安装前缀默认 ~/opt/btcpp-4.11，可用 -DBTCPP_PREFIX=... 覆盖。
set(BTCPP_PREFIX "$ENV{HOME}/opt/btcpp-4.11" CACHE PATH "BehaviorTree.CPP install prefix")
list(APPEND CMAKE_PREFIX_PATH "${BTCPP_PREFIX}")
find_package(behaviortree_cpp REQUIRED)

add_message_files(FILES
  Detection2D.msg
  Detection2DArray.msg
  BlockDetection.msg
  BlockDetectionArray.msg
  FineAlignFeedback.msg
  FrameGateFeedback.msg
  MoveCommand.msg
  TimedVelCommand.msg
  PoseCommand.msg
  ServoCommand.msg
  CmdAck.msg
  MoveDone.msg
  VehicleState.msg
  VehicleEvent.msg
  FieldStatus.msg
)
generate_messages(DEPENDENCIES
  std_msgs
  geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include
  include/yolo
  /usr/include/rga
)

catkin_package(
  CATKIN_DEPENDS
    rescue_planning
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

# 上下位机串口桥：决策话题 → 串口帧，回帧 → 状态话题。无硬件依赖，主机也能编译。
add_executable(serial_bridge_node
  src/serial_bridge_node.cpp
  src/host_protocol.cpp
)
target_link_libraries(serial_bridge_node
  ${catkin_LIBRARIES}
  Threads::Threads
)
add_dependencies(serial_bridge_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

# BehaviorTree.CPP 4.11 集成冒烟测试：验证 ROS 1 + BT 4.11 的编译/链接/运行。
add_executable(bt_smoke_test src/bt_smoke_test.cpp)
set_target_properties(bt_smoke_test PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_link_libraries(bt_smoke_test
  ${catkin_LIBRARIES}
  BT::behaviortree_cpp
)
add_dependencies(bt_smoke_test
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

# 决策主节点：世界状态缓存 + 外层守卫 + 行为树 tick。
add_executable(decision_node
  src/decision_node.cpp
  src/bt_nodes/dataset_capture.cpp
  src/decision/world_model.cpp
  src/decision/motion_planner.cpp
  src/decision/field_layout.cpp
  src/bt_nodes/guards.cpp
  src/bt_nodes/log.cpp
  src/bt_nodes/motion.cpp
  src/bt_nodes/servo.cpp
  src/bt_nodes/servo_set.cpp
  src/bt_nodes/back_off.cpp
  src/bt_nodes/select_target.cpp
  src/bt_nodes/approach_block.cpp
  src/bt_nodes/fine_align.cpp
  src/bt_nodes/capture_search.cpp
  src/bt_nodes/search_for_target.cpp
  src/bt_nodes/gate_conditions.cpp
  src/bt_nodes/offset_capture.cpp
  src/bt_nodes/scatter_action.cpp
  src/bt_nodes/bump_target.cpp
  src/bt_nodes/retry_unless_hard_fail.cpp
  src/bt_nodes/frame_gate_guard.cpp
  src/bt_nodes/post_enclose_turn.cpp
  src/bt_nodes/transport_safe_zone.cpp
  src/bt_nodes/departure.cpp
)
set_target_properties(decision_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_link_libraries(decision_node
  ${catkin_LIBRARIES}
  BT::behaviortree_cpp
  dataset_recorder
)
add_dependencies(decision_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

# 双 USB 相机节点：基于 usb_cam 的内部采集实现。
add_executable(dual_usb_cam_node src/dual_usb_cam_node.cpp)
target_link_libraries(dual_usb_cam_node
  ${catkin_LIBRARIES}
  ${usb_cam_LIBRARIES}
  Threads::Threads
)

# 数据集采集独立于 RKNN 推理，主机可用合成图像验证。
add_library(dataset_recorder STATIC src/dataset_recorder.cpp)
target_include_directories(dataset_recorder PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(dataset_recorder
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  Boost::filesystem
)
add_executable(yolo_dataset_capture_node src/yolo_dataset_capture_node.cpp)
target_link_libraries(yolo_dataset_capture_node dataset_recorder)

# YOLO11 RKNN 检测节点。推理代码取自 Rockchip RKNN 样例（Apache-2.0），
# 只改了类别数、标签路径与阈值参数化，以及去掉每帧打印。
# RKNN 运行时与 RGA 只有板端（aarch64）才有，主机上自动跳过该节点。
find_library(RKNNRT_LIB rknnrt PATHS /usr/lib /usr/lib/aarch64-linux-gnu)
find_library(RGA_LIB rga PATHS /usr/lib /usr/lib/aarch64-linux-gnu)
if(RKNNRT_LIB AND RGA_LIB AND EXISTS "/usr/include/rga/im2d.h")
  # 只用 OpenCV 画 debug 带框图，不用 cv_bridge（板端导入异常）
  add_executable(yolo11_detector
    src/yolo11_node.cpp
    src/yolo/yolo11.cc
    src/yolo/postprocess.cc
    src/yolo/image_utils.c
    src/yolo/file_utils.c
  )
  target_compile_definitions(yolo11_detector PRIVATE DISABLE_LIBJPEG)
  target_include_directories(yolo11_detector PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(yolo11_detector
    ${catkin_LIBRARIES}
    ${RKNNRT_LIB}
    ${RGA_LIB}
    opencv_core
    opencv_imgproc
    dl
    Threads::Threads
  )
  add_dependencies(yolo11_detector
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
  )
  install(TARGETS yolo11_detector
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
else()
  message(STATUS "rknnrt/rga not found (host build): skipping yolo11_detector")
endif()

install(TARGETS dual_usb_cam_node serial_bridge_node bt_smoke_test decision_node
  yolo_dataset_capture_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config bt
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/virtual_mcu.py
  scripts/decision_sim.py
  scripts/serial_test.py
  scripts/field_motion_test.py
  scripts/near_align_node.py
  scripts/frame_gate_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 主机几何和观测算法验证，不启动 ROS 节点或设备。
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_transport_alignment
    test/test_transport_alignment.cpp
    src/decision/field_layout.cpp src/decision/world_model.cpp)
  if(TARGET test_transport_alignment)
    set_target_properties(test_transport_alignment PROPERTIES CXX_STANDARD 17)
    target_link_libraries(test_transport_alignment ${catkin_LIBRARIES})
    add_dependencies(test_transport_alignment ${${PROJECT_NAME}_EXPORTED_TARGETS})
  endif()
endif()
