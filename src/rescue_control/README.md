# rescue_control

智能救援机器人上位机控制逻辑包（ROS 1 / Noetic，C++）。实机使用单路 USB 相机、RKNN 检测、上下位机串口桥和行为树决策。

项目负责人已调试验证 `camera1` 单摄链路。下一步直接进行[行为树适配调试](../../doc/rescue/bt_manual_test.md)。

> 部署到实机端侧上位机前的适配事项（设备命名、权限、标定、TF、`use_sim_time`、守护进程等）见 [`doc/rescue/deployment_guide.md`](../../doc/rescue/deployment_guide.md)。
> 后续换相机、换模型或定位感知故障时，参考[单摄链路回归指南](../../doc/rescue/manual_test_guide.md)。

## 比赛行为树采图 `DatasetCapture`

正式比赛树的根流程由 `DatasetCapture` 包裹。编辑 [bt_dataset_capture.yaml](config/bt_dataset_capture.yaml) 中的 `enabled` 为 `true`，启动比赛树后，每 5 秒保存一帧到板卡本地。默认关闭。该文件中的话题、目录、频率、帧龄和编码参数均可修改，重启决策节点后生效。

```bash
roslaunch rescue_control decision.launch
```

采集从比赛树获得执行条件、开始 tick 时启动，整棵树运行期间持续。树结束、被看门狗中止或决策节点退出时停止采集，恢复执行时创建新批次。图像编码和写盘由专用线程执行，采图错误记录日志，子树按原有状态运行。

使用 `dataset_capture_config:=/path/to/config.yaml` 可指定配置。独立验证 XML 为 `bt/dataset_capture_test.xml`，在现有决策节点的运行条件满足后，仅循环执行 `Idle`。实机验证由项目负责人手动启动。

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/dataset_capture_test.xml
```

## YOLO 数据集采集节点 `yolo_dataset_capture_node`

独立节点提供 `/yolo_dataset_capture/capture_once` 服务（`std_srvs/Trigger`）。远端电脑配置为连接板卡的同一个 ROS master、并确保双方 ROS 网络可达后，执行以下命令可保存一张最近收到且未超出 `max_frame_age_sec` 的图片。成功时 `success: true`，`message` 返回板卡上的完整图片路径。无图、断流超时或写盘失败时返回 `success: false` 和原因。

```bash
rosservice call /yolo_dataset_capture/capture_once "{}"
```

在独立采图 YAML 中设置 `continuous_enabled: false` 可切换为仅远程触发。默认值为 `true`，连拍期间也支持单拍。修改后重启节点生效。手动触发会保存仍在帧龄限制内的最近图像，短时间连续调用可能得到内容相同、文件名不同的图片。

在已运行相机节点的板卡上，加载工作空间后手动启动采集。默认启动即低频连拍，按 `Ctrl+C` 停止。采集入口只启动采图节点，输出目录位于运行该节点的机器上。

```bash
roslaunch rescue_control yolo_dataset_capture.launch
```

可编辑 [yolo_dataset_capture.yaml](config/yolo_dataset_capture.yaml)，也可使用 `roslaunch rescue_control yolo_dataset_capture.launch config:=/path/to/capture.yaml` 加载自己的配置。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `image_topic` | `/camera1/image_raw` | `sensor_msgs/Image` 话题，支持 `rgb8`、`bgr8`、`mono8` |
| `continuous_enabled` | `true` | 低频连拍开关，`false` 时仅手动触发 |
| `output_dir` | `~/.ros/yolo_dataset` | 本地保存根目录，支持绝对路径及 `~/` |
| `capture_hz` | `1.0` | 采样频率（Hz），每次最多保存一张新图 |
| `max_frame_age_sec` | `1.0` | 图像在节点内允许等待的最长时间（秒），超时跳过 |
| `image_format` | `jpg` | 输出格式，可改为 `png` |
| `jpeg_quality` | `95` | JPEG 质量，范围 0–100 |
| `png_compression` | `3` | PNG 压缩级别，范围 0–9 |

每次启动创建 `<output_dir>/capture_<批次>/images/`，日志显示实际目录和保存数量。图片以帧时间戳和序号命名，保留相机分辨率，可取回主机后标注。

## 单摄采集节点 `dual_usb_cam_node`

- 实机只启用 `camera1`。现有节点和 launch 沿用 `dual_usb_cam` 命名，仍保留历史兼容参数，采集与检测的 `camera2_enabled` 均为 `false`。
- 直接使用 `usb_cam` 的内部采集实现（V4L2 + FFmpeg 解码），不自行封装 V4L2 / `cv::VideoCapture`。
- 通过 `image_transport::CameraPublisher` 同时发布图像与 `camera_info`，支持 `image_transport` 的压缩传输插件。

话题（`<camera_name>` 由 launch 参数决定，默认启用的相机名是 `camera1`）：

| 话题 | 类型 |
|---|---|
| `/<camera_name>/image_raw` | `sensor_msgs/Image` |
| `/<camera_name>/camera_info` | `sensor_msgs/CameraInfo` |

### 依赖

```bash
sudo apt install ros-noetic-usb-cam v4l-utils
```

`usb_cam` **0.3.7** 已包含运行所需依赖（`camera_info_manager`、`image_transport`、FFmpeg 库等）。注意 aliyun 的 ROS 镜像只到 0.3.6，需用 ustc 源；节点按 0.3.7 的 `UsbCam::start()` 签名编写，0.3.6 下无法编译。

### 编译

```bash
source /opt/ros/noetic/setup.bash
cd ~/ROS/rescue_robot
catkin build rescue_control
source devel/setup.bash
```

### 运行

```bash
# 默认 /dev/video0
roslaunch rescue_control dual_usb_cam.launch
```

实机使用 `camera1_*` 参数：

| 参数 | 含义 | 默认 |
|---|---|---|
| `device` | 设备节点 | `/dev/video0` |
| `name` | 相机名，决定话题前缀与 camera_info 名 | `camera1` |
| `width` / `height` | 分辨率 | 1280×720 |
| `framerate` | 请求帧率 | 60 |
| `pixel_format` | `yuyv` / `uyvy` / `mjpeg` / `rgb24` / `grey` | `mjpeg` |
| `io_method` | `mmap` / `read` / `userptr` | `mmap` |
| `frame_id` | 图像 TF 帧名 | `camera1_link` |
| `camera_info_url` | 标定文件 URL；留空表示不加载 | 空 |
| `topic` | 图像基话题名 | `image_raw` |
| `focus_auto` | `-1` 不改驱动，`1` 自动对焦，`0` 手动 | `-1` |
| `exposure_auto` | `-1` 不改驱动；取值以 `v4l2-ctl --list-ctrls-menus` 为准（UVC 常见 `1`=手动、`3`=自动） | `-1` |

### 相机能力查询与参数配置

launch 里的分辨率/格式/帧率必须是驱动报告支持的值。填了不支持的值时，`usb_cam` 多数情况只打印警告，
驱动按协商值出图，不会报错退出——先查、再配、最后核对实际生效值。

```bash
v4l2-ctl --list-devices
```

```bash
v4l2-ctl -d /dev/video0 --list-formats-ext
```

```bash
v4l2-ctl -d /dev/video0 --list-ctrls-menus
```

```bash
v4l2-ctl -d /dev/video0 --get-fmt-video
```

依次用途：设备列表（一台 UVC 相机通常两个节点：采集 + metadata）；支持的像素格式/分辨率（`Discrete`）/声明帧率；
曝光/亮度/对焦等控制项及其菜单索引；运行中实际协商到的格式（用来核对是否与 launch 一致）。

查询结果与 launch 参数的对应：

| 查询结果 | launch 参数 | 取值规则 |
|---|---|---|
| `Size: Discrete WxH` | `cameraN_width` / `cameraN_height` | 只能填列出的离散值 |
| `[n]: 'MJPG'` / `'YUYV'` | `cameraN_pixel_format` | `YUYV`→`yuyv`、`MJPG`→`mjpeg`、`UYVY`→`uyvy`、`RGB3`→`rgb24`、`GREY`→`grey` |
| `Interval: Discrete ...` | `cameraN_framerate` | 按驱动支持值配置，实际帧率从话题测量 |
| `exposure_auto` 菜单项 | `cameraN_exposure_auto` | `-1` 不改；否则填菜单索引（以输出为准） |
| 是否存在 `focus_auto` 控件 | `cameraN_focus_auto` | 定焦相机没有该控件，保持 `-1` |
| `brightness` / `gain` / `white_balance_*` | 无（launch 未暴露） | 用 `v4l2-ctl -c <ctrl>=<值>` 设置 |

- `pixel_format` 是驱动侧采集格式；发布到 ROS 的编码由 `usb_cam` 转换决定（端侧为 `rgb8`）。
  也可用 `rostopic echo -n1 /camera1/image_raw/encoding` 复核。
- metadata 节点上 `--list-formats-ext` 没有输出，可据此确认该填哪个设备节点。
- 曝光/增益等 V4L2 设置是驱动层状态：节点重启通常保留，拔插相机或断电后回默认，需要固定时写进启动脚本。
- 当前板卡采集配置为 **1280×720 + `mjpeg`**，使用压缩采集以控制 USB 带宽。
  `mjpeg` 在 `usb_cam` 0.3.7 下走 FFmpeg 解码，每帧刷 `No accelerated colorspace conversion` 类警告，属已知现象，不影响出图；
  带宽按 `宽×高×2×帧率` 估算 YUYV 侧（640×480 单路约 10 MB/s），mjpeg 压缩后实际占用的等时带宽远低于该值。

完整查询与配置流程（含带宽核算、参数试探记录表）见
[`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md) 阶段 B。

### 验证

```bash
rostopic hz /camera1/image_raw
rqt_image_view /camera1/image_raw
rosrun image_transport republish raw in:=/camera1/image_raw compressed out:=/camera1/image_raw
```

### 标定

```bash
rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.025 \
  image:=/camera1/image_raw camera:=/camera1
```

标定结果保存为 YAML 后，通过 `camera1_info_url:=file:///path/to/camera1.yaml` 加载。
`config/camera_calibration_example.yaml` 提供了文件格式示例。

### 注意事项

- `/dev/videoX` 会随上电顺序变化，重新部署时可参考部署指南固定采集设备名。一个 UVC 相机通常暴露采集和 metadata 两个节点，`camera1_device` 应指向采集节点。
- `color_format` 是 `usb_cam` 0.3.7 新增的参数（`yuv420p`/`yuv422p`），节点默认取 `yuv422p` 且 launch 未暴露；如需改动用 `_camera1/color_format:=...` 传参。
- `usb_cam` 在采集 `select` 超时（5 s，如相机掉线）时会直接调用 `exit()` 终止整个进程。需要自动恢复时可用 `respawn:=true`，或在外部用守护进程拉起。
- 正常单摄启动时记录 `1 camera(s) started`。若已启用的采集设备均启动失败，节点以退出码 1 结束。

## YOLO11 RKNN 检测节点 `yolo11_detector`

实机订阅 `/camera1/image_raw`，逐帧做 NPU 推理并发布 `/camera1/detections`。远端物块定位、近距校准和框口判定共用这路检测。

话题（`<camera_name>` 由参数决定，默认只启用 `camera1`）：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/<camera_name>/image_raw`（订阅） | `sensor_msgs/Image` | 仅支持 `rgb8` / `bgr8`，其他编码告警并跳过 |
| `/<camera_name>/detections`（发布） | `rescue_control/Detection2DArray` | 每帧一条，`header` 与输入图像一致；无目标时为空数组 |
| `/<camera_name>/debug_image`（发布） | `sensor_msgs/Image` | 画了框与原图同尺寸的 `rgb8` 图像，`cameraN/publish_debug_image` 开启才发布 |

板端参数以板卡 `launch/yolo11_detector.launch` 为准。当前板卡使用 `/opt/models/modelv2.rknn`，置信度阈值为 `0.55`。表中同时保留主机检出的 launch 默认值，便于区分运行环境。

| 参数 | 含义 | 主机 launch 默认值 |
|---|---|---|
| `model_path` | `.rknn` 模型路径（**必填**） | `/opt/models/best_rk3588_i8.rknn` |
| `label_path` | 4 行类别标签（material/danger/core/casualty） | `config/rescue_labels.txt` |
| `conf_threshold` | 置信度阈值 | `0.8` |
| `nms_threshold` | NMS IoU 阈值 | `0.45` |
| `cameraN/publish_debug_image` | 该路是否发布带框图 `/<camera_name>/debug_image`（逐路独立） | `false` |
| `cameraN/enabled` / `name` / `image_topic` / `detection_topic` / `debug_topic` | 每路相机配置 | 见 launch |

带框图用 OpenCV（`core`+`imgproc`）绘制，**不用 `cv_bridge`**：直接拷 RGB 缓冲到 `cv::Mat`，画框后按 `rgb8` 发布。框颜色按类别固定（material 绿 / danger 红 / core 黄 / casualty 蓝），线宽和字号随图像宽度缩放，标注为 `类别 置信度`。

> debug 图用 `image_transport` 发布，所以可以订阅 `/cameraN/debug_image/compressed` 省带宽——远程看图用这个，raw 一帧几 MB，卡。
> 副作用：`image_transport` 会把每帧也推给 `compressedDepth` 插件，任何会枚举传输方式的查看器（如 `rqt_image_view`）一订阅 `/cameraN/debug_image/compressedDepth`，节点就会每帧刷一条
> `Compressed Depth Image Transport - Compression requires single-channel 32bit-floating point or 16bit raw depth images (input format is: rgb8)`。
> 这是该插件对非深度图的固有告警，**忽略即可**，不影响发布与推理。相机节点的 `/cameraN/image_raw` 同样如此。

调试时打开：

```bash
roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true
```

```bash
rosrun image_view image_view image:=/camera1/debug_image _image_transport:=compressed
```

推理代码取自 Rockchip RKNN 样例（`doc/yolo/yolo11/cpp`，Apache-2.0），只改了：类别数 80→4、标签路径参数化、置信度/NMS 参数化、去掉每帧打印、letterbox 填充改用 CPU（板载 librga 的 `imfill` 不可用，原代码的失败回退也是 CPU 填充）。**预处理（letterbox 640×640、pad 114、RGB、不归一化）与后处理（DFL/NMS/坐标反算）保持原样。**

依赖：板端 `librknnrt.so`（1.6.0）、`librga`、`/usr/include/rga`。模型文件不入库，放在 `/opt/models/`。

```bash
roslaunch rescue_control yolo11_detector.launch
```

```bash
rostopic echo -n1 /camera1/detections
```

```bash
rostopic delay /camera1/detections
```

## 上下位机串口桥 `serial_bridge_node`

按下位机规定的协议（[`doc/commu/上位机协议_v2.md`](../../doc/commu/上位机协议_v2.md)）把决策话题编成串口帧发出去，并把回帧解析成 ROS 话题。协议实现见 `include/rescue_control/host_protocol.h`（帧格式、校验和、流式重同步解析），节点只做"话题 ↔ 帧"的映射。

**下行**（决策层发布，节点订阅）：

| 话题 | 类型 | 对应帧 |
|---|---|---|
| `/decision/cmd_vel` | `geometry_msgs/Twist` | `CMD_VEL`（0x01）持续速度 |
| `/decision/cmd_vel_time` | `rescue_control/TimedVelCommand` | `CMD_VEL_TIME`（0x02）定时速度 |
| `/decision/cmd_move` | `rescue_control/MoveCommand` | `CMD_MOVE`（0x03）开环定点 |
| `/decision/cmd_pose` | `rescue_control/PoseCommand` | `CMD_POSE`（0x07）场地系速度 + 车头朝向 + 自转 |
| `/decision/cmd_servo` | `rescue_control/ServoCommand` | `CMD_SERVO`（0x04）舵机 |
| `/decision/estop` | `std_msgs/Bool` | `ESTOP`（0xFF）急停，`true` 才发 |

**上行**（节点发布）：

| 话题 | 类型 | 对应帧 | 备注 |
|---|---|---|---|
| `/vehicle/ack` | `rescue_control/CmdAck` | `ACK`（0x00） | `result`：0 成功 / 1 帧错 / 2 不支持 / 3 模式拒绝 |
| `/vehicle/move_done` | `rescue_control/MoveDone` | `MOVE_DONE`（0x08） | 只有 0x02 / 0x03 会有 |
| `/vehicle/field_status` | `rescue_control/FieldStatus` | `FIELD_STATUS`（0x01） | 出生点与红蓝方，latched |
| `/vehicle/state` | `rescue_control/VehicleState` | `STATE`（0x02） | 控制源 0 遥控 / 1 上位机 / 2 强制停车 |
| `/vehicle/event` | `rescue_control/VehicleEvent` | `EVENT`（0x06） | `code=2` 急停已生效；`code=3` `CMD_POSE` 超时（已停车退出场地系模式） |
| `/vehicle/uptime` | `std_msgs/UInt32` | `PONG`（0x0F） | 下位机开机毫秒数，变小说明重启过 |
| `/vehicle/online` | `std_msgs/Bool` | — | `PING`/`PONG` 判活结果，latched |

**坐标与单位**：控制速度接口的轴向统一为 `+x` 向前、`+y` 向左、俯视逆时针为正，与 `/block_perception/odom_aligned` 各轴同向；单位 m/s、rad/s、cm。下位机已同步为同一约定，节点**直通、不做轴交换**，只把 m/s 换成 cm/s、rad/s 换成 mrad/s。也就是说 `twist.linear.x=0.2` 是前进 20 cm/s，`twist.linear.y=0.2` 是左移 20 cm/s，`MoveCommand{x_cm:20}` 是向前 20 cm。

`cmd_pose` 使用场地系（与 `odom_aligned` 同向：`+x` 前、`+y` 左、俯视逆时针为正），同样**只换单位不换轴**——`vx_w/vy_w` m/s → cm/s（限幅 ±1.3 m/s）、`yaw` rad → 0.1°（归一到 0~3600）、`wz` rad/s → mrad/s（限幅 ±13 rad/s）。下位机按 `vx_body = vx_w·cos(yaw) + vy_w·sin(yaw)`、`vy_body = −vx_w·sin(yaw) + vy_w·cos(yaw)` 变换到车体系，并把平移等比缩到 `|v_xy| ≤ 130 − 10·|wz|` 保证自转优先。

参数（见 `launch/serial_bridge.launch`）：

| 参数 | 含义 | 默认 |
|---|---|---|
| `port` / `baudrate` | 串口设备与波特率 | `/dev/ttyS0` / `921600` |
| `cmd_vel_topic` 等 6 个 | 下行话题名，留空即不订阅该类指令 | 见上表 |
| `vel_rate` | `cmd_vel` 重复发送频率 | `50.0` Hz |
| `cmd_vel_timeout` | 多久没收到 `cmd_vel` 就补发零速 | `0.2` s |
| `pose_rate` | `cmd_pose` 重复发送频率（协议建议 10 Hz） | `10.0` Hz |
| `cmd_pose_timeout` | 多久没收到 `cmd_pose` 就停发（下位机再 300 ms 自停并回 `EVENT(3)`） | `0.3` s |
| `ping_period` / `offline_timeout` | 判活周期 / 判离线阈值 | `0.2` s / `0.5` s |
| `reconnect_interval` | 串口打不开或断开后的重试间隔 | `1.0` s |
| `auto_field_ack` | 收到 `FIELD_STATUS` 自动回 `HOST_ACK` | `true` |

板载串口是 `/dev/ttyS0`（不是 USB 转串口），运行用户需在 `dialout` 组才能打开；板卡上 `cat` 用户已加入该组，
直接 `rosrun` 即可（未加入时用 `sudo -E rosrun ...`，`-E` 保留 ROS 环境变量）。部署值按 50 Hz 重发、0.2 s 超时停车，比默认仿真调参更灵敏。

**安全相关行为**（协议本身没有超时保护，都在节点这一侧兜）：

- 串口一打开、以及节点退出前，都补发一帧零速 `CMD_VEL`，避免下位机保留上一条速度。
- `CMD_VEL` 没有 ACK，因此按 `vel_rate` 重复发送最新指令抵抗丢帧；超过 `cmd_vel_timeout` 没有新指令就补一帧零速并停发。
- `CMD_POSE` 按 `pose_rate`（10 Hz）重复发送；超过 `cmd_pose_timeout` 就停发，不在桥侧补零速——下位机 300 ms 收不到会自停、退出场地系模式并回 `EVENT(3)`，桥收到后同样清除缓存。
- `CMD_POSE` 与 `CMD_VEL` / `CMD_VEL_TIME` / `CMD_MOVE` 在下位机侧互斥（收到后者就退出场地系模式）。桥这里也做同样的取舍：收到 `cmd_pose` 就停发 `cmd_vel`，收到速度类指令就停发 `cmd_pose`，避免两类帧互相打断。
- 发出 `CMD_MOVE` / `CMD_VEL_TIME` 后进入"动作中"状态，此期间的 `cmd_vel` / `cmd_pose` 不发送（否则会把动作打断），直到收到对应 `MOVE_DONE`、`ACK(result≠0)` 或超过预估时长 + 3 s。
- 急停 `ESTOP` 与 `EVENT(2)` 都会清掉速度与场地系缓存。
- 串口断开（拔线、下位机复位）自动重连，重连后先发零速。

```bash
roslaunch rescue_control serial_bridge.launch
```

```bash
rostopic pub -1 /decision/cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}}'
```

```bash
# 场地系 +x 方向 0.5 m/s、车头朝 +y（90°）、自转 0.3 rad/s，按 10 Hz 持续发
rostopic pub -r 10 /decision/cmd_pose rescue_control/PoseCommand '{vx_w: 0.5, vy_w: 0.0, yaw: 1.5708, wz: 0.3}'
```

```bash
rostopic echo /vehicle/ack /vehicle/field_status /vehicle/online
```

**联调方式**：没有实车时用仓库里的虚拟下位机 `scripts/virtual_mcu.py` 起一对 PTY，它按协议回 `PONG`/`ACK`/`MOVE_DONE`，`CMD_POSE` 会在 300 ms 无新帧时回 `EVENT(3)`，并在退出时打印收到的下行帧：

```bash
rosrun rescue_control virtual_mcu.py                     # 打印 /dev/pts/N，Ctrl-C 退出并汇总
rosrun rescue_control serial_bridge_node _port:=/dev/pts/N
```

步骤与判据见 [`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md) 阶段 G；编解码已按协议文档 §10 的用例逐字节校验，并验证了半帧、坏帧头、`SUM` 错、`LEN` 超限的重同步行为。

**决策层模拟**：`scripts/decision_sim.py` 只用 `/decision/cmd_vel`、`/decision/cmd_vel_time`、`/decision/cmd_servo` 三条话题组合出一段完整行为，用来验证实车链路（约 19 s）：

```bash
rosrun rescue_control decision_sim.py
```

```bash
# 只验链路和连续速度（轮子架空）
rosrun rescue_control decision_sim.py --speed 0.15 --no-servo --no-timed
```

序列：直行 → 原地左转 → 斜向 → 横移 → 停发 1.2 s（验超时补零速）→ 两次 `cmd_vel_time`（验 `ACK`/`MOVE_DONE`）→ 两个舵机扫描 → 边走边转 + 中途动舵机 → 停车。

脚本按桥的约定组织：`cmd_vel` 以 `--rate`（默认 20 Hz）持续发布；`cmd_vel_time` 发出后等 `MOVE_DONE` 再继续；组合动作里舵机分步与速度发布交错，避免自身阻塞触发超时停车。日志里 `>>>` 是本脚本发出的指令，`<<<` 是 `/vehicle/*` 回报，行首为相对启动的秒数。参数：`--speed`（基准速度，序列中各速度按它缩放）、`--rate`、`--servo-step`（默认 15°）、`--wait-online`、`--no-servo`、`--no-timed`。

判据：`/vehicle/online` 全程为 `true`；`cmd_vel_time` 的 `ACK`/`MOVE_DONE` 的 `seq` 与下发一致、`result=0`；实车动作方向与序列标签一致（前进/左转/左前方/左横移）。

**套取框独立验收**见 [新框标定与测试](../../doc/rescue/frame_servo.md)。2 号舵机限位为 110°～150°。使用 `bt/frame_servo_test.xml` 逐姿态检查。旧的 `field_motion_test.py` 已改为向 2 号发送常态和套取角，仍会驱动底盘。

## 决策主节点 `decision_node`

行为树决策层。外层使能判定 + 树外看门狗，内部按流程拆成可单独测试的子树。

- 世界状态：订阅 `/vehicle/online`、`/vehicle/state`、`/vehicle/field_status`、`/vehicle/event`、`/block_perception/odom_aligned`、`/block_perception/blocks_camera`。
- 四个使能条件：车辆在线、控制源为上位机（`source=1`）、无急停事件、已收到 `FIELD_STATUS`。
- 树外看门狗：条件不满足时 `haltTree()`，并按 `zero_on_abort` 补发一帧零速。
- 急停锁存：收到 `EVENT code=2` 后不再使能，必须重启节点。
- 流程子树内部自带 `RunOnce`，每个流程只执行一次；单独加载流程 XML 测试也不会反复重跑。

已实现流程：

| 流程 | 文件 | 行为 |
|---|---|---|
| 零 | `bt/flows/departure.xml` | 使能后先初始化至 110°，再越障 |
| 一 | `bt/flows/charge_center.xml` | 冲中心前切 145°，质心修正、到距自转后回 110° |
| 二 | `bt/flows/capture_blocks.xml` | 110° 搜索、对准、框口确认，再切 145° 围住 |
| 三 | `bt/flows/transport_safe_zone.xml` | 保持套取位预推，145° 运输，135° 释放前推 |
| 独立 | `bt/frame_servo_test.xml` | 逐姿态执行一轮，回到 110° |

正式树在流程一之后进入首轮套取与运输，再循环流程二和流程三。备用补打散子树只供独立调试。

> 板卡上的 `decision.launch` / `near_align.launch` 已按实车调好，**以板卡实际值为准**。
> 下面列出的默认值来自当前主机与板卡同步后的 launch；实机调参前先以板卡为准。

```bash
roslaunch rescue_control decision.launch
```

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `tree_file` | `$(find rescue_control)/bt/main.xml` | 行为树 XML；直接 `rosrun` 时必须用 `_tree_file:=...` 传入 |
| `tick_rate` | `20.0` | tick 频率（Hz） |
| `zero_on_abort` | `true` | 中止时是否补发零速 |
| `cruise_speed` | `0.7` | 巡航线速度（m/s），一场比赛以此为准 |
| `charge_distance` | `2.0` | 流程一直线位移目标（m），从整个出发过程起算 |
| `servo_id` | `2` | 舵机编号；实机安装的是 2 号舵机 |
| `lift_angle_deg` | `110.0` | 抬框角度；标定值：常态 110°、抬起 110°、放下框住 145° |
| `lift_settle` | `1.0` | 发舵机指令后等待机构到位的秒数 |
| `odom_topic` | `/block_perception/odom_aligned` | 里程计话题；留空则流程零/一/二都会失败 |
| `odom_timeout` | `0.5` | 里程计最大允许中断时长（s），超时立即停车 |
| `blocks_topic` | `/block_perception/blocks_camera` | 相机系检测话题；留空则视觉伺服关闭（流程一退化为航向保持直行） |
| `blocks_timeout` | `0.4` | 检测最大允许中断时长（s），超时按“无目标”处理 |
| `servo_gain` | `1.5` | 方位误差 → 角速度的增益（(rad/s)/rad） |
| `servo_max_wz` | `0.5` | 伺服角速度上限（rad/s） |
| `servo_yaw_offset_deg` | `0.0` | 相机光轴相对车头方向的偏角，左正；实机标定后填 |
| `servo_range_min` | `0.4` | 有效检测距离下限（m） |
| `servo_range_max` | `1.5` | 有效检测距离上限（m） |
| `servo_hold_gain` | `1.0` | 流程一无目标时用里程计保持航向的增益；0 关闭 |
| `servo_hold_max_wz` | `0.5` | 航向保持的角速度上限（rad/s） |
| `scatter_turn_deg` / `scatter_turn_dir` | `360.0` / `-1` | 流程一到距后顺时针旋转 |
| `scatter_turn_wz` / `scatter_turn_timeout` | `2.5` / `8.0` | 原地自转速度与超时 |
| `scatter_rest_angle_deg` / `scatter_rest_settle` | `110.0` / `0.2` | 自转完成后恢复搜索 |
| `slam_enable` | `true` | 历史兼容参数，正式树未调用备用补打散 |
| `slam_lift_angle_deg` / `slam_lift_settle` | `110.0` / `0.6` | 抬起角度（度）与等待时间（s） |
| `slam_down_angle_deg` / `slam_down_settle` | `145.0` / `0.8` | 备用打散角与等待时间 |
| `slam_cycles` | `1` | 抬落次数 |

> `near_feedback_timeout` 复用 `fine_feedback_timeout`（默认 0.3 s），不单独暴露。

**流程零参数**（越障出发）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `departure_speed` | `0.25` | 越障速度（m/s），独立于 `cruise_speed` |
| `departure_distance` | `0.7` | 从出发点到过完减速带的直线距离（m）；会从 `charge_distance` 中扣除 |
| `departure_timeout` | `20.0` | 越障总超时（s） |
| `departure_yaw_kp` | `2.0` | 航向误差比例增益 |
| `departure_yaw_kd` | `0.10` | 航向角速度阻尼 |
| `departure_yaw_rate_alpha` | `0.30` | 角速度低通系数 |
| `departure_max_wz` | `0.5` | 边走边修的角速度上限（rad/s） |
| `departure_deadband_deg` | `0.8` | 航向误差死区（度） |
| `departure_stop_threshold_deg` | `8.0` | 超过该误差就停车原地转正；0 关闭该模式 |
| `departure_rotate_max_wz` | `0.4` | 原地转正的角速度上限（rad/s） |
| `departure_stop_settle` | `0.15` | 转正前后停稳时间（s） |
| `departure_exit_tol_deg` | `3.0` | 交给流程一前的最终对准容差（度） |
| `departure_align_timeout` | `5.0` | 最终对准超时（s） |

参数经根黑板注入 XML，改值只改 launch，不用重新编译。

### 流程二：套取物块（宏观框架）

每轮先恢复 110° 搜索常态，近端直接对准，远端先粗靠近再对准。框口判定单块或偏移确认成功后直接切到 145°。需要打散时用 145° 打散，再回常态重试。

流程二的参数（`decision.launch`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `backoff_speed` | `0.5` | 倒车速度（m/s）；当前按负 `linear.x` 倒车设计，实车需确认下位机支持 |
| `backoff_max_distance` | `1.0` | 最大倒车距离（m） |
| `backoff_view_range_min` / `_max` | `0.7` / `1.2` | 判定“看得见目标”的距离带（m） |
| `backoff_view_lateral` | `0.6` | 允许的横向偏移（m） |
| `backoff_view_stable` | `0.3` | 稳定看到目标的时间（s） |
| `backoff_unwind_wz` | `0.5` | 原地回正流程一自转航向的角速度（rad/s） |
| `backoff_unwind_tol_deg` | `1.0` | 回正角度容差（度）；达到后才开始直线倒车 |
| `target_class_mask` | `1` | 目标类别位掩码：bit0 material / bit1 danger / bit2 core / bit3 casualty |
| `target_min_conf` | `0.7` | 目标最低置信度 |
| `target_range_min` / `_max` | `0.5` / `1.3` | 选目标距离带（m） |
| `target_corridor_deg` | `35.0` | 车头前向走廊（度） |
| `isolation_radius` | `0.3` | 孤立度判定半径（m） |
| `approach_speed` | `0.5` | 粗靠近速度（m/s） |
| `approach_gain` / `approach_max_wz` | `2.2` / `0.5` | 粗靠近航向伺服 |
| `approach_standoff` | `0.2` | 交给近距校准的停止距离（m） |
| `approach_align_tol_deg` / `_dwell` | `3.0` / `0.2` | 停止时的方位容差与保持时间 |
| `lock_gate` / `lock_timeout` | `0.15` / `1.5` | 目标关联门限（m）与丢失超时（s） |
| `approach_timeout` | `10.0` | 粗靠近超时（s） |
| `fine_align_topic` | `/decision/fine_align_feedback` | 近距校准反馈话题 |
| `fine_feedback_timeout` | `0.3` | 反馈最大中断（s），超时立即停车 |
| `fine_wait_timeout` | `3.0` | 等首帧反馈的时间（s） |
| `fine_timeout` | `15.0` | 近距校准总超时（s） |
| `fine_vx_max` / `_vy_max` / `_wz_max` | `0.3` / `0.3` / `0.3` | 决策层对反馈速度的限幅 |
| `fine_min_confidence` | `0.3` | `ready_to_enclose` 需要的最低置信度 |
| `fine_stop_settle` | `0.2` | ready 后零速稳定时间（s） |
| `enclose_angle_deg` / `enclose_settle` | `145.0` / `1.0` | 落下角度与等待时间 |
| `max_attempts` | `2` | “后退 → 选块 → 靠近 → 校准”整体重试次数 |

**近距校准锚点**：校准算法在独立节点 `near_align_node.py` 里，decision_node 只消费
`rescue_control/FineAlignFeedback`：

```
std_msgs/Header header
bool valid
bool ready_to_enclose
bool target_in_frame    # 近端目标区域标志，流程一已不再使用
float32 vx, vy, wz     # 车体系速度建议
float32 err_u, err_v   # 归一化图像误差（目标锚点 - 区域中心），流程一用 err_u 做横向伺服
float32 confidence
string state
```

`FineAlign` 节点对反馈速度做限幅、检查里程计与反馈新鲜度；`ready_to_enclose` 时立即零速，
等待 `fine_stop_settle` 后返回成功，随后执行抬框/落框。校准节点掉线或反馈超时会直接失败，
重试次数用尽后树进入失败，不会盲走。

远端定位和近端校准共用 `/camera1/detections`。近端校准从图像下部筛选候选，`near_min_v` 是归一化图像纵坐标下限，默认 0.52。落框后观察邻块用 `decision.launch` 中的 `post_enclose_min_v`。相机视角改变后，按 `camera1` 的画面核对近距锚点、框口四角和落框后观察区。

```bash
roslaunch rescue_control near_align.launch
```

```bash
# 实机标定“框内目标区域”：把物块摆到框内目标位置，看 /camera1/debug_image 的框中心
roslaunch rescue_control near_align.launch u_center:=0.5 v_center:=0.5 u_tol:=0.05 v_tol:=0.06
```

校准节点用归一化图像坐标的 2x2 增益矩阵把框中心误差映射成 `vx/vy`，默认只保留对角项；
相机装斜或需要更复杂的策略时，直接改 `near_align_node.py` 或另写一个节点发布同样的消息，
行为树和 decision_node 不用改。

**框口判定**使用 `/camera1/detections` 和 110° 搜索姿态下的框口多边形，发布 `/decision/frame_gate_feedback`。新框四角尚待现场复核。

```bash
# 近端校准 + 框口判定一起启动（默认 enable_frame_gate=true）
roslaunch rescue_control near_align.launch

# 只调框口判定（必须先标定并置 frame_calibrated:=true）
roslaunch rescue_control frame_gate.launch frame_calibrated:=true

# 只调搜索动作（先把轮子架空；需要框口节点已运行）
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/capture_search_test.xml

# 看框口判定
rostopic echo /decision/frame_gate_feedback
```

框口标定和完整调试步骤见
[`doc/rescue/bt_manual_test.md`](../../doc/rescue/bt_manual_test.md) 的 2.9 节。

框口节点参数（`frame_gate.launch`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `frame_calibrated` | `true` | 保留原框标记，新框四角待复核 |
| `frame_u1..frame_v4` | 板端原框坐标 | 110° 框口四角归一化坐标，顺时针 |
| `inside_margin` | `0.015` | 完整落入框口后还要离边的安全距离 |
| `single_w` | `0.10` | 单块归一化宽度，用于间隙门槛 |
| `min_gap_ratio` | `0.5` | 两块间隙 ≥ 该值×`single_w` 才走微调 |
| `target_class_mask` / `danger_class_mask` | `1` / `2` | material / danger |
| `k_vx_u` / `k_vx_v` / `k_vy_u` / `k_vy_v` | `0` / `-0.75` / `-0.5` / `0` | 图像方向到车体微调方向 |

决策层搜索参数（`decision.launch`）：`capture_micro_speed`、
`capture_micro_step_distance`、`capture_micro_max_steps`、`capture_micro_settle`、
`capture_suitable_dwell`、`capture_push_speed`、`capture_push_distance`、
`capture_push_settle`、`capture_slam_lift_angle_deg`、`capture_slam_down_angle_deg`、
`capture_backoff_speed`、`capture_backoff_distance`、`capture_max_cycles`、
`capture_timeout`。

单独跑流程二（不跑流程一）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/capture_blocks.xml
```



**独立抬框**可单独加载 `bt/flows/lift_frame.xml`。正式套取在框口确认后用 `enclose_angle_deg` 直接落框，详见[新框标定与测试](../../doc/rescue/frame_servo.md)。

**视觉伺服**：每个 tick 取最新 `blocks_camera`，在有效距离带内按置信度加权求整堆质心，
把质心方位（相机系）加 `servo_yaw_offset_deg` 转到车体系，得到 `wz = clamp(gain·θ, ±max_wz)`；
方位超过约 60° 时原地转，否则保持巡航速度。检测超过 `blocks_timeout` 没有更新时退化为直行并打日志。
停车仍只看里程计直线位移，因此伺服只负责"对准"，不改变何时停。

`servo_yaw_offset_deg` 的标定：把一块物块放在**车头正前方**约 0.8 m，看
`rostopic echo -n1 /block_perception/blocks_camera` 的 `bearing_deg`。接近 0 说明相机光轴与车头基本一致（保持默认 0）；
若明显非 0，把它填进去（例：物块在车头正前方时 `bearing_deg=+45`，说明相机光轴偏向车头左侧 45°，应填 `45`；
`bearing_deg=-45` 则填 `-45`）。

**里程计依赖**：流程一按里程计直线位移停车，流程二的后退、粗靠近、选目标也都依赖里程计，
必须由板卡感知栈发布 `/block_perception/odom_aligned`。
里程计在流程启动后 5 s 内仍未出现、或运行中中断超过 `odom_timeout`，动作节点会补零速并让流程失败
（树随后进入 `Idle`），不会盲走。检测缺失不会让流程一停车，只会退化为直行；流程二检测缺失会
在 `lock_timeout` 后停车失败。

无 MCU 的验收（逐条发布后看节点日志）：

```bash
rostopic pub -1 /vehicle/online std_msgs/Bool "data: true"
```

```bash
rostopic pub -1 /vehicle/state rescue_control/VehicleState "{source: 1}"
```

```bash
rostopic pub -1 /vehicle/field_status rescue_control/FieldStatus "{spawn_id: 2, safe_zone: 1}"
```

```bash
rostopic pub -1 /vehicle/event rescue_control/VehicleEvent "{code: 2}"
```

预期迁移：`IDLE: waiting (...) → ARMED: spawn=2 safe_zone=1 → [flow1] charge toward center → [flow1] charge finished → Idle → ABORT: ...`

实机流程一/流程二手调与验收步骤见 [`doc/rescue/bt_manual_test.md`](../../doc/rescue/bt_manual_test.md)；
第 3 节是“现象 → 原因 → 调参”的诊断指南（日志读法、各阶段症状表、参数增减效果、调参顺序与诊断命令），
第 4 节是全部配置参数的分组详解与调参思路（运行框架、数据源、流程一/二各阶段、近距校准、舵机、串口桥联动）。

只跑流程一（不跑整棵比赛树，便于单独调试）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/charge_center.xml
```

实机简单动作测试树（前进 3 s → 原地旋转 3 s → 待机，只执行一次）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/simple_motion_test.xml
```

速度与时长直接改 `bt/simple_motion_test.xml` 里的 `vx` / `wz` / `duration`，不需要重新编译。`RunOnce` 保证树只执行一次；完成后重新切 HOST 不会重跑，需要重启节点。

> 命令行里不要写 `$(find rescue_control)`：那是 roslaunch 文件内的语法，bash 会把它当命令替换执行并得到空串。
> 命令行用 `$(rospack find rescue_control)` 或直接写绝对路径。


## 端侧手工测试

完整步骤、判据与验收记录表见 [`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md)：

| 阶段 | 内容 | 关卡 |
|---|---|---|
| A | 假图 + 模型自检（不依赖相机） | 输入/输出频率一致，类别仅四类 |
| B | 单相机采集 + 能力查询与参数配置 | `rgb8`、时间戳正常，记录实测帧率和协商格式 |
| C | 单相机采集设备识别 | 确认采集节点。配置了固定路径时检查重启后仍可用 |
| D | 实时检测 | 检测频率≈相机频率、`rostopic delay` 不增长 |
| E | 稳定性 | 30 min RSS/温度稳定、掉线可自动恢复 |
| F | 标定与外参 | `camera_info` 的 K 非零、`frame_id` 与 URDF 一致 |
| G | 下位机串口链路 | 虚拟下位机载荷正确；实车 `vehicle online`、动作与指令一致 |

> 相机能力查询（格式/分辨率/帧率/控制项）见上文"相机能力查询与参数配置"；本机需要 `v4l-utils`（`sudo apt install v4l-utils`）。
