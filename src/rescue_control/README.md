# rescue_control

智能救援机器人上位机控制逻辑包（ROS 1 / Noetic，C++）。当前包含双 USB 相机节点 `dual_usb_cam_node`、RKNN 检测节点 `yolo11_detector` 与上下位机串口桥 `serial_bridge_node`。

> 部署到实机端侧上位机前的适配事项（设备命名、权限、标定、TF、`use_sim_time`、守护进程等）见 [`doc/rescue/deployment_guide.md`](../../doc/rescue/deployment_guide.md)。
> 端侧手工测试流程（环境核验 → 无相机自检 → 单/双相机 → 实时检测 → 稳定性 → 标定）见 [`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md)。

## 双 USB 相机节点 `dual_usb_cam_node`

- 一个节点同时管理两路相机，每路一个独立的 `usb_cam::UsbCam` 实例和一个独立采集线程。
- 直接使用 `usb_cam` 的内部采集实现（V4L2 + FFmpeg 解码），不自行封装 V4L2 / `cv::VideoCapture`。
- 通过 `image_transport::CameraPublisher` 同时发布图像与 `camera_info`，支持 `image_transport` 的压缩传输插件。

话题（`<camera_name>` 由 launch 参数决定，默认 `camera1` / `camera2`）：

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
# 默认 /dev/video0 与 /dev/video2
roslaunch rescue_control dual_usb_cam.launch

# 覆盖任意参数
roslaunch rescue_control dual_usb_cam.launch \
  camera1_device:=/dev/video0 camera2_device:=/dev/video4 \
  camera1_width:=1280 camera1_height:=720 camera1_pixel_format:=mjpeg
```

launch 可配置项（`camera1_*` / `camera2_*` 各一套）：

| 参数 | 含义 | 默认 |
|---|---|---|
| `device` | 设备节点 | `/dev/video0`、`/dev/video2` |
| `name` | 相机名，决定话题前缀与 camera_info 名 | `camera1`、`camera2` |
| `width` / `height` | 分辨率 | 1280×720 |
| `framerate` | 请求帧率 | 60 |
| `pixel_format` | `yuyv` / `uyvy` / `mjpeg` / `rgb24` / `grey` | `mjpeg` |
| `io_method` | `mmap` / `read` / `userptr` | `mmap` |
| `frame_id` | 图像 TF 帧名 | `camera1_link`、`camera2_link` |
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
| `Interval: Discrete ...` | `cameraN_framerate` | 填声明上限；实测常更低（端侧约 16.6 fps） |
| `exposure_auto` 菜单项 | `cameraN_exposure_auto` | `-1` 不改；否则填菜单索引（以输出为准） |
| 是否存在 `focus_auto` 控件 | `cameraN_focus_auto` | 定焦相机没有该控件，保持 `-1` |
| `brightness` / `gain` / `white_balance_*` | 无（launch 未暴露） | 用 `v4l2-ctl -c <ctrl>=<值>` 设置 |

- `pixel_format` 是驱动侧采集格式；发布到 ROS 的编码由 `usb_cam` 转换决定（端侧为 `rgb8`）。
  也可用 `rostopic echo -n1 /camera1/image_raw/encoding` 复核。
- metadata 节点上 `--list-formats-ext` 没有输出，可据此确认该填哪个设备节点。
- 曝光/增益等 V4L2 设置是驱动层状态：节点重启通常保留，拔插相机或断电后回默认，需要固定时写进启动脚本。
- 当前部署取 **1280×720 + `mjpeg`**：720p YUYV 单路约 30 MB/s，两路超出 USB 2.0 单控制器能力，只能走 mjpeg。
  `mjpeg` 在 `usb_cam` 0.3.7 下走 FFmpeg 解码，每帧刷 `No accelerated colorspace conversion` 类警告，属已知现象，不影响出图；
  带宽按 `宽×高×2×帧率` 估算 YUYV 侧（640×480 单路约 10 MB/s），mjpeg 压缩后实际占用的等时带宽远低于该值。

完整查询与配置流程（含带宽核算、参数试探记录表）见
[`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md) 阶段 B。

### 验证

```bash
rostopic hz /camera1/image_raw /camera2/image_raw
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

- `/dev/videoX` 会随上电顺序变化，建议用 udev 规则按序列号生成固定符号链接（如 `/dev/camera_left`）。一个 UVC 相机通常暴露两个 video 节点（采集 + metadata），固定设备时只用采集节点。
- 两台相机接在同一 USB 控制器上时，高分辨率会争抢带宽。部署取 1280×720 + `mjpeg` 正是为了在 720p 下控制带宽；`mjpeg` 会刷 FFmpeg `swscaler` 警告，属已知现象。端侧实测相机出图约 16.5 fps，与像素格式无关。
- `color_format` 是 `usb_cam` 0.3.7 新增的参数（`yuv420p`/`yuv422p`），节点默认取 `yuv422p` 且 launch 未暴露；如需改动用 `_camera1/color_format:=...` 传参。
- `usb_cam` 在采集 `select` 超时（5 s，如相机掉线）时会直接调用 `exit()` 终止整个进程。需要自动恢复时可用 `respawn:=true`，或在外部用守护进程拉起。
- 两路相机必须使用不同设备号；同名或同设备会拒绝启动。
- 启动时逐路检查：某一路设备缺失或打开失败时只记录错误并继续运行另一路；只有两路都不可用时节点才退出（退出码 1）。单路运行时会有 `only one camera is running` 的警告。

## YOLO11 RKNN 检测节点 `yolo11_detector`

订阅两路相机图像，逐帧做 NPU 推理并发布检测结果。每路相机一个独立的 `rknn_app_context` 与独立回调线程，互不阻塞。

话题（`<camera_name>` 由参数决定，默认 `camera1` / `camera2`）：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/<camera_name>/image_raw`（订阅） | `sensor_msgs/Image` | 仅支持 `rgb8` / `bgr8`，其他编码告警并跳过 |
| `/<camera_name>/detections`（发布） | `rescue_control/Detection2DArray` | 每帧一条，`header` 与输入图像一致；无目标时为空数组 |
| `/<camera_name>/debug_image`（发布） | `sensor_msgs/Image` | 画了框与原图同尺寸的 `rgb8` 图像，`cameraN/publish_debug_image` 开启才发布 |

参数（见 `launch/yolo11_detector.launch`）：

| 参数 | 含义 | 默认 |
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
roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true camera2_publish_debug_image:=true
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

## 决策主节点 `decision_node`

行为树决策层的最小骨架：**只做外层使能判定，不产生任何运动指令**。

- 世界状态：订阅 `/vehicle/online`、`/vehicle/state`、`/vehicle/field_status`、`/vehicle/event`。
- 四个使能条件：车辆在线、控制源为上位机（`source=1`）、无急停事件、已收到 `FIELD_STATUS`。
- 树结构：`ReactiveSequence` 守卫 + `Idle` 占位，见 `bt/main.xml`。
- 树外看门狗：条件不满足时 `haltTree()`，并按 `zero_on_abort` 补发一帧零速。
- 急停锁存：收到 `EVENT code=2` 后不再使能，必须重启节点。

```bash
roslaunch rescue_control decision.launch
```

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `tree_file` | `$(find rescue_control)/bt/main.xml` | 行为树 XML；直接 `rosrun` 时必须用 `_tree_file:=...` 传入 |
| `tick_rate` | `20.0` | tick 频率（Hz） |
| `zero_on_abort` | `true` | 中止时是否补发零速 |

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

预期迁移：`IDLE: waiting (...) → ARMED: spawn=2 safe_zone=1 → ABORT: ...`

实机简单动作测试树（前进 3 s → 原地旋转 3 s → 待机，只执行一次）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(find rescue_control)/bt/simple_motion_test.xml
```

速度与时长直接改 `bt/simple_motion_test.xml` 里的 `vx` / `wz` / `duration`，不需要重新编译。`RunOnce` 保证树只执行一次；完成后重新切 HOST 不会重跑，需要重启节点。

## 端侧手工测试

完整步骤、判据与验收记录表见 [`doc/rescue/manual_test_guide.md`](../../doc/rescue/manual_test_guide.md)：

| 阶段 | 内容 | 关卡 |
|---|---|---|
| A | 假图 + 模型自检（不依赖相机） | 输入/输出频率一致，类别仅四类 |
| B | 单相机 + 能力查询与参数配置 | ~16.6 Hz、`rgb8`、时间戳正常、`--get-fmt-video` 与 launch 一致 |
| C | 双相机 + udev 固定设备名 | 两路同时运行无 `select timeout` |
| D | 实时检测 | 检测频率≈相机频率、`rostopic delay` 不增长 |
| E | 稳定性 | 30 min RSS/温度稳定、掉线可自动恢复 |
| F | 标定与外参 | `camera_info` 的 K 非零、`frame_id` 与 URDF 一致 |
| G | 下位机串口链路 | 虚拟下位机载荷正确；实车 `vehicle online`、动作与指令一致 |

> 相机能力查询（格式/分辨率/帧率/控制项）见上文"相机能力查询与参数配置"；本机需要 `v4l-utils`（`sudo apt install v4l-utils`）。
