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

**实地单动作测试**：`scripts/field_motion_test.py` 是硬编码的短序列，用来上实车验证链路与套取机构：

```bash
rosrun rescue_control field_motion_test.py
```

序列：前进 0.1 m/s × 3 s → 原地左转 10°/s × 3 s → 舵机 1 号 125° → 等 2 s → 145° → 结束。速度、时长、角度都写死在脚本顶部常量里，改动作直接改常量。

> 套取机构的上下角度限位**尚未标定**，125°/145° 只是临时测试值；超出机构安全范围会造成干涉、损坏结构。标定完成后再写死安全范围。

## 决策主节点 `decision_node`

行为树决策层。外层使能判定 + 树外看门狗，内部按流程拆成可单独测试的子树。

- 世界状态：订阅 `/vehicle/online`、`/vehicle/state`、`/vehicle/field_status`、`/vehicle/event`、`/block_perception/odom_aligned`、`/block_perception/blocks_camera`。
- 四个使能条件：车辆在线、控制源为上位机（`source=1`）、无急停事件、已收到 `FIELD_STATUS`。
- 树外看门狗：条件不满足时 `haltTree()`，并按 `zero_on_abort` 补发一帧零速。
- 急停锁存：收到 `EVENT code=2` 后不再使能，必须重启节点。
- 流程零/一子树内部自带 `RunOnce`；流程二已移除 `RunOnce`，正式树用
  `KeepRunningUntilFailure` 循环“套取 → 运输”；单独加载流程 XML 测试仍按一次执行。

已实现流程：

| 流程 | 文件 | 行为 |
|---|---|---|
| 零 | `bt/flows/departure.xml` | 越障出发：低速直行 + `odom_aligned` 航向闭环；大偏差时停车→原地转正→再走，过坎后交给流程一 |
| 一 | `bt/flows/charge_center.xml` | 流程零结束后先把框降到 155° 中间态，再由视觉伺服直行冲向中心区：远端 `blocks_camera` 修正航向；远端丢失后切 `camera2` 近端横向伺服；近端目标进框则追加前冲，否则里程到点后直接原地自转 360° → 框抬回 135° |
| 二 | `bt/flows/capture_blocks.xml` | 先把框恢复到 135° 常态 → 固定后退/停稳观察/定角扫描（近端优先）→ 远端粗靠近或近端直接 `FineAlign` → 框口判定（单块 / 偏移 / 打散）→ 确认单块 → 135° 直接落 160° 框住 → 近端有其他块时反向微转 |
| 三 | `bt/flows/transport_safe_zone.xml` | 160° 先推离块堆 → 155° 带块运输，X/Y/yaw 闭环到本方安全区入口正前方 → 100° 沿入口方向推入 → 后退交接回流程二 |
| 备用 | `bt/flows/lift_frame.xml` | 单独把框抬到 90°（2 号舵机），用于机构自检；正式流程二已不使用 90° |

树结构（`bt/main.xml`）：`ReactiveSequence` 守卫 →
`Sequence(SubTree Departure → SubTree ChargeCenter → KeepRunningUntilFailure(Sequence(SubTree CaptureBlocks → SubTree TransportSafeZone)))`。
流程二 360° 无目标或流程三失败时整场任务结束。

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
| `lift_angle_deg` | `90.0` | 抬框角度；标定值：常态 135°、抬起 90°、放下框住 160° |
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
| `near_lateral_gain` | `1.0` | 远端丢失后，近端图像 `err_u` → 横移速度的增益；方向反了改符号 |
| `near_max_vy` | `0.2` | 近端横向修正的速度上限（m/s） |
| `near_vy_deadband` | `0.01` | 近端 `err_u` 死区 |
| `near_trigger_dwell` | `0.05` | 目标在框内持续多久才确认触发打散（s） |
| `scatter_extra_distance` | `0.25` | 触发后继续前冲的距离（m） |
| `scatter_speed` | `0.6` | 继续前冲速度（m/s） |
| `scatter_push_timeout` | `3.0` | 前冲超时（s） |
| `scatter_mid_angle_deg` / `scatter_mid_settle` | `155.0` / `0.5` | 打散时框先降到的中间角（度）与等待时间（s） |
| `scatter_turn_deg` | `360.0` | 原地自转角度（度），默认整圈 |
| `scatter_turn_wz` / `scatter_turn_dir` | `1.0` / `1` | 自转角速度（rad/s）与方向（`+1` 逆时针，`-1` 顺时针） |
| `scatter_turn_timeout` | `8.0` | 自转超时（s） |
| `scatter_rest_angle_deg` / `scatter_rest_settle` | `135.0` / `0.5` | 打散结束后框抬回的角度（度）与等待时间（s） |

> 旧的 `scatter_spin_*` 与 `slam_*` 参数仍保留在 launch 中（板卡参数不动），新流程不再读取；
> `lift_angle_deg`（90°）保留给机构自检，流程二套取已不再使用。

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

### 流程二：套取物块（固定后退搜索 + 简化框口分支）

流程二每轮先回 135°，先停稳检查近端 `near_align`；近端稳定出现就直接用 `FineAlign`
图像伺服靠近，不再走地图点。近端没有时沿车体 -x **固定后退**一段，停稳后观察远端检测；
没有可选目标就按固定角度原地扫描（扫描/停稳期间持续看近端），累计 360° 仍无目标则整棵树失败。
远端找到目标后靠近到 standoff，`FineAlign` 用 near_align 的 `centered` 把目标调到中心邻域，
再按框口状态三选一：单块直接落框；两块有缝偏移最多 n 步；其他打散。
打散后回到每轮开头重新搜索，捕获失败无限重试。

```
每轮：
  ServoSet flow2_hold 135°
  SearchForTarget：先看近端 → 固定后退/停稳观察/定角扫描（360° 硬失败）
  Fallback（target_source）：
    near → FineAlign（图像伺服）
    far  → ApproachBlock → FineAlign（centered）
  Fallback（框口）：
    GateSuitable → confirm_single → 落 160°
    GateSeparable → OffsetCapture（≤ n 步）→ confirm_after_offset
    其他 → ScatterAction → ForceFailure → 下一轮
  落 160° 后 PostEncloseTurn：
    近端视野有其他物块 → 朝其质心反方向定角微转
    视野干净/检测超时 → 跳过
```

- **近端优先**：`near_align` 连续有效 `near_confirm_dwell` 就切近端，直接
  `FineAlign`；不需要 camera2 的距离标定。
- `RetryUnlessHardFail`：普通失败无限重试；`SearchForTarget` 的 360° 无目标置
  `search_hard_fail=true`，整棵树 FAILURE。`max_attempts` 已清理。
- `flow2_hold` 在循环内部，每轮都先回 135°，打散中途失败停在 155° 也能恢复。
- 落框后没有套取复核；远端 `target_x/y/class` 锚点保留在黑板，
  `flow2_done` 日志会打印并带 `target_source`。
- 落框后 `PostEncloseTurn` 看 camera2 原始检测：有其他物块时朝其质心反方向
  定角微转，避免框边蹭到邻块把车撑起；任何检测/里程计异常都只跳过，不会让流程失败。

流程二的参数（`decision.launch`）：

| 参数 | 本站默认/板卡值 | 说明 |
|---|---|---|
| `backoff_speed` | `0.35` | 固定后退速度（m/s，`vx=-backoff_speed`） |
| `backoff_max_distance` | 板卡 `0.6` | 每轮固定后退距离（m）；实车可调 |
| `backoff_segment_settle` | `0.30` | 后退/每步自转后的停稳时间（s） |
| `backoff_view_window` | `0.60` | 每次停稳后的观察窗口（s） |
| `backoff_view_hits` | `2` | 窗口内最少命中检测帧数 |
| `search_turn_step_deg` | `0.0` | 单步自转角；≤0 自动取走廊一半，且 ≤ 走廊 |
| `search_turn_wz` | `0.8` | 扫描角速度（rad/s） |
| `search_turn_dir` | `1` | +1 逆时针 / -1 顺时针 |
| `search_turn_timeout` | `3.0` | 单步自转超时（s） |
| `search_scan_timeout` | `45.0` | 整次 360° 扫描超时（s） |
| `search_wait_timeout` | `3.0` | 启动时等里程计（s） |
| `near_search_min_conf` | `0.4` | 近端优先：`near_align` 最低置信度 |
| `near_confirm_dwell` | `0.2` | 近端目标连续有效多久才切换（s） |
| `near_detections_topic` | `/camera2/detections` | camera2 原始检测（落框后微转用） |
| `post_enclose_enable` | `true` | 落框后微转开关 |
| `post_enclose_wait_timeout` | `1.0` | 等新鲜 camera2 检测（s） |
| `post_enclose_window` | `0.5` | 落框后观察窗口（s） |
| `post_enclose_min_hits` | `2` | 有其它物块的最少帧数 |
| `post_enclose_min_score` | `0.5` | 其它物块最低置信度 |
| `post_enclose_class_mask` | `15` | 其它物块类别掩码，默认全部 |
| `post_enclose_center_u/v` | `0.5` / `0.77` | 已套物块图像锚点，须与 `near_align` 一致 |
| `post_enclose_deadband` | `0.02` | 其他物块质心居中死区 |
| `post_enclose_turn_deg` | `6.0` | 固定微转角（deg） |
| `post_enclose_turn_wz` | `0.25` | 微转角速度（rad/s） |
| `post_enclose_settle` | `0.2` | 微转后停稳（s） |
| `post_enclose_timeout` | `3.0` | 微转总超时（s），超时只跳过 |
| `target_class_mask` | `1` | 目标类别位掩码：bit0 material / bit1 danger / bit2 core / bit3 casualty |
| `target_min_conf` | `0.7` | 目标最低置信度 |
| `target_range_min` / `_max` | `0.5` / `1.3` | 命中/选目标距离带（m） |
| `target_corridor_deg` | `35.0` | 车头前向走廊（度） |
| `isolation_radius` | `0.3` | 孤立度判定半径（m） |
| `approach_speed` | `0.5` | 粗靠近速度（m/s） |
| `approach_gain` / `approach_max_wz` | `2.2` / `0.5` | 粗靠近航向伺服 |
| `approach_standoff` | 板卡 `0.2` | 交给近距校准的停止距离（m） |
| `approach_align_tol_deg` / `_dwell` | `3.0` / `0.2` | 停止时的方位容差与保持时间 |
| `lock_gate` / `lock_timeout` | `0.15` / `1.5` | 目标关联门限（m）与丢失超时（s） |
| `approach_timeout` | `10.0` | 粗靠近超时（s） |
| `fine_align_topic` | `/decision/fine_align_feedback` | 近距校准反馈话题 |
| `fine_feedback_timeout` | `0.3` | 反馈最大中断（s），超时立即停车 |
| `fine_wait_timeout` | `3.0` | 等首帧反馈的时间（s） |
| `fine_timeout` | `15.0` | 近距校准总超时（s） |
| `fine_vx_max` / `_vy_max` / `_wz_max` | `0.35` / `0.35` / `0.8` | 决策层对反馈速度的限幅 |
| `fine_min_confidence` | `0.3` | `ready_to_enclose` / `centered` 的最低置信度 |
| `fine_stop_settle` | `0.2` | 完成后零速稳定时间（s） |
| `fine_forbidden_dwell` | `0.3` | 危险块压中心区后交给框口的停稳时间（s） |
| `gate_wait_timeout` | `0.5` | 等一帧新鲜框口反馈（s） |
| `gate_guard_window` | `0.5` | 落框前短确认窗口（s） |
| `gate_guard_min_suitable` | `2` | 确认窗口内最少 suitable 采样数 |
| `gate_guard_timeout` | `3.0` | 确认等待框口反馈的超时（s） |
| `capture_micro_speed` / `_step_distance` / `_max_steps` / `_settle` | 板卡 `0.15` / `0.05` / `5` / `0.3` | 偏移速度、单步位移、最大步数 n、停稳 |
| `capture_backoff_speed` / `_distance` / `_settle` | `0.15` / `0.10` / `0.2` | 打散开始的后退 |
| `capture_push_speed` / `_distance` / `_settle` | `0.30` / `0.10` / `0.2` | 155° 下的前推 |
| `scatter_mid_angle_deg` / `_settle` | `155.0` / `0.5` | 打散中间角与等待 |
| `scatter_turn_deg` / `_wz` / `_dir` / `_timeout` | 板卡 `360.0` / `2.5` / `-1` / `8.0` | 自转角度/角速度/方向/超时 |
| `scatter_rest_angle_deg` / `_settle` | `135.0` / `0.5` | 打散后回常态角 |
| `capture_timeout` | `30.0` | 偏移/打散子动作总超时（s） |
| `enclose_angle_deg` / `enclose_settle` | `160.0` / `1.0` | 落下角度与等待时间 |

旧参数 `max_attempts`、`backoff_view_range_*`、`backoff_view_lateral`、
`backoff_view_stable`、`backoff_segment_distance`、`backoff_unwind_*`、
`capture_suitable_dwell`、`capture_confirm_min_hits`、`capture_max_cycles`、
`capture_slam_*` 已从正式 `decision.launch` 清理；旧节点/旧测试树仍保留代码默认值。

### 流程三：运输到本方安全区

流程二落框 160° 后，`TransportToSafeZone` 按以下顺序执行：

1. 保持 160°，沿当前车头低速前进 `flow3_pre_push_distance`，把物块推离块堆；
2. 舵机抬到 155°，之后运输全程保持 155°；
3. 读 `spawn_id` / `safe_zone` / `target_class`，把本方安全区入口正前方的对位点、
   推入终点换算到 `odom_aligned` 地图系（SLAM 启动位置 = `(0,0,0)`，
   地图 `+x` = 上电相机/底盘朝向；odom 报的是雷达 yaw，需加 `chassis_yaw_offset_deg`）；
4. 先**纯平移**到对位点（平移过程中不转），到位后再原地转到入口朝向；
5. 舵机切 100°，用 `/decision/fine_align_feedback` 把物块对到框中心（类似流程二 FineAlign）；
6. 沿入口方向低速前推，按里程计位移判定完成；
7. 后退 `flow3_handoff_distance`，回到流程二继续搜索。

物块按类别进入正确半区：material/core 走物资区，casualty 走伤员区，danger 不允许运输。
整车不进入安全区。

流程三还会把本方安全区的**地图矩形**写到黑板（`zone_valid/zone_x_min/...`）：
后续流程二搜索会丢弃矩形内的远端目标，并在机器人靠近安全区时暂停 camera2 近端目标，
避免反复盯住已经运进去的物块。

| 参数 | 默认 | 说明 |
|---|---|---|
| `chassis_yaw_offset_deg` | `45.5` | 雷达/IMU 相对底盘车头（deg，左正）；底盘 yaw = odom yaw + 它 |
| `flow3_stage_distance` | `0.38` | 安全区入口到对位点（m） |
| `flow3_push_distance` | `0.35` | 对位点再前推距离（m） |
| `flow3_sub_area_offset` | `0.22` | 物资/伤员半区相对中心线的横向偏移（m，0~0.30） |
| `flow3_zone_margin` | `0.10` | 安全区矩形外扩（m） |
| `flow3_map_rotation_deg` | `90.0` | 场地/摆放相对“出发点朝向中心”的旋转（deg）；同时转位置和朝向 |
| `flow3_pre_push_distance` / `_speed` | `0.12` / `0.08` | 160° 预推距离/速度 |
| `flow3_transport_speed` | `0.30` | 155° 运输限速（m/s） |
| `flow3_transport_pos_gain` / `_yaw_gain` | `1.5` / `2.0` | X/Y 与 yaw 闭环增益 |
| `flow3_transport_max_wz` | `0.8` | 运输角速度限幅（rad/s） |
| `flow3_slow_radius` | `0.15` | 到点前减速半径（m） |
| `flow3_pos_tol` / `flow3_yaw_tol_deg` | `0.03` / `3.0` | 对位位置/角度容差 |
| `flow3_align_timeout` / `_dwell` | `12.0` / `0.2` | 每个对位子阶段独立计时 / 稳定时间（s）；平移末端保留 0.05 m/s 最小速度 |
| `flow3_pose_settle` / `flow3_lift_settle` | `0.3` / `0.5` | 对位后/抬 155° 后停稳（s） |
| `flow3_push_angle_deg` | `100.0` | 推入时舵机角（deg） |
| `flow3_push_speed` / `_timeout` | `0.12` / `8.0` | 推入速度/超时 |
| `flow3_push_servo_settle` / `_push_settle` | `0.5` / `0.2` | 切 100° 后/推入后停稳（s） |
| `flow3_stall_window` / `_stall_min_progress` | `1.0` / `0.01` | 卡住检测窗口/最小推进（m） |
| `flow3_handoff_distance` / `_speed` / `_settle` | `0.45` / `0.15` / `0.2` | 交接后退距离/速度/停稳 |
| `flow3_timeout` | `40.0` | 流程三总超时（s） |
| `near_zone_suppress_margin` | `0.8` | 近本区时抑制近端（m） |

**近距校准锚点**：校准算法在独立节点 `near_align_node.py` 里，decision_node 只消费
`rescue_control/FineAlignFeedback`：

```
std_msgs/Header header
bool valid
bool ready_to_enclose   # 单块且居中、无危险块，完全满足落框条件
bool centered           # 目标锚点几何居中且稳定；不要求单块，供流程二用
bool target_in_frame    # 近端目标区域内出现目标，流程一用它触发打散
float32 vx, vy, wz     # 车体系速度建议
float32 err_u, err_v   # 归一化图像误差（目标锚点 - 区域中心），流程一用 err_u 做横向伺服
float32 confidence
string state
```

`FineAlign` 对反馈速度做限幅、检查里程计与反馈新鲜度；`ready_to_enclose` 或
`centered` 时立即零速，等待 `fine_stop_settle` 后返回成功，进入框口分支。
`centered` 只要求几何居中，所以两块同时在中心邻域时也能结束，不会因为板卡
`require_single=true` 卡到 15 s 超时。校准节点掉线或反馈超时会直接失败，
由 `RetryUnlessHardFail` 重新搜索，不会盲走。

启动近距校准节点（`camera2` 是近处俯视相机，未做坐标转换，只发布原始图像和原始 YOLO 框）：

```bash
roslaunch rescue_control near_align.launch
```

```bash
# 实机标定“框内目标区域”：把物块摆到框内目标位置，看 /camera2/debug_image 的框中心
roslaunch rescue_control near_align.launch u_center:=0.5 v_center:=0.5 u_tol:=0.05 v_tol:=0.06
```

**框口判定与分支**：独立节点 `frame_gate_node.py` 消费 `/camera2/detections`，
按 135° 时标定的框口多边形做**底部开放**判定：只判上边/左边/右边，用 bbox 以底边中点为锚
缩放后的上边两个角，区分 safe（稳稳在框内）和 risk（压边/第二块风险）；
发布 `rescue_control/FrameGateFeedback`（`suitable`、`separable`、`inside_target_count`、
`adjust_vx/vy` 等）。节点只在舵机 135° 时判定，打散 155° 期间发布 `valid=false`。

新流程的 `GateSuitable` / `GateSeparable` 读最新反馈，`Fallback` 依次尝试：
单块 → `FrameGateGuard confirm_single`；两块有缝 → `OffsetCapture`（最多 n 步）→
`confirm_after_offset`；其他 → `ScatterAction` 打散后重新搜索。
偏移方向来自 `adjust_vx/vy`，步数 n = `capture_micro_max_steps`（0 表示禁用偏移）。

```bash
# 近端校准 + 框口判定一起启动（默认 enable_frame_gate=true）
roslaunch rescue_control near_align.launch

# 只调框口判定（必须先标定并置 frame_calibrated:=true）
roslaunch rescue_control frame_gate.launch frame_calibrated:=true

# 只调新搜索节点（务必把轮子架空）
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/search_test.xml

# 旧搜索单节点测试树（只测旧的 AdaptiveCaptureSearch，不要用于新流程）
# tree_file:=$(rospack find rescue_control)/bt/capture_search_test.xml

# 看框口判定
rostopic echo /decision/frame_gate_feedback
```

框口标定和完整调试步骤见
[`doc/rescue/bt_manual_test.md`](../../doc/rescue/bt_manual_test.md) 的 2.9 节。

框口节点参数（`frame_gate.launch`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `frame_calibrated` | `false` | 标定完成后必须置 true |
| `frame_u1..frame_v4` | 占位矩形 | 135° 框口四角归一化坐标，顺时针；底边开放 |
| `bbox_scale` | `0.80` | bbox 收缩比例；框太大/判定太严就调小 |
| `safe_margin` | `0.0` | keeper 判定向内收的余量；越大越严 |
| `risk_extra` | `0.01` | 第二块风险区向外扩的余量；越大越容易把第二块算进来 |
| `inside_margin` | `0.015` | 已弃用，节点不再使用 |
| `single_w` | `0.10` | 单块归一化宽度，用于间隙门槛 |
| `min_gap_ratio` | `0.5` | 两块间隙 ≥ 该值×`single_w` 才走偏移 |
| `target_class_mask` / `danger_class_mask` | `1` / `2` | material / danger |
| `k_vx_u` / `k_vx_v` / `k_vy_u` / `k_vy_v` | `0` / `-0.75` / `-0.5` / `0` | 图像方向到车体偏移方向 |
| `servo_cmd_topic` / `servo_id` | `/decision/cmd_servo` / `2` | 舵机门控来源 |
| `valid_angle_deg` / `angle_tol_deg` | `135.0` / `4.0` | 只在该角度下判定 |
| `servo_valid_delay` | `0.2` | 角度变化后等待机构到位再判定 |

单独跑流程二（不跑流程一）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/capture_blocks.xml
```



**框住与套取**：流程二末尾用 `ServoSet` 从 **135° 常态直接下发 160°（落下框住）**，
不再先抬 90°；参数 `servo_id` / `enclose_angle_deg` / `enclose_settle` 可配。
`lift_angle_deg`（90°）保留给 `bt/flows/lift_frame.xml` 机构自检树：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/lift_frame.xml
```

机构标定角度：**常态 135°、中间打散 155°、抬起 90°（仅自检）、放下框住 160°**，不要下发范围外角度。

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
| B | 单相机 + 能力查询与参数配置 | ~16.6 Hz、`rgb8`、时间戳正常、`--get-fmt-video` 与 launch 一致 |
| C | 双相机 + udev 固定设备名 | 两路同时运行无 `select timeout` |
| D | 实时检测 | 检测频率≈相机频率、`rostopic delay` 不增长 |
| E | 稳定性 | 30 min RSS/温度稳定、掉线可自动恢复 |
| F | 标定与外参 | `camera_info` 的 K 非零、`frame_id` 与 URDF 一致 |
| G | 下位机串口链路 | 虚拟下位机载荷正确；实车 `vehicle online`、动作与指令一致 |

> 相机能力查询（格式/分辨率/帧率/控制项）见上文"相机能力查询与参数配置"；本机需要 `v4l-utils`（`sudo apt install v4l-utils`）。
