# rescue_control 端侧手工测试指南

> 状态：初版 ｜ 日期：2026-11-28 ｜ 适用：LubanCat-4 V1（RK3588）+ ROS Noetic
> 相关文档：`doc/rescue/deployment_guide.md`（部署）、`src/rescue_control/README.md`（节点参数）
>
> 用途：部署完成后，在板卡上人工走一遍"环境 → 单相机 → 双相机 → 检测 → 稳定性 → 标定"，
> 每一步给出命令、现象与判据，结果填到文末的验收记录表。

## 0. 测试范围与前提

被测对象（均在 `~/ROS/rescue_robot`，分支 `feng/deploy`）：

| 节点 | 可执行文件 | 作用 |
|---|---|---|
| `dual_usb_cam_node` | `devel/lib/rescue_control/dual_usb_cam_node` | 双路 USB 相机采集，发布 `<cameraN>/image_raw`、`<cameraN>/camera_info` |
| `yolo11_detector` | `devel/lib/rescue_control/yolo11_detector` | 订阅图像，NPU 推理，发布 `<cameraN>/detections` |
| `serial_bridge_node` | `devel/lib/rescue_control/serial_bridge_node` | 决策话题 ↔ 下位机串口帧（协议见 `doc/commu/上位机协议_v2.md`） |

前提：ROS Noetic 已装、`usb_cam` 为 **0.3.7**、`/usr/lib/librknnrt.so`（1.6.0）与 `/usr/include/rga/im2d.h` 在位、
模型 `/opt/models/best_rk3588_i8.rknn` 已放置。以上 §1 会逐项复核。

测试分七个阶段，建议按顺序做，前一阶段不过不进入下一阶段：

| 阶段 | 内容 | 依赖硬件 | 预计耗时 |
|---|---|---|---|
| A | 无相机自检（假图 + 模型 + 消息通路） | 无 | 15 min |
| B | 单相机采集 + 能力查询与参数配置 | 1 路 USB 相机 | 30 min |
| C | 双相机与设备名固定 | 2 路 USB 相机 + 带供电 HUB | 30 min |
| D | YOLO 实时检测 | 2 路相机 | 30 min |
| E | 稳定性 / 掉线 / 温度 | 同 D | 40 min（含 30 min 长跑） |
| F | 标定与外参确认 | 标定板 | 40 min |
| G | 下位机串口链路（G-1 用虚拟下位机，G-2 接 MCU） | G-1 无 / G-2 下位机 | 30 min |

---

## 1. 准备（一次性）

### 1.1 打开环境

每个新终端都要加载环境（SSH 非交互登录不会自动 source `.bashrc`）：

```bash
source /opt/ros/noetic/setup.bash && source ~/ROS/rescue_robot/devel/setup.bash
```

建议在板卡 `~/.bashrc` 末尾加一行 alias 省事，或在测试时每个终端手工执行上面这条。

### 1.2 环境核验

逐条执行，结果记入 §11 表格：

```bash
cat /etc/os-release | head -2; uname -m
```

判据：`Ubuntu 20.04.x`、`aarch64`。

```bash
dpkg-query -W ros-noetic-usb-cam
```

判据：`0.3.7`。若是 0.3.6，节点编译会失败，先换 ustc 源升级。

```bash
ls -l /usr/lib/librknnrt.so /usr/include/rga/im2d.h /opt/models/best_rk3588_i8.rknn
```

判据：三个文件都存在；模型约 4 MB。

```bash
groups | grep -o video; free -h; nproc
```

判据：输出含 `video`；内存约 7.7 GiB；8 核。

```bash
sudo cat /sys/kernel/debug/rknpu/version
```

判据：`RKNPU driver: v0.9.8`（或与部署时一致）。`/dev/rknpu` 不存在是正常的。

### 1.3 编译与产物核验

```bash
cd ~/ROS/rescue_robot && catkin config --extend /opt/ros/noetic && catkin build rescue_control --cmake-args -DCMAKE_BUILD_TYPE=Release
```

判据：`[build] Finished`。若日志出现 `rknnrt/rga not found (host build): skipping yolo11_detector`，
说明找库失败，`yolo11_detector` 不会生成——回到 §1.2 查 librknnrt / rga。

```bash
ls -l ~/ROS/rescue_robot/devel/lib/rescue_control/
```

判据：`dual_usb_cam_node`、`yolo11_detector`、`serial_bridge_node` 三个可执行文件都在。

### 1.4 建日志目录

```bash
mkdir -p ~/ros_test_logs
```

之后每次 `roslaunch` 都建议加 `2>&1 | tee ~/ros_test_logs/<阶段名>_$(date +%H%M).log`，
出问题时把日志一起留档，比截图有用。

---

## 2. 阶段 A：无相机自检

**目的**：把"相机"这个变量摘出去，单独确认 NPU 模型加载、节点启动、消息发布都正常。
这一阶段不通，后面接相机只会更难定位。

### A-1 启动 roscore（终端 1）

```bash
roscore
```

### A-2 用一张图模拟相机（终端 2）

准备一张含比赛目标的照片（相机实拍或交付方 val 图），拷到板卡：

```bash
scp <本地图片> cat@10.137.15.112:~/test_images/sample.jpg
```

在板卡上新建 `~/test_images/pub_image.py`：

```python
#!/usr/bin/env python3
# 把一张图按固定频率发布成 /video_test/image_raw，模拟相机。
import sys
import cv2
import rospy
from sensor_msgs.msg import Image

if len(sys.argv) < 2:
    print("usage: pub_image.py <image> [topic] [fps]")
    sys.exit(1)

image_path = sys.argv[1]
topic = sys.argv[2] if len(sys.argv) > 2 else "/video_test/image_raw"
fps = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0

rospy.init_node("fake_camera")
pub = rospy.Publisher(topic, Image, queue_size=1)

img = cv2.imread(image_path)
if img is None:
    rospy.logerr("cannot read image: %s", image_path)
    sys.exit(1)
rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

msg = Image()
msg.header.frame_id = "video_test"
msg.height, msg.width = rgb.shape[:2]
msg.encoding = "rgb8"
msg.step = rgb.shape[1] * 3
msg.data = rgb.tobytes()

rate = rospy.Rate(fps)
while not rospy.is_shutdown():
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    rate.sleep()
```

运行：

```bash
python3 ~/test_images/pub_image.py ~/test_images/sample.jpg /video_test/image_raw 5
```

### A-3 启动检测节点（终端 3）

```bash
roslaunch rescue_control yolo11_detector.launch \
  camera1_image_topic:=/video_test/image_raw \
  camera1_detection_topic:=/video_test/detections \
  camera2_enabled:=false
```

预期日志：`[camera1] /video_test/image_raw -> /video_test/detections (model 640x640)`，
随后 `yolo11_detector ready: 1 camera(s), conf=0.50 nms=0.45`。

### A-4 验证

```bash
rostopic hz /video_test/image_raw /video_test/detections
```

判据：输入 5 Hz，输出也 5 Hz（每帧都推理，处理不过来时才丢帧）。

```bash
rostopic echo -n1 /video_test/detections
```

判据：
- `image_width` / `image_height` 与图片尺寸一致；
- `header.stamp` 与发布时间一致（非 0）；
- `class_name` 只能出现 `material` / `danger` / `core` / `casualty` 四类；
- 框的 `x1<x2`、`y1<y2`，且不超出图像尺寸。

肉眼核对：与交付方评估结果对齐（同一张图，类别与数量应一致，坐标允许几像素差异）。

### A-5 阈值手感（可选）

分别用 `conf_threshold:=0.6` / `0.8` / `0.9` 起三次，记录同一张图检出数量：

```bash
roslaunch rescue_control yolo11_detector.launch conf_threshold:=0.8 \
  camera1_image_topic:=/video_test/image_raw \
  camera1_detection_topic:=/video_test/detections camera2_enabled:=false
```

判断依据：0.8 是当前部署默认值；阈值降低会多出低分检出，升高开始漏检，按实测的检出/误检记录微调。

> 阶段 A 不通过时不要接相机，先解决模型路径、标签文件或构建问题。

---

## 3. 阶段 B：单相机采集

### B-1 查询相机支持能力

**目的**：launch 里的分辨率/格式/帧率必须是驱动报告支持的值。填了不支持的值时 `usb_cam` 多数情况只打印警告，
驱动按协商值出图，**不会报错退出**——画面能出，但和预期不符。所以先查、再配、最后核对实际生效值。

1）枚举设备

```bash
v4l2-ctl --list-devices
```

输出形如：

```
USB 2.0 Camera: USB 2.0 Camera (usb-0000:01:00.0-1):
        /dev/video0
        /dev/video1
```

同一台相机暴露两个节点：采集 + metadata（`/dev/video0` 与 `/dev/video1`，顺序不保证）。
**launch 里要填采集节点**，判断方法见下一条：metadata 节点列不出格式。

```bash
ls -l /dev/video* /dev/v4l/by-id/ 2>/dev/null
```

`by-id` 名称含序列号，用来确认物理是哪台相机。

2）列出支持的像素格式、分辨率、帧率

```bash
v4l2-ctl -d /dev/video0 --list-formats-ext
```

输出解读（端侧 Realtek `0bda:5844` 示例，实际值以现场输出为准）：

```
ioctl: VIDIOC_ENUM_FMT
        Type: Video Capture

        [0]: 'MJPG' (Motion-JPEG, compressed)
                Size: Discrete 1280x720
                        Interval: Discrete 0.033s (30.000 fps)
        [1]: 'YUYV' (YUYV 4:2:2)
                Size: Discrete 640x480
                        Interval: Discrete 0.033s (30.000 fps)
```

- **只有 `Size: Discrete` 列出的分辨率才能填**；
- `Interval` 是驱动声明值，实测可能更低（端侧声明 30 fps，实测约 16.6 fps）；
- 对 metadata 节点执行这条命令**没有输出**——可据此区分采集节点；
- 要单独查某格式的分辨率/帧率（部分 v4l-utils 版本支持）：

```bash
v4l2-ctl -d /dev/video0 --list-framesizes=YUYV
```

```bash
v4l2-ctl -d /dev/video0 --list-frameintervals=width=640,height=480,pixelformat=YUYV
```

不支持就以 `--list-formats-ext` 的输出为准。

3）查看控制项（曝光、亮度、增益、白平衡、对焦）

```bash
v4l2-ctl -d /dev/video0 --list-ctrls
```

```bash
v4l2-ctl -d /dev/video0 --list-ctrls-menus
```

重点记录：
- `exposure_auto` 的**菜单索引**与当前值。UVC 常见 `1: Manual Mode`、`3: Aperture Priority Mode`
  （后者即自动），但不同固件不同，**一律以实际输出为准**；
- `exposure_absolute` / `gain` / `brightness` / `white_balance_temperature` 的 `min/max/step`；
- 端侧那台相机**没有 `focus_auto`**（定焦），`focus_auto` 保持 `-1`。

读取当前值：

```bash
v4l2-ctl -d /dev/video0 --get-ctrl=exposure_auto,exposure_absolute,brightness,gain
```

4）保存能力快照（排查/对比用）

```bash
{ date; lsusb; v4l2-ctl --list-devices; for d in /dev/video*; do echo "===== $d"; v4l2-ctl -d $d --all; done; } > ~/ros_test_logs/camera_caps_$(date +%F_%H%M).txt 2>&1
```

### B-2 绕开 ROS 先测裸流

```bash
v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=YUYV --stream-mmap --stream-count=100
```

判据：持续输出 `<<<` 帧率标记，实测约 16~17 fps。这一步只验证"相机本身能以该格式出图"，
排除 ROS 与节点因素。换格式再测一次：

```bash
v4l2-ctl -d /dev/video0 --set-fmt-video=width=1280,height=720,pixelformat=MJPG --stream-mmap --stream-count=100
```

如果这条也出不了图，说明该组合不支持或带宽不足，回到 B-1 换值。

### B-3 选参数并写进 launch

| 要配的 | 从哪查 | launch 参数 | 取值规则 |
|---|---|---|---|
| 采集分辨率 | `Size: Discrete WxH` | `cameraN_width` / `cameraN_height` | 只能是列出的离散值；部署取 1280×720 |
| 采集像素格式 | `[n]: 'MJPG'` / `'YUYV'` | `cameraN_pixel_format` | `YUYV`→`yuyv`、`MJPG`→`mjpeg`、`UYVY`→`uyvy`、`RGB3`→`rgb24`、`GREY`→`grey` |
| 帧率 | `Interval: Discrete ...` | `cameraN_framerate` | 填声明上限；实测常更低 |
| IO 方式 | 无需查询 | `cameraN_io_method` | 默认 `mmap` |
| 曝光模式 | `--list-ctrls-menus` 菜单 | `cameraN_exposure_auto` | `-1` 不改；否则填菜单索引（手动模式通常是 `1`） |
| 对焦 | 有无 `focus_auto` 控件 | `cameraN_focus_auto` | 定焦相机没有该控件，保持 `-1` |
| 亮度/增益/白平衡 | `--list-ctrls` | **launch 未暴露** | 用 `v4l2-ctl -c` 设，见 B-5 |
| 图像编码转换 | — | `cameraN/color_format`（launch 未暴露） | `usb_cam` 0.3.7 私有参数，默认 `yuv422p`，一般不用改 |

要点：
- `pixel_format` 是**驱动侧采集格式**；发布到 ROS 的编码由 `usb_cam` 内部转换决定（端侧为 `rgb8`）；
- `launch/dual_usb_cam.launch` 的默认值即部署值（1280×720 + `mjpeg`）；试探其它组合时用命令行参数覆盖，不要改默认值；
- 端侧实测结论：720p YUYV 两路超出 USB 2.0 带宽，部署取 `mjpeg`；`mjpeg` 每帧刷 FFmpeg `swscaler` 警告属已知现象，帧率与格式无关（约 16.5 fps）。

示例（单相机，部署配置）：

```bash
roslaunch rescue_control dual_usb_cam.launch camera1_device:=/dev/video0 respawn:=true 2>&1 | tee ~/ros_test_logs/B_single_cam.log
```

只有一路相机时，`camera2`（默认 `/dev/video2`）会打开失败。
**这是预期行为**：日志出现该路错误 + `only one camera is running; continuing with the working camera`，
节点继续运行，`camera1` 正常出图。

### B-4 核对实际生效值

`usb_cam` 设置失败时的警告容易淹没在日志里，所以以驱动报告为准：

```bash
v4l2-ctl -d /dev/video0 --get-fmt-video
```

判据：`Width/Height` 与 launch 一致，`Pixel Format` 是四字符码（`YUYV`/`MJPG`/…）。
**若与 launch 不一致，说明驱动不接受这个组合**，回到 B-1 换支持的值，不要继续后面的测试。

```bash
v4l2-ctl -d /dev/video0 --get-parm
```

判据：`Frames per second` 与实测频率吻合。

ROS 侧：

```bash
rostopic list | grep camera
```

判据：有 `/camera1/image_raw`、`/camera1/camera_info`。

```bash
rostopic hz /camera1/image_raw
```

判据：约 16~17 Hz。**低于 30 Hz 是相机能力，不是故障**。

```bash
rostopic echo -n1 /camera1/image_raw/width
```

```bash
rostopic echo -n1 /camera1/image_raw/encoding
```

判据：宽度与 B-3 选的一致；编码为 `rgb8`（检测节点只接受 `rgb8` / `bgr8`，其他编码会告警跳过）。

```bash
rostopic echo -n1 /camera1/image_raw/header
```

判据：`frame_id: camera1_link`，`stamp` 是当前时间（不是 0）。

```bash
rosparam get /use_sim_time
```

判据：`false`（实机必须；为 true 且无 `/clock` 时时间戳会变 0）。

看图：在板卡桌面上运行 `rqt_image_view`，选择 `/camera1/image_raw`。
判据：画面正常、亮度合理、无明显撕裂。

### B-5 手动设置曝光/亮度等（launch 未暴露的项）

流程：读菜单 → 关自动 → 设固定值 → 运行中复核 → 记录。

```bash
v4l2-ctl -d /dev/video0 --list-ctrls-menus
```

```bash
v4l2-ctl -d /dev/video0 --get-ctrl=exposure_auto,exposure_absolute,brightness,gain,white_balance_temperature_auto
```

```bash
v4l2-ctl -d /dev/video0 -c exposure_auto=1
```

```bash
v4l2-ctl -d /dev/video0 -c exposure_absolute=300
```

```bash
v4l2-ctl -d /dev/video0 -c brightness=0 -c gain=0
```

```bash
v4l2-ctl -d /dev/video0 --get-ctrl=exposure_auto,exposure_absolute
```

说明：
- 上面 `exposure_auto=1` 是 UVC 常见的 Manual Mode 索引，**以 `--list-ctrls-menus` 输出为准**；
  菜单项可能只有 1 和 3 可用，写别的值会报 `failed to set ctrl`；
- 值的单位/步长看 `--list-ctrls` 的 `min/max/step`，不要照抄示例里的 300；
- 曝光模式可在打开设备时通过 `cameraN_exposure_auto` 设置，其余控制项只能走 `v4l2-ctl`；
- V4L2 设置是驱动层状态：节点重启通常保留，**拔插相机或断电重启后回到默认**。需要每次固定就写进启动脚本；
- 现场建议：先用自动模式确认画面正常，再切手动锁定参数，避免比赛途中自动曝光来回跳。

### B-6 带宽核算（双路上之前先算）

单路 YUYV 带宽 ≈ `宽 × 高 × 2 × 实际帧率`：

| 配置 | 单路 | 两路 |
|---|---|---|
| 640×480 YUYV @16.6 fps | ≈ 10.2 MB/s（约 82 Mbps） | ≈ 20 MB/s（约 164 Mbps） |
| 1280×720 YUYV @16.6 fps | ≈ 30.6 MB/s（约 245 Mbps） | 超出单控制器能力 |

USB 2.0 理论 480 Mbps，实际可用按 280~320 Mbps 估算，且等时传输要和其它设备共享。
所以：**两路取 1280×720 MJPG**——720p YUYV 单路已接近 30 MB/s，两路放不进单控制器。MJPG 由相机端压缩、带宽低，
解压带来的 `swscaler` 警告不影响出图。同一控制器出现 `select timeout` 时，按"降分辨率 → 降帧率 → 分控制器"的顺序缓解。

### B-7 参数试探记录

每改一组参数跑 1 分钟，填一行：

| 配置 | 实测 Hz | `--get-fmt-video` 是否一致 | 画面/日志 | 结论 |
|---|---|---|---|---|
| 640×480 YUYV | | | | |
| 1280×720 YUYV | | | | |
| 1280×720 MJPG | | | | |
| 640×480 MJPG | | | | |

---

## 4. 阶段 C：双相机与固定设备名

> 供电提醒：端侧曾出现插相机瞬间板卡重启（疑似 USB 浪涌）。**接第二路前改用带外部供电的 USB HUB**，
> 不要两路都直接吃板卡 USB 口。

### C-1 接第二路并识别

```bash
ls -l /dev/v4l/by-id/
```

`by-id` 名称含序列号，用来区分两台相机。再核对每个节点的属性：

```bash
udevadm info --attribute-walk --name=/dev/video0 | grep -E "serial|index|ID_V4L"
```

要点：同一台相机的采集节点 `index=0`，metadata 节点 `index=1`；序列号两者相同。

### C-2 写 udev 规则

新建 `/etc/udev/rules.d/99-rescue-cameras.rules`，把 `<序列号1/2>` 换成实际值：

```
SUBSYSTEM=="video4linux", ATTRS{serial}=="<序列号1>", ATTR{index}=="0", SYMLINK+="camera_left"
SUBSYSTEM=="video4linux", ATTRS{serial}=="<序列号2>", ATTR{index}=="0", SYMLINK+="camera_right"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

```bash
ls -l /dev/camera_left /dev/camera_right
```

判据：两个符号链接指向不同 `/dev/videoX`。拔插/重启后复查，顺序不应变化。

### C-3 双路启动

```bash
roslaunch rescue_control dual_usb_cam.launch camera1_device:=/dev/camera_left camera2_device:=/dev/camera_right respawn:=true 2>&1 | tee ~/ros_test_logs/C_dual_cam.log
```

判据（同时满足）：
- `/camera1/image_raw` 与 `/camera2/image_raw` 均有 ~16 Hz；
- 日志中**没有** `select timeout`；
- 两路同时运行时 CPU 不接近打满（`top` 观察，单进程应在数十个百分点内）。

```bash
rostopic hz /camera1/image_raw /camera2/image_raw
```

若出现 `select timeout`，按此顺序缓解：改 MJPG → 降分辨率 → 降帧率 → 两路分插不同 USB 控制器。

### C-4 两路画面确认

`rqt_image_view` 分别看 `/camera1/image_raw`、`/camera2/image_raw`，确认**不是同一路**（用遮挡法判断）。

---

## 5. 阶段 D：YOLO 实时检测

### D-1 前置

阶段 B/C 的相机节点保持运行，另开终端（已 source 两个 setup.bash）。

### D-2 启动检测

```bash
roslaunch rescue_control yolo11_detector.launch 2>&1 | tee ~/ros_test_logs/D_yolo.log
```

预期日志：

```
[camera1] /camera1/image_raw -> /camera1/detections (model 640x640)
[camera2] /camera2/image_raw -> /camera2/detections (model 640x640)
yolo11_detector ready: 2 camera(s), conf=0.50 nms=0.45
```

只有一路相机时加 `camera2_enabled:=false`。

### D-3 验证

```bash
rostopic hz /camera1/image_raw /camera1/detections
```

判据：两者频率接近（~16 Hz）。若检测明显更慢，看 CPU/NPU 占用。

```bash
rostopic echo -n1 /camera1/detections
```

判据：
- `header.stamp` 与对应图像帧一致（逐帧透传）；
- `image_width/height` = 1280/720（与相机设置一致）；
- 有目标时 `detections` 非空，类别在四类内；无目标时为空数组（**空数组也是正常发布**）。

```bash
rostopic delay /camera1/detections
```

判据：延迟稳定在几十毫秒量级，不随时间增长（订阅队列为 1，处理不过来只会丢帧，不会积压）。
若延迟持续上涨，说明有下游阻塞或队列被改大。

带框图（可选，排查误检/漏检时很有用）：

```bash
roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true camera2_publish_debug_image:=true
rosrun image_view image_view image:=/camera1/debug_image _image_transport:=compressed
```

判据：框与 `/cameraN/detections` 的坐标一一对应；标注的类别名与置信度与话题内容一致；高分辨率原图上框线和文字仍清晰（线宽/字号按图像宽度缩放）。
用 `rqt_image_view` 时会刷 `Compressed Depth Image Transport - Compression requires ...`，是 `compressedDepth` 插件对非深度图的固有告警，忽略即可。

### D-4 场景测试

对着各类目标与不要误检的背景分别停留 10 秒，记录：

| 场景 | 期望 | 实测 |
|---|---|---|
| 单个 material | 1 框，score ≥ 阈值（默认 0.8） | |
| 单个 danger | 1 框 | |
| 单个 core | 1 框 | |
| 单个 casualty | 1 框 | |
| 多目标同框 | 每类各 1 框，互不合并 | |
| 空场地 | 空数组 | |
| 远距离/小目标 | 允许漏检，记录最近可检距离 | |

> 需要目视核对框位置时，用 `camera1_publish_debug_image:=true` / `camera2_publish_debug_image:=true` 逐路发布 `/cameraN/debug_image`（用法与判据见 D-3）。

### D-5 阈值调参

同一场景下改阈值对比：

```bash
roslaunch rescue_control yolo11_detector.launch conf_threshold:=0.8 nms_threshold:=0.45
```

记录"检出/误检"的取舍，形成比赛用阈值建议。

---

## 6. 阶段 E：稳定性、掉线与温度

### E-1 30 分钟长跑

相机 + 检测同时运行，每 5 分钟采样一次：

```bash
top -b -n1 -p $(pgrep -f yolo11_detector) | tail -2
```

```bash
free -h | head -2
```

```bash
for z in /sys/class/thermal/thermal_zone*; do echo -n "$z "; cat $z/temp; done
```

判据：
- RSS 稳定，不持续增长（无内存泄漏）；
- CPU 无持续 100%；
- 温度稳定，不触发降频（记录稳态值，端侧空闲约 27°C）；
- `rostopic hz` 前后一致。

### E-2 掉线测试（小心操作）

已知上游行为：`usb_cam` 采集 `select` 超时（5 s）会直接 `exit()`，**一路掉线整个进程退出**。
当前用 `respawn:=true` 兜底。

步骤：在 E-1 运行中拔掉一路相机 → 观察 5~10 秒内相机节点进程退出 → roslaunch 自动重启 →
重新插回 → 两路恢复出图。

判据：能自动恢复，检测节点无需重启（它会等待图像重新出现）。
**风险**：拔插可能触发板卡重启（供电浪涌），务必用带供电 HUB 后再做这一项。

### E-3 冷启动

整机断电重启后，不做任何手工操作，直接按 C-3 → D-2 启动，确认设备名、模型路径、权限都自动生效。

---

## 7. 阶段 F：标定与外参

### F-1 标定单路

准备棋盘格（默认 8×6、方格边长按实际填），在桌面上运行：

```bash
rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.025 image:=/camera1/image_raw camera:=/camera1
```

操作：让标定板覆盖画面四角与中心、改变倾斜角度与距离，直到 X/Y/Size/Skew 均变绿 → CALIBRATE → SAVE。
结果保存到 `/home/cat/.ros/camera_info/camera1.yaml`（或指定位置）。

### F-2 接入标定文件

```bash
roslaunch rescue_control dual_usb_cam.launch camera1_device:=/dev/camera_left camera1_info_url:=file:///home/cat/.ros/camera_info/camera1.yaml respawn:=true
```

验证：

```bash
rostopic echo -n1 /camera1/camera_info
```

判据：`width/height` 与运行分辨率一致，`K` 不为全零（未标定时为默认值）。

### F-3 frame_id 与外参

- `camera1_frame_id` / `camera2_frame_id` 必须与实机 URDF/TF 中的相机 frame 一致；
  本节点只写 `header.frame_id`，**不发布 TF**。
- 相机俯仰角可调，**调完俯仰必须复核外参**（内参不受影响）。
- 板卡当前若不运行 `robot_state_publisher`，TF 链不存在属预期，接整车联调时再验：

```bash
rosrun tf tf_echo base_link camera1_link
```

---

## 8. 阶段 G：下位机串口链路

分两步：不接 MCU 先验协议，接上 MCU 再验真实链路。话题与参数说明见 `src/rescue_control/README.md`，协议本身见 `doc/commu/上位机协议_v2.md`。

### G-1 无 MCU：PTY 虚拟下位机

终端 1（虚拟下位机，启动后打印 PTY 路径；Ctrl-C 退出并打印收到的所有帧）：

```bash
rosrun rescue_control virtual_mcu.py
# 虚拟下位机就绪：/dev/pts/3
```

终端 2（节点指向该 PTY）：

```bash
rosrun rescue_control serial_bridge_node _port:=/dev/pts/3 _reconnect_interval:=0.3
```

终端 3（逐条下发）：

```bash
rostopic echo /vehicle/online
rostopic pub -1 /decision/cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}}'
rostopic pub -1 /decision/cmd_vel geometry_msgs/Twist '{linear: {y: 0.3}}'
rostopic pub -1 /decision/cmd_move rescue_control/MoveCommand '{x_cm: 20, y_cm: 0, speed_cm_s: 40}'
rostopic pub -1 /decision/cmd_servo rescue_control/ServoCommand '{id: 1, angle_deg: 135.0}'
rostopic pub -1 /decision/cmd_vel_time rescue_control/TimedVelCommand '{twist: {linear: {x: 0.2}}, dur_ms: 300}'
rostopic pub -r 10 /decision/cmd_pose rescue_control/PoseCommand '{vx_w: 0.5, vy_w: 0.0, yaw: 1.5708, wz: 0.3}'   # Ctrl-C 停止
rostopic pub -1 /decision/estop std_msgs/Bool '{data: true}'
```

判据（虚拟下位机打印的载荷；与下位机直通：`+x` 前、`+y` 左，单位 cm/s、cm）：

| 指令 | 期望载荷 |
|---|---|
| 前进 0.2 m/s | `14 00 00 00 00 00`（vx = 20 cm/s） |
| 向左 0.3 m/s | `00 00 1e 00 00 00`（vy = +30 cm/s） |
| 前进 20 cm @40 | `14 00 00 00 28 00` |
| 舵机 id=1 135° | `01 46 05` |
| 定时 300 ms | `14 00 00 00 00 00 2c 01` |
| 场地系 0.5 m/s、yaw 90°、wz 0.3 | `32 00 00 00 84 03 2c 01`（vx_w=50、vy_w=0、yaw=900、wz=300） |
| 急停 | `00`，随后收到 `EVENT(02 00)` 与 `ACK` |

另外要看到：

- 停发 `cmd_vel` 满 `cmd_vel_timeout`（部署默认 0.2 s）后补发一帧全零速度；节点 Ctrl-C 退出前也补发一帧零速。
- 停发 `cmd_pose` 满 `cmd_pose_timeout`（默认 0.3 s）后桥日志出现 `no cmd_pose for 0.30 s, stopped repeating`；再过 300 ms 虚拟下位机回 `EVENT(03 00)`，桥日志出现 `vehicle reports CMD_POSE timeout`。
- 同时发 `cmd_vel` 和 `cmd_pose` 时，桥只转发后收到的那个，另一个停发（两边不会互相打断）。

### G-2 接 MCU：真实链路

```bash
ls -l /dev/ttyS0                                        # 板载 UART，launch 默认 port
roslaunch rescue_control serial_bridge.launch           # cat 用户已在 dialout 组
```

判活与上报：

- `rostopic echo /vehicle/online` → `True`；`/vehicle/uptime` 持续递增。
- 下位机长按 KEY1/KEY2 应推送 `FIELD_STATUS` → `/vehicle/field_status` 收到出生点与红蓝方，节点自动回 `HOST_ACK`，下位机停止重发。
- 拔掉串口线 2 s 再插回：日志依次出现 `serial port disconnected` → `serial port opened` → `vehicle online`，无需重启节点。

**行为序列测试（推荐）**：`decision_sim.py` 模拟决策层，只用 `cmd_vel` / `cmd_vel_time` / `cmd_servo` 组合出完整动作（首次务必架空轮子）：

```bash
rosrun rescue_control decision_sim.py --speed 0.15 --no-servo --no-timed   # 先只验链路与连续速度
rosrun rescue_control decision_sim.py --speed 0.2                          # 全量，约 19 s
```

| 序列 | 期望 |
|---|---|
| 直行 / 原地左转 / 斜向 / 横移 | 方向与标签一致（左转逆时针、横移向左） |
| 停发 1.2 s | 0.2 s 后自动停车 |
| 两次 `cmd_vel_time` | 到时自停；`ACK`、`MOVE_DONE` 的 `seq` 与下发一致且 `result=0` |
| 两个舵机扫描 | 按 15° 分步扫动，每条回 `ACK result=0` |
| 边走边转 + 中途动舵机 | 全程不停顿（停顿即说明组合发送卡住了速度通道） |

日志里 `>>>` 是本脚本发出的指令，`<<<` 是 `/vehicle/*` 回报，行首为相对启动的秒数。

也可以逐条手发 G-1 的 `rostopic` 指令，确认定点、急停等协议级指令。

**场地系速度 `cmd_pose`（v2 新增）**：车架空后再测，先给小值（`wz` 很灵敏）：

```bash
rostopic pub -r 10 /decision/cmd_pose rescue_control/PoseCommand '{vx_w: 0.2, vy_w: 0.0, yaw: 0.0, wz: 0.0}'   # Ctrl-C 停止
```

判据：

- 车沿场地 +x 方向平移，车头保持 0°；每帧回 `ACK(cmd_type=7, result=0)`（10 Hz，用 `rostopic hz /vehicle/ack` 核对约 10 Hz）。
- 把 `yaw` 改成 `1.5708` 再发：车应保持车头朝场地 +y（90°）、沿场地 +x 平移，即相对车体向右侧移。
- 加 `wz: 0.5`：边自转边平移；`|wz|` 越大平移速度被压得越低（自转优先）。
- Ctrl-C 停发后 0.3 s 桥停止重发，再 0.3 s 下位机自停并回 `EVENT(3)`；`rostopic echo /vehicle/event` 能看到 `code: 3`。
- 发 `cmd_pose` 期间再发 `cmd_vel`：车立即切回普通速度模式（桥同时停发 pose）。

**注意**：`CMD_MOVE` / `CMD_VEL_TIME` 执行期间桥会忽略 `cmd_vel` / `cmd_pose`（动作结束后恢复发送最新速度）；任何异常先发 `/decision/estop true`。

---

## 9. 远程看图（可选）

板卡端启动前设置 IP，否则远端订阅不到：

```bash
export ROS_IP=10.137.15.112
```

主机（WSL）端：

```bash
source /opt/ros/noetic/setup.bash && export ROS_MASTER_URI=http://10.137.15.112:11311 && export ROS_IP=10.137.15.22 && rqt_image_view
```

在 `rqt_image_view` 中选 `/camera1/image_raw` 并把传输方式切到 `compressed`。
两端都是 Noetic，消息 MD5 一致，无需改代码。带宽紧张时只远程看检测话题（数据量小）。

---

## 10. 常见故障速查

| 现象 | 原因 | 处理 |
|---|---|---|
| `device does not exist` | 设备号填错 / 相机未插好 / 用了 metadata 节点 | `v4l2-ctl --list-devices` 确认采集节点 |
| `permission denied` | 用户不在 `video` 组 | `sudo usermod -aG video $USER` 后重新登录 |
| 只有一路出图 | 另一路设备不存在或打开失败 | 预期提示 `only one camera is running`；查该路设备 |
| `select timeout` | 掉线或带宽不足 | 换 MJPG / 降分辨率 / 分插不同控制器 |
| 画面全黑 | 镜头盖、环境光、曝光为 0 | 先查硬件，再 `v4l2-ctl -c exposure_auto=1` |
| 检测话题一直为空数组 | 场景里没有四类目标，或阈值过高 | 换目标、降 `conf_threshold` |
| 检测节点无输出也不报错 | 图像编码不是 rgb8/bgr8 | 看 `ROS_WARN unsupported encoding` |
| 类别名不对（如 person） | 标签文件错 / 用到 80 类模型 | 确认 `config/rescue_labels.txt` 4 行且模型是 4 类 |
| 构建日志 `skipping yolo11_detector` | 找不到 librknnrt / librga / im2d.h | 查 §1.2 三个文件 |
| `no detector started; exiting` | 两路都启用但都初始化失败 | 关掉不存在的一路：`camera2_enabled:=false` |
| `RKNN model version not match` | 模型与 librknnrt 版本不一致 | 需 1.6.0 组合；仍报错联系模型交付方 |
| 帧率只有 16~17 Hz | 相机本身能力 | 正常，按 ~16 fps 设计节拍 |
| 插相机板卡重启 | USB 供电浪涌 | 换带供电 HUB，避免直连板载口 |
| 时间戳为 0 | `use_sim_time=true` | `rosparam set /use_sim_time false` 后重启节点 |
| 远端 `rqt_image_view` 无图 | 未设 `ROS_IP` 或选了 raw 传输 | 按 §9 设置，远端选 compressed |
| `open /dev/ttyS0 failed`、`vehicle offline` | 串口打不开（用户不在 `dialout` 组）、MCU 未上电 | 按 `deployment_guide.md` §3.1 处理权限；`sudo -E` 启动 |
| `vehicle offline` 但串口能打开 | MCU 没回 `PONG`（波特率不匹配 / 固件未跑） | 核对 921600 8N1，用 `virtual_mcu.py` 对比确认节点侧正常 |
| 车不动但 `cmd_vel` 已在发 | 下位机不在上位机档（CH5）、或收到 `ACK(3)` | 查 `/vehicle/state` 的 `source`，拨 CH5 |
| 收到 `ACK(result=3)` | 当前模式拒绝（CH5 不在上位机档） | 不要盲目重发，先看控制源 |

---

## 11. 验收记录表

测试人：__________　日期：__________　板卡：__________　相机：__________

| # | 检查项 | 命令/依据 | 结果 | 备注 |
|---|---|---|---|---|
| 1 | 系统 aarch64 / 20.04 | §1.2 | ☐ | |
| 2 | `usb_cam` 0.3.7 | §1.2 | ☐ | |
| 3 | librknnrt / rga / 模型在位 | §1.2 | ☐ | |
| 4 | `catkin build` 通过且三个可执行文件、两个脚本都在 | §1.3 | ☐ | |
| 5 | 假图 → 检测输出正确（A） | §2 | ☐ | 检出数：____ |
| 6 | 单路 ~16 Hz，encoding rgb8（B） | §3 | ☐ | 实测 Hz：____ |
| 7 | 两路同时无 timeout（C） | §4 | ☐ | 实测 Hz：____/____ |
| 8 | udev 固定名拔插后不变（C） | §4 | ☐ | |
| 9 | 两路实时检测，延迟稳定（D） | §5 | ☐ | delay：____ ms |
| 10 | 四类目标逐一可检出（D） | §5 | ☐ | 阈值：____ |
| 11 | 30 min 长跑 RSS/温度稳定（E） | §6 | ☐ | RSS：____ MB，温度：____ °C |
| 12 | 掉线后可自动恢复（E） | §6 | ☐ | |
| 13 | 标定文件加载，camera_info 非零（F） | §7 | ☐ | |
| 14 | frame_id 与 URDF 一致（F） | §7 | ☐ | |
| 15 | 冷启动自恢复（E-3） | §6 | ☐ | |
| 16 | 虚拟下位机协议自检：七条指令载荷正确（G-1） | §8 | ☐ | |
| 17 | `cmd_vel` 超时（0.2 s）补零速、退出前补零速（G-1） | §8 | ☐ | |
| 18 | 接 MCU 后 `vehicle online`、`uptime` 递增（G-2） | §8 | ☐ | |
| 19 | 实车动作与指令一致 + 拔插自动重连（G-2） | §8 | ☐ | |
| 20 | `decision_sim.py` 全序列通过（含 `ACK`/`MOVE_DONE`、舵机、组合动作） | §8 | ☐ | |
| 21 | `cmd_pose` 帧编码正确、10 Hz 重发、停发后收到 `EVENT(3)`（G-1） | §8 | ☐ | |
| 22 | 实车 `cmd_pose` 平移/转向/自转与 `yaw`、`wz` 一致（G-2） | §8 | ☐ | |

---

## 12. 红线与注意事项

1. **不要改预处理/后处理**：640 输入、letterbox pad 114、RGB、不归一化、类别顺序
   `0 material / 1 danger / 2 core / 3 casualty`。改了要重做精度回归。
2. **不要用 `cv_bridge`**：板端导入异常，节点已直接读 `msg->data`。
3. 模型不放仓库，路径 `/opt/models/best_rk3588_i8.rknn`；换模型必须与 librknnrt 1.6.0 对齐。
4. 相机节点是**单进程双线程**，一路掉线会终止整个进程，这是上游 `usb_cam` 行为；用 `respawn:=true` 兜底，
   不要试图在节点里拦截。
5. 拔插相机前确认使用带供电 HUB，避免板卡重启打断测试。
6. 修改 launch 默认值前先确认不是给主机调试用的；实机差异通过命令行参数或单独部署 launch 覆盖。
