# 物块感知定位 · 交接文档

面向接手同事。目标平台 **RK3588 + Ubuntu 20.04 + ROS1 Noetic**。
本包只做「检测框 → 坐标」的换算，输出三个话题，**不做跨帧跟踪**。

---

## 一、系统组成与数据流

```
  Livox Mid-360S ──► livox_ros_driver2 ──► FAST-LIO ──► /Odometry ──┐
                                                                    │
  实机单摄 ──────► dual_usb_cam ──► /camera1/image_raw ──► YOLO11 ──┼──► /camera1/detections
                                                                    │
                                              block_perception ◄────┘
                                                     │
                             ┌───────────────────────┼───────────────────────┐
                             ▼                       ▼                       ▼
                    /block_perception/      /block_perception/      /block_perception/
                      odom_aligned            blocks_camera            blocks_global
                    （左转 45° 坐标系）        （相机系相对量）          （全局坐标）
```

---

## 二、三个输出话题

### 1. `/block_perception/odom_aligned` — 左转 45° 坐标系位姿

| 项 | 值 |
|---|---|
| 类型 | `nav_msgs/Odometry` |
| 频率 | 与输入里程计相同（10 Hz） |
| `header.frame_id` | `camera_init`（里程计原点所在的帧） |
| `child_frame_id` | `camera_aligned` |

内容 = `/Odometry` 的位姿**整体左转** `odom_yaw_offset_deg`（当前 −45°）之后的结果，
使地图 `+x` 对齐摄像头光轴。下游直接用 `pose.pose` 即可，不需要再自己转。

> 为什么需要：`/Odometry` 的 yaw 是车体朝向，而相机光轴左偏 45°。
> 转到这个坐标系后，`+x` 就是"相机正前方"，读图和写策略都不用再心算 45°。

### 2. `/block_perception/blocks_camera` — 相机系检测结果

| 项 | 值 |
|---|---|
| 类型 | `block_localizer/BlockDetectionArray` |
| 频率 | 随输入检测发布，具体以当前板卡实测为准 |
| `header.frame_id` | `camera_aligned`（虚拟帧，不是 TF 实体） |

每条 `BlockDetection`：

| 字段 | 含义 |
|---|---|
| `class_id` | 0 material / 1 danger / 2 core / 3 casualty |
| `class_name` | 可读名 |
| `confidence` | YOLO 置信度 |
| `forward_m` | 相机系 x，向前为正 |
| `left_m` | 相机系 y，向左为正 |
| `range_m` | 相机到地面落点的水平距离 |
| `bearing_deg` | 相对光轴的方位角，图像右侧为正 |
| `v_px` | 实际参与解算的像素行（框中心或框底） |

**完全不含位姿**。只想做"前方 0.8 m 偏左 0.3 m 有个 material"这类判断时用它。

### 3. `/block_perception/blocks_global` — 全局坐标结果

| 项 | 值 |
|---|---|
| 类型 | `block_localizer/BlockGlobalArray` |
| 频率 | 随输入检测发布，具体以当前板卡实测为准 |
| `header.frame_id` | 里程计的 `frame_id`（`camera_init`） |

每条 `BlockGlobal`：`class_id` / `class_name` / `confidence` / `x` / `y` / `range_m`。

坐标在**地图系**：`+x` = 摄像头光轴方向，原点 = SLAM 启动时刻的机器人位置。

**没有 `id` 字段** —— 每帧独立换算，同一物体在相邻帧是不同的数组元素。
需要跨帧身份时，请自行在算法侧按位置关联（本包不提供）。

---

## 三、启动

### 一键启动（推荐）

```bash
bash ~/ROS/my_project/use/scripts/start_system.sh            # SLAM + 相机 + YOLO + 感知
bash ~/ROS/my_project/use/scripts/start_system.sh --viz      # 额外开网页可视化
bash ~/ROS/my_project/use/scripts/start_system.sh --no-slam  # SLAM 已单独起好
bash ~/ROS/my_project/use/scripts/start_system.sh stop       # 停止全部
bash ~/ROS/my_project/use/scripts/start_system.sh status     # 节点 / 频率 / 端口
```

脚本会**等每一步的话题真正出数据**再进下一步，失败会打印对应日志路径。
日志在 `/tmp/stack_<模块>.log`。

可视化地址 `http://<板子IP>:8080/`，单帧快照 `/snapshot`。

### 单独启动感知

```bash
source /home/cat/ROS/env.sh
roslaunch block_localizer perception.launch
```

前提：`/Odometry` 与 `/camera1/detections` 已在发布。

---

## 四、配置

唯一需要关心的文件：**`config/perception.yaml`**。

以下是当前单摄配置的板端读数，具体值以板卡 `config/perception.yaml` 为准。

| 参数 | 值 | 说明 |
|---|---|---|
| `hfov_deg` | 86.25 | 去畸变后等效水平视场角（→ fx = 683.3） |
| `fy_px` | 634.0 | 9 点拟合 |
| `cx_px` | 675.0 | 网格标定拟合的主点列 |
| `cy_px` | 360.0 | |
| `camera_pitch_deg` | 32.04 | 光轴向下俯仰，12 月 13 日网格标定记录 |
| `camera_height_m` | 0.15 | 镜头离地 |
| `camera_offset_x_m` / `_y_m` | 0.0125 / 0.0225 | 相对 `body` 系 |
| `camera_yaw_deg` | 45.5 | 光轴相对车体前向，左正 |
| `odom_yaw_offset_deg` | −45.0 | 里程计 → 地图的旋转 |
| `range_model` | `ground_ray` | 反投影射线打地面（`area` 为旧的面积法） |

重新标定的工具在 `scripts/`：`snap_frame.py`（记录）、`extrinsic_fit.py`（离线拟合）、
`calib_pose.py`（内参/俯仰）。数据存档在 `config/calib/`。

---

## 五、精度与已知局限

下表和检测距离为历史测试记录。当前单摄链路已由项目负责人调试验证，本次未取得新的精度、距离或帧率测量值。

| 项 | 实测 |
|---|---|
| 阶段一距离精度（9 点标定） | 平均 1.31%，最大 2.88% |
| 跨帧全局坐标散布 | 6~35 mm（目标距离 0.3~0.8 m） |
| 停车静止抖动 | 2 mm |
| 换朝向后一致性 | 98° 跨度内同一物块偏差 6~12 mm |

局限（务必向下游交代）：

1. **地图原点在上电时刻**。每次重启 SLAM，同一物块的"全局坐标"都会变，
   跨会话不可比。需要绝对坐标时必须配合外部参考。
2. **机器人被搬动会让 FAST-LIO 地图断裂**，全局坐标整体平移（实测 23 cm）。
   只有靠轮子驱动才保持地图一致。
3. **检测可靠区间约 0.4~1.5 m**（40 mm 方块，1280×720）。2 m 处框仅约 18×18 px，
   需把 `conf_threshold` 降到 0.45~0.5 才能检出，低于 0.5 又容易误检。
4. **只做粗估计**：不建模物块自身高度造成的投影偏移（框中心 vs 真实落点）。
5. 实机可视化配置只列出 `camera1`。远端定位和近距校准消费同一个 `/camera1/detections`。
6. **板端时钟不准**（停在 2024-06），跨机对比时间戳时注意。

---

## 六、坐标系约定（容易搞错）

三个位姿话题都在发，**本项目统一用 `/Odometry`**：

| 话题 | child_frame | 与本项目的关系 |
|---|---|---|
| `/Odometry` | `body` | ✅ 全部标定与运行基于它 |
| `/Odometry_lidar` | `body_lidar` | 雷达光心，朝向与 `body` 相同，水平差 2.54 cm |
| `/Odometry_base` | `base_link` | 位置与 `body` 相同，仅把安装 roll 抬平 1.09° |

雷达是平装的（roll/pitch 都在 ±0.5° 内），**不做任何基准换算**。
`camera_offset_*` 是相对 `body` 的量。

---

## 七、文件清单

```
use/
├── msg/                        三个输出用的消息定义
├── config/
│   ├── perception.yaml         ★ 唯一需要改的配置
│   ├── viz_cameras.yaml        可视化：每路相机的话题与是否已标定
│   └── calib/                  历史标定数据存档
├── launch/
│   ├── perception.launch       ★ 感知节点
│   └── viz.launch              网页可视化
├── scripts/
│   ├── block_perception_node.py ★ 节点本体
│   ├── block_geometry.py        几何解算（纯标准库，可脱离 ROS 单测）
│   ├── start_system.sh          ★ 一键启动
│   ├── visualizer_node.py       多相机 + 全局地图网页
│   ├── snap_frame.py / extrinsic_fit.py / calib_*.py   标定工具
│   │   （snap_frame 自动识别新/旧话题，记录里同时含相机系与全局量）
│   └── probe_multi.py           离线单帧探针
└── README.md                   完整设计文档（含几何推导）
```

`block_localizer_node.py` / `block_tracking.py` 与 `phase*.launch` 是早期多阶段版本
（含跨帧跟踪），**交接不需要**，保留仅为兼容。

## 七点五、换机器怎么搬

本包**不是自包含**的，搬机器时按下面三层看：

### 1. 纯算法层（任何机器都能跑）

`block_geometry.py` + `test/` 只用 Python 标准库，不需要 ROS：

```bash
cd test && bash run_tests.sh     # 153 个单测
```

### 2. 感知节点（任何 ROS1 Noetic 机器）

```bash
# 1) 把 use/ 放到某个 catkin 工作空间的 src/ 下（目录名需为 block_localizer）
ln -s /path/to/use ~/ws/src/block_localizer
# 2) 编译：消息需要生成，不能只复制源码
cd ~/ws && catkin build block_localizer
# 3) 改硬编码路径（见下）
# 4) 起节点
roslaunch block_localizer perception.launch
```

**必须重新 `catkin build`** —— `msg/` 里的 4 个消息是编译期生成的，直接拷 `devel/` 目录不可靠。

### 3. 完整系统（还需要外部依赖）

| 依赖 | 提供什么 | 来源 |
|---|---|---|
| `rescue_control` | `/cameraN/detections`（`Detection2DArray`）+ `dual_usb_cam` + `yolo11_detector` | 队里的 `rescue_robot` 仓库，**不在本包内** |
| `livox_ros_driver2` | `/livox/lidar`、`/livox/imu` | slam_ws |
| `FAST_LIO` | `/Odometry` | slam_ws（含重力/前向对齐补丁） |
| `Livox-SDK2` | 雷达驱动底层库 | 装到 `/usr/local` |
| 硬件 | Mid-360S、USB 广角相机 | — |

`Detection2DArray` 是必需输入类型。换到没有 `rescue_control` 的机器时，把
`perception.yaml` 的 `det_msg_type` 改成 `yolo11_detector` 实际使用的类型即可
（支持 `vision_msgs/Detection2DArray` 等）。

### 必须改的硬编码路径

| 文件 | 内容 | 说明 |
|---|---|---|
| `scripts/start_system.sh` | `source /home/cat/ROS/env.sh` | 改成新机器的环境脚本 |
| `scripts/rec.sh` | 同上 + 默认输出 `/home/cat/ROS/rec.jsonl` | |
| `scripts/snap_frame.py` | 默认 `--jsonl /home/cat/ROS/frames.jsonl` | 可用参数覆盖 |

`env.sh` 本身是板端专用的（同时 source `rescue_robot` 与 `slam_ws` 并补回被覆盖的
`ROS_PACKAGE_PATH`），新机器要按同样思路重建：

```bash
source /opt/ros/noetic/setup.bash
source <rescue_robot>/devel/setup.bash
source <slam_ws>/devel/setup.bash
# catkin 的 setup.bash 会覆盖下面三个变量，需手动补回前一个工作空间的路径
export ROS_PACKAGE_PATH=<rescue_robot>/src:$ROS_PACKAGE_PATH
export PYTHONPATH=<rescue_robot>/devel/lib/python3/dist-packages:$PYTHONPATH
export CMAKE_PREFIX_PATH=<rescue_robot>/devel:$CMAKE_PREFIX_PATH
```

### 硬件相关的配置（不在本包内，但会一起丢）

| 项 | 位置 |
|---|---|
| 雷达 IP / SN 绑定 | `slam_ws/src/livox_ros_driver2/config/MID360s_config.json`、`launch_ROS1/msg_MID360s.launch` |
| 相机设备名 | `rescue_control` 的 `dual_usb_cam.launch` |
| 网卡静态 IP | `192.168.1.50/24`（`nmcli` 配置，**手配会被 DHCP 冲掉**） |

### 标定数据

所有标定结果都在 `config/perception.yaml` 里，纯文本，跟着包走即可。
原始标定记录在 `config/calib/`（4 份 jsonl + 1 份 csv），可用于重算。

单元测试（开发机，不需要 ROS）：

```bash
cd test && bash run_tests.sh
```
