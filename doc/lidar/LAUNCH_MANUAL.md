# 板端感知栈启动流程拆解与原始 roslaunch 用法

> 性质：本方（决策/上位机侧）对板卡启动脚本的**只读调研**，不是权威定义。
> 权威来源：板卡 `/home/cat/ROS/OPERATION.md`、各 `*.launch` 与 `config/*.yaml` 原文。
> 约束：板卡侧代码（脚本、launch、配置）**一律不改**；本文只描述、不打补丁。
> 调研方式：仅执行 `cat / ls / grep / rosnode list / rostopic list / ip` 等读取命令，未启停任何节点、未写入板卡文件。

调研日期：2026-12-03　板卡：lubancat（RK3588，Ubuntu 20.04，ROS Noetic）

---

## 一、板卡环境速览

| 项 | 值 | 说明 |
|---|---|---|
| 主机 / 用户 | `lubancat` / `cat` | SSH：`cat@<板卡局域网 IP>`，ed25519 免密、sudo 免密 |
| 网卡 | `eth0 = 192.168.1.50/24` | **雷达专用网段**；MID-360S 地址 `192.168.1.196`，端口 56100–56501 |
| 网卡 | `wlan0 = DHCP`（调研时 `10.178.197.112`） | 办公/调试网段，网页可视化从这里访问 |
| 工作空间 A | `/home/cat/ROS/rescue_robot` | 相机 `dual_usb_cam` + `yolo11_detector`（本仓库部署副本） |
| 工作空间 B | `/home/cat/ROS/slam_ws` | `livox_ros_driver2`、`FAST_LIO`；`src/block_localizer` 是指向 `/home/cat/ROS/my_project/use` 的软链接 |
| 感知包 | `block_localizer` | Python 脚本，安装到 `slam_ws/devel/lib/block_localizer/` |
| ROS Master | `http://127.0.0.1:11311` | 由 `env.sh` / `~/.bashrc` 固定；`roslaunch` 找不到 master 时会自己拉起 `rosmaster` |
| 模型 | `/opt/models/best_rk3588_i8.rknn` | 不入仓库 |

启动前必须满足：`eth0` 已配置 `192.168.1.50`（否则雷达驱动收不到点云）；相机出现在 `/dev/video0`…`/dev/video3`；运行用户能打开串口/视频设备（`cat` 已在 `video`、`dialout` 组）。

---

## 二、脚本启动链拆解

### 2.1 入口层级

```
/usr/local/bin/perception          （软链接）
  → /home/cat/ROS/start.sh         （只做 exec 转发）
    → /home/cat/ROS/my_project/use/scripts/start_system.sh   （真正的启动逻辑）
```

`start.sh` 全文就是一行：

```bash
exec bash /home/cat/ROS/my_project/use/scripts/start_system.sh "$@"
```

也就是说，`perception viz` 等价于 `bash /home/cat/ROS/start.sh viz`，也等价于
`bash /home/cat/ROS/my_project/use/scripts/start_system.sh viz`。

另有一个**旧版**脚本 `/home/cat/ROS/stack.sh`，见 §2.5，**不要**拿它当感知栈入口。

### 2.2 `env.sh` 做了什么

`/home/cat/ROS/env.sh` 是所有脚本共同的环境前置，共四件事：

1. `source /opt/ros/noetic/setup.bash`；
2. 依次 source `rescue_robot/devel/setup.bash`、`slam_ws/devel/setup.bash`；
3. 因为后 source 的 `slam_ws` 会覆盖 `ROS_PACKAGE_PATH` / `PYTHONPATH` / `CMAKE_PREFIX_PATH`，
   再把 `rescue_robot` 的三条路径补回去（`_rc_shadow` 函数，已去重）；
4. 固定 `ROS_MASTER_URI=http://127.0.0.1:11311`、`ROS_IP=127.0.0.1`。

第 4 条是脚本能"本机自洽"的关键，也是**跨机订阅失败的根源**，见 §五。

> 交互式终端里 `~/.bashrc` 也 source 了两个工作空间（`slam_ws` 用 `--extend`，不会覆盖
> `rescue_robot`），并按 `eth0` 优先计算 `ROS_IP`。因此手工敲命令时**不 source `env.sh` 也能跑**，
> 但会得到 `ROS_IP=192.168.1.50` 而不是 `127.0.0.1`——两种取值各有用途，别混着排查。

### 2.3 `start_system.sh` 逐步拆解

核心是"**启动一个 → 等它真出数据 → 再启动下一个**"，四个阶段：

| 阶段 | 命令 | 等待判据（最长等） | 日志 |
|---|---|---|---|
| 1/4 雷达驱动 | `roslaunch livox_ros_driver2 msg_MID360s.launch` | `/livox/lidar` 有 `average rate`（40 s） | `/tmp/stack_lidar.log` |
| 1/4 SLAM | `roslaunch fast_lio mapping_mid360s.launch rviz:=false` | `/Odometry` 有 `average rate`（50 s） | `/tmp/stack_lio.log` |
| 2/4 相机 | `roslaunch rescue_control dual_usb_cam.launch` | `/camera1/image_raw`（40 s） | `/tmp/stack_cam.log` |
| 3/4 YOLO | `roslaunch rescue_control yolo11_detector.launch` | `/camera1/detections`（60 s） | `/tmp/stack_det.log` |
| 4/4 感知 | `roslaunch block_localizer perception.launch` | `/block_perception/blocks_global`（30 s） | `/tmp/stack_perception.log` |
| 可选 可视化 | `roslaunch block_localizer viz.launch` | 固定 `sleep 10` + 检查 8080 监听 | `/tmp/stack_viz.log` |

辅助函数：

- `start_bg <名字> <命令…>`：`setsid nohup … > /tmp/stack_<名字>.log 2>&1 < /dev/null &`，
  进程脱离当前会话（SSH 断开不受影响），并把 PID 写进 `/tmp/stack_<名字>.pid`。
- `wait_rate <话题> <秒数>`：每秒跑一次 `timeout 5 rostopic hz <话题>`，抓 `average rate`；
  超时即 `fail` 并提示看哪个日志。
- `stop`：`rosnode kill -a`，再按 `/tmp/stack_*.pid` 逐个 `kill`。
- `status`：打印 `rosnode list`、五个关键话题的频率、8080 是否监听。

**参数只有三个**：`--viz` / `viz`、`--no-slam`、`stop` / `status`。没有任何 launch 参数透传能力。

**等待的含义**：ROS 节点本身会等话题，所以严格说顺序不是硬依赖；脚本的等待主要为了
①快速失败（雷达没数据就别继续）②让 SLAM 原点在确定性时刻建立 ③避免感知节点在
`/Odometry` 尚未更新时反复丢帧（`max_odom_age_s: 0.25`）。手工启动时如果不想等，
直接用 `rostopic hz` / `rostopic echo -n1` 自己确认即可。

### 2.4 脚本行为的手工等价命令

```bash
# wait_rate 的等价写法（3 秒内看到频率即视为就绪）
timeout 6 rostopic hz /livox/lidar

# 只看有没有数据
timeout 5 rostopic echo -n1 /Odometry

# stop 的等价写法（谨慎：会杀掉本机所有节点，包括自己的 serial_bridge）
rosnode kill -a

# status 的等价写法
rosnode list
timeout 6 rostopic hz /block_perception/blocks_global
ss -ltn | grep 8080
```

### 2.5 `stack.sh` 与 `phase1_static`：容易误用的旧脚本

`/home/cat/ROS/stack.sh` 是另一套**固定 sleep**的简化启动器（`vision` / `slam` / `viz` / `full`），
和交接给我们的接口**不对应**：

- 它的 `vision` 分支起的是 `block_localizer phase1_static.launch`，即 `block_localizer_node.py`
  的静态单帧模式（不接 SLAM、不输出 `/block_perception/*`，只发 `~markers` 和 `~blocks_json`）；
- `status` 检查的也是早期话题 `/block_localizer/blocks_json`；
- 没有就绪判据，只有 `sleep 10/12/6`。

所以 `stack.sh` 只适合拍单帧照片做标定（阶段一），**不能**替代 `perception.launch`。
交接文档里说的三个 `/block_perception/*` 话题，只有 `perception.launch` 会产出。

---

## 三、原始 roslaunch 用法

### 3.1 环境准备（每个新终端）

```bash
source /home/cat/ROS/env.sh
```

或手工等价（与本仓库部署习惯一致）：

```bash
source /opt/ros/noetic/setup.bash
source /home/cat/ROS/rescue_robot/devel/setup.bash
source /home/cat/ROS/slam_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
```

`roslaunch` 连不上 master 会自动拉起 `rosmaster`，不需要单独 `roscore`；
但**已经有 master 时**（例如串口桥正在跑），新 launch 会直接挂到上面，这是正常行为。

### 3.2 分终端启动（推荐，等价于脚本全流程）

按顺序开 5 个终端（可以并行，但建议按此顺序确认判据）：

**① 雷达驱动**

```bash
roslaunch livox_ros_driver2 msg_MID360s.launch
```

发布 `/livox/lidar`（CustomMsg，10 Hz）与 `/livox/imu`（200 Hz）。
判据：`timeout 6 rostopic hz /livox/lidar` 有频率。

**② FAST-LIO**

```bash
roslaunch fast_lio mapping_mid360s.launch rviz:=false
```

消费上面两个话题，发布 `/Odometry`（`camera_init → body`，10 Hz）、`/Odometry_base`、`/Odometry_lidar`、
`/cloud_registered`、`/path` 等。感知节点只读 `/Odometry`。
判据：`timeout 6 rostopic hz /Odometry` 有频率。
**不要**再单独起一份驱动或 SLAM，会抢 56100 端口。

**③ 双 USB 相机**

```bash
roslaunch rescue_control dual_usb_cam.launch
```

发布 `/camera1/image_raw`、`/camera1/camera_info`、`/camera2/*`。
判据：`timeout 6 rostopic hz /camera1/image_raw`。

**④ YOLO11 检测**

```bash
roslaunch rescue_control yolo11_detector.launch
```

发布 `/camera1/detections`、`/camera2/detections`（`rescue_control/Detection2DArray`）。
判据：`timeout 10 rostopic hz /camera1/detections`。

**⑤ 感知节点**

```bash
roslaunch block_localizer perception.launch
```

节点名 `block_perception`，输出 `/block_perception/odom_aligned`、`/block_perception/blocks_camera`、
`/block_perception/blocks_global`。
判据：`timeout 10 rostopic hz /block_perception/blocks_global`。

**⑥（可选）网页可视化**

```bash
roslaunch block_localizer viz.launch
```

节点名 `block_viz`，监听 `0.0.0.0:8080`，`http://<板卡局域网IP>:8080/`。

### 3.3 合并启动雷达 + SLAM

板卡已提供一体 launch（等价于 ①② 两条命令）：

```bash
roslaunch fast_lio mid360s_all.launch rviz:=false
```

它用 `<include>` 串起 `msg_MID360s.launch` 与 `mapping_mid360s.launch`。

### 3.4 一次装下整个栈（可选，需自己建文件）

脚本的唯一附加价值是"等话题"；如果接受"起来等它自己连上"，可以写一个 launch 一次拉起全部
（**放在本方仓库**，例如 `src/rescue_control/launch/board_perception_stack.launch`，不要写进板卡
`block_localizer`）：

```xml
<launch>
  <arg name="rviz" default="false"/>
  <arg name="camera_config" default="$(find block_localizer)/config/perception.yaml"/>

  <include file="$(find livox_ros_driver2)/launch_ROS1/msg_MID360s.launch"/>
  <include file="$(find fast_lio)/launch/mapping_mid360s.launch">
    <arg name="rviz" value="$(arg rviz)"/>
  </include>
  <include file="$(find rescue_control)/launch/dual_usb_cam.launch"/>
  <include file="$(find rescue_control)/launch/yolo11_detector.launch"/>
  <include file="$(find block_localizer)/launch/perception.launch">
    <arg name="config" value="$(arg camera_config)"/>
  </include>
</launch>
```

```bash
roslaunch rescue_control board_perception_stack.launch
```

注意：`$(find block_localizer)` 要求已 source `slam_ws/devel/setup.bash`；这种写法没有失败早停，
相机设备缺失等错误只会打到各自日志里。

### 3.5 停止

```bash
rosnode kill -a
```

或在对应终端 `Ctrl-C`（`roslaunch` 会带走自己的节点；若它是 master 的拉起者，master 也随之退出）。
`rosnode kill -a` 是全局的，会顺带杀掉串口桥等无关节点。

---

## 四、参数覆盖速查

### 4.1 `livox_ros_driver2/msg_MID360s.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `bd_list` | `ARMCP560032596` | 雷达序列号（当前硬件） |
| `xfer_format` | `1` | 1 = CustomMsg（FAST-LIO 需要） |
| `publish_freq` | `10.0` | 点云发布频率 |
| `msg_frame_id` | `livox_frame` | 点云 frame |
| `data_src` | `0` | 0 = 实时，1 = lvx 文件回放 |
| `lvx_file_path` | `livox_test.lvx` | `data_src=1` 时生效 |
| `rosbag_enable` | `false` | `true` 时附带 `rosbag record -a` |
| `rviz_enable` | `false` | 该 launch 内未使用，保持默认 |

用法：`roslaunch livox_ros_driver2 msg_MID360s.launch publish_freq:=10.0`

### 4.2 `fast_lio/mapping_mid360s.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `rviz` | `true` | 是否起 RViz（板上无显示时传 `false`） |

其余参数写死在 launch 与 `config/mid360s.yaml`：`point_filter_num=3`、`max_iteration=3`、
`filter_size_surf/map=0.5`、`cube_side_length=1000`、`runtime_pos_log_enable=0`；
话题 `/livox/lidar`、`/livox/imu`；`blind: 0.5`；外参 `extrinsic_T=[-0.011,-0.02329,0.04412]`、
`extrinsic_R=单位阵`；`scan_bodyframe_pub_en: true`。

### 4.3 `rescue_control/dual_usb_cam.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `cameraN_device` | `/dev/video0`、`/dev/video2` | 设备号会随上电顺序变化 |
| `cameraN_width/height` | 1280×720 | |
| `cameraN_framerate` | 60 | 声明值；2026-12-03 两次实测 56–63 Hz（曝光/像素格式不同会明显降低） |
| `cameraN_pixel_format` | `mjpeg` | 双路 720p 只能走 mjpeg |
| `cameraN_focus_auto` / `cameraN_exposure_auto` | `-1` | `-1` 表示不改驱动 |
| `cameraN_info_url` | 空 | 留空不加载标定 |
| `respawn` | `false` | `usb_cam` 采集超时会 `exit()`，需要自恢复时传 `true` |

### 4.4 `rescue_control/yolo11_detector.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `model_path` | `/opt/models/best_rk3588_i8.rknn` | 必填，模型不入库 |
| `conf_threshold` | `0.8` | 感知侧 `min_confidence` 为 0.5，两级阈值独立 |
| `nms_threshold` | `0.45` | |
| `camera2_enabled` | `true` | 只想跑一路时传 `false` |
| `cameraN_publish_debug_image` | `false` | 调试框图标定用 |

### 4.5 `block_localizer/perception.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `config` | `$(find block_localizer)/config/perception.yaml` | 唯一需要关心的配置 |

`perception.yaml` 关键项：输入 `det_topic=/camera1/detections`、`odom_topic=/Odometry`；
输出三个话题名可覆盖；`odom_yaw_offset_deg: -45.0`（地图 `+x` 对齐光轴）；
`camera_yaw_deg: 45.5`、`camera_pitch_deg: 10.53`、`camera_height_m: 0.15`；
`max_odom_age_s: 0.25`；`min_confidence: 0.5`；`target_class_ids: [0,1,2,3]`。

改配置的正规方式（不改板卡文件）：把自己的一份 yaml 传到板卡任意目录，然后

```bash
roslaunch block_localizer perception.launch config:=/home/cat/my_perception.yaml
```

### 4.6 `block_localizer/viz.launch`

| 参数 | 默认 | 说明 |
|---|---|---|
| `config` | `perception.yaml` | **必须与感知节点同一份**，否则外参/旋转各自为政 |
| `cameras_file` | `viz_cameras.yaml` | camera2 标为未标定，只画框 |
| `http_port` | `8080` | |
| `map_span_m` | `3.0` | 俯视图范围 |
| `viz_fps` | `12` | |
| `world_view` / `world_span_m` / `world_height` | `true` / `6.0` / `300` | 全局地图面板 |
| `odom_yaw_offset_deg` | `-45.0` | 必须与 `perception.yaml` 一致 |
| `det_msg_type`（写死） | `rescue_control/Detection2DArray` | 依赖本仓库消息 |
| `odom_topic` / `blocks_topic`（写死） | `/Odometry` / `/block_perception/blocks_global` | |

---

## 五、跨机访问与环境变量（最容易踩的坑）

`env.sh` 把 `ROS_MASTER_URI` 和 `ROS_IP` 都固定成 `127.0.0.1`：

- 板卡本机自洽没问题；
- **别的机器订阅不到这些节点**——它们只向 `127.0.0.1` 的 master 注册、并对外宣告
  `127.0.0.1` 作为回连地址；
- 网页可视化不受影响，因为它监听 `0.0.0.0:8080`。

要跨机用（笔记本订阅 `/block_perception/blocks_global`）：

```bash
# 板卡：source env.sh 之后再覆盖
source /home/cat/ROS/env.sh
export ROS_IP=10.178.197.112          # 换成板卡当前 wlan IP（hostname -I 查）
```

```bash
# 主机
export ROS_MASTER_URI=http://10.178.197.112:11311
export ROS_IP=<主机在该网段的 IP>
source /opt/ros/noetic/setup.bash
rostopic list | grep block_perception
```

注意 `~/.bashrc` 里 `ROS_IP` 优先取 `eth0`（即 `192.168.1.50`，雷达网段），而主机不在那个网段——
新终端里手工启动时要么显式 `export ROS_IP=<wlan IP>`，要么 `source env.sh` 后再覆盖。

> 2026-12-03 实测（主机为 WSL）：板卡按上述方式启动后，主机能 `rostopic list`、`rosnode info`
> 并看到节点宣告 `10.178.197.112`，但板卡**回连主机地址不通**（`ping` 主机全丢），
> 订阅拿不到数据。跨机收流要求主机有板卡可达的地址（WSL 需端口映射/镜像网络，或关闭 Windows 防火墙）。

---

## 六、就绪判据汇总

| 话题 | 期望频率 | 来源 |
|---|---|---|
| `/livox/lidar` | 10.0 Hz | 雷达驱动 |
| `/livox/imu` | 200 Hz | 雷达驱动 |
| `/Odometry` | 10.0 Hz | FAST-LIO |
| `/camera1/image_raw` | 实测 56–63 Hz（声明 60；端侧曾有 16.6 Hz 记录） | 双相机节点 |
| `/camera1/detections` | 约 37.6 Hz | YOLO11 节点 |
| `/block_perception/odom_aligned` | 10 Hz | 感知节点 |
| `/block_perception/blocks_camera` | 约 38 Hz | 感知节点 |
| `/block_perception/blocks_global` | 约 38 Hz | 感知节点 |

节点名单（全栈）：`/livox_lidar_publisher2`、`/laserMapping`、`/dual_usb_cam`、
`/yolo11_detector`、`/block_perception`，可选 `/block_viz`。

> 以上按 §3.2 顺序于 2026-12-03 在板卡上实跑核对：五级全部达到判据；§3.3 的 `mid360s_all.launch`
> 与 §3.2⑥ 的可视化（8080 监听、HTTP 200）同样实测通过。频率随负载波动。

---

## 七、常见坑

1. **已有 master**：板卡上若正跑着串口桥（`serial_bridge`），master 已在 `11311`。
   直接 `roslaunch` 会挂上去，没问题；但 `perception stop` / `rosnode kill -a` 会把它一起杀掉。
2. **端口 56100 冲突**：雷达驱动只能起一份。`mid360s_all.launch` 与单独起驱动不可并存。
3. **雷达没数据**：先查 `ip addr show eth0` 是否 `192.168.1.50`，再查 `192.168.1.196` 是否通。
4. **相机设备号漂移**：默认 `/dev/video0`、`/dev/video2`；接了两台以上设备时用
   `camera1_device:=/dev/videoX` 覆盖。一台 UVC 相机通常占两个节点（采集 + metadata）。
5. **`odom_yaw_offset_deg` 必须一致**：`perception.yaml` 与 `viz.launch` 都是 `-45.0`；
   只改一边会导致网页里机器人画歪。
6. **`blocks_global` 没有 id**：每帧独立解算，跨帧关联要下游自己做。
7. **`stack.sh` 不是感知栈**：见 §2.5。
8. **板卡时钟**：调研时 `date` 正常（2026-12-03）。若发现时间跳变，跨机对比时间戳前先核对。

---

## 八、脚本 → launch 命令对照表

| `start_system.sh` 行为 | 原始命令 |
|---|---|
| 1/4 `start_bg lidar …` | `roslaunch livox_ros_driver2 msg_MID360s.launch` |
| 1/4 `start_bg lio … rviz:=false` | `roslaunch fast_lio mapping_mid360s.launch rviz:=false` |
| 2/4 `start_bg cam …` | `roslaunch rescue_control dual_usb_cam.launch` |
| 3/4 `start_bg det …` | `roslaunch rescue_control yolo11_detector.launch` |
| 4/4 `start_bg perception …` | `roslaunch block_localizer perception.launch` |
| `--viz` 分支 | `roslaunch block_localizer viz.launch` |
| `wait_rate <t>` | `timeout 6 rostopic hz <t>` |
| `stop` | `rosnode kill -a`（再按 `/tmp/stack_*.pid` 收尾） |
| `status` | `rosnode list` + `rostopic hz` + `ss -ltn | grep 8080` |
| 日志 `/tmp/stack_<x>.log` | 各自终端的 `output="screen"` |

---

## 九、调研边界说明

- 未修改板卡上任何脚本、launch、配置或源码；未启停任何节点。
- §3.4 的合并 launch 仅作为**本方仓库**可选文件给出，是否落地由本方决定。
- 脚本里的 `sleep` 秒数与等待上限属于板卡侧实现细节，仅供理解，不作为接口承诺。
