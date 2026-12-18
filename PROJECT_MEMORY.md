# rescue_robot 工程记忆（迁移版）

> 来源：Claude Code / Claude Desktop Code 模式在 WSL2 中的项目记忆目录
> `~/.claude/projects/-home-feng-ROS-rescue-robot/memory/`（21 个文件）+ 项目文档 + git 历史。
> 迁移日期：2026-12-13。本仓库通过本文件保留迁移摘要，`memory_original/` 和 `memory_index.json` 未随仓库迁入。
> 用途：为接手工程的 Codex 或 Claude 会话提供历史背景。当前协作规则见 [AGENTS.md](AGENTS.md)，构建入口见 [README.md](README.md)。

---

## 一、项目定位

工训赛（工程训练综合能力竞赛）智能救援机器人。ROS Noetic 工作空间 `/home/feng/ROS/rescue_robot`，catkin tools 管理。
两个包：`rescue_sim`（Gazebo 仿真 + 裁判系统 + 纯 Python 单测）、`rescue_control`（实机控制：相机、NPU 检测、串口桥、行为树决策）。
开发在 WSL2（x86），部署在野火 LubanCat-4（RK3588 aarch64）。

用户角色：项目负责人，具备 ROS 基础（工作空间、catkin），要求使用 ROS/catkin 术语直接沟通、无需从零解释。

---

## 二、协作规则（含全部 feedback 类记忆）

### 2.1 指导模式（feedback-guidance-mode，2026-10-25）
默认先说明"这一步做什么、为什么做、产物与验收判据"，由用户决定是否动手。**没有明确命令不直接编辑/创建文件**；只读排查也先说明目的。
起因：曾在未征询的情况下改文档并创建 URDF，用户要求改为辅导式协作。

### 2.2 边界不清先沟通（feedback-clarify-boundaries，2026-12-03，全项目适用）
范围、改动权限、验收标准不清，或接口字段、依赖、运行环境信息不全时，**必须**先与用户确认，不要靠猜或默认值推进。
项目涉及跨人协作（雷达侧代码在板卡、禁止改动；感知/决策/固件分属不同接口），边界误判代价高。

### 2.3 板卡不跑节点（no-node-runs-on-board，2026-12-03）
绝不在板卡上执行 `roslaunch` / `rosrun` / `rostopic` / `python3 脚本` / `catkin test` 等会驱动执行逻辑的命令——板卡上电后电机可能直接动作。用户原话："我的板卡上电可能直接就自己窜出去了，所有板卡侧节点侧测试运行我手动完成并转述给你"。
允许：`scp`/`ssh` 同步、`catkin build`、`ls`/`cat`/`grep`/`apt`/`find`。主机 PTY 回环测试不受限。

### 2.4 板卡 launch 为唯一基准（board-launch-authoritative，2026-12-05）
板卡上的 launch/yaml/参数是唯一基准，禁止覆盖、删除、回退其中任何参数。每次改配置前先把板卡文件同步到主机**覆盖主机版本**，在板卡值基础上只做新增；同步回板卡前必须再次拉取并逐行比对，现有参数值必须完全一致，只允许新增行，发现差异立即停止并与用户确认。
板卡当前实调值（节选）：`decision.launch` 的 `cruise_speed=0.7`、`servo_max_wz=0.5`、`backoff_speed=0.5`、`target_min_conf=0.7`、`approach_speed=0.5`、`approach_gain=2.2`、`approach_standoff=0.2`、`approach_align_tol_deg=3.0`、`approach_timeout=10.0`、`fine_vx_max/vy_max/wz_max=0.3`、`fine_min_confidence=0.3`；`near_align.launch` 的 `v_center=0.77`、`u_tol=0.2`、`v_tol=0.04`。

### 2.5 推送需明确授权（push-only-on-request，2026-11-28）
只有用户**当次**明确要求才 `git push`（含 `git push origin first_demo:feng/deploy` 这类快进）。`commit` 同理需明确指示。此前"推送这些工作到远程"的授权只覆盖那一次，后续顺手推送属越权。

### 2.6 单包偏好（feedback-single-package，2026-10-22）
仿真相关实现（裁判、环境控制、rqt 面板、消息/服务、配置、测试）全部放在 `src/rescue_sim`，不拆多个 catkin 包。初版方案拆 `rescue_sim` + `rescue_referee` 被驳回。只有用户明确要求才新建包。

### 2.7 行为树开发边界（feedback-bt-dev-boundaries，2026-12-03）
正式比赛代码四条：① 先设计、重架构解耦，出现根本性新需求回架构层重设计；② 节点内多打日志便于调试；③ 用户按题目要求一步步拆节点，调好一个再推进；④ 每个节点尽量可单独测试（独立 XML / 参数开关 / 测试入口）。

---

## 三、环境与部署事实

### 3.1 开发机（WSL2）
- WSL 发行版 `Ubuntu-20.04`，虚拟磁盘 `D:\WSL\Ubuntu-20.04`，用户 `feng`，家目录 `/home/feng`（Windows 侧 `\\wsl.localhost\Ubuntu-20.04\home\feng`）。
- ROS Noetic（`/opt/ros/noetic`），catkin tools，`/home/feng/ROS/rescue_robot` 为工作空间。
- BehaviorTree.CPP 4.11.0：源码 `~/opt/btcpp-src`、构建 `~/opt/btcpp-build`、安装 `~/opt/btcpp-4.11`（Release、共享库、GROOT、SQLite 日志、vendored cppzmq）。
- `usb_cam` 已从 0.3.6 升至 **0.3.7**（aliyun 源只到 0.3.6，`/etc/apt/sources.list.d/ros-latest.list` 已换 ustc 源）；两端统一 0.3.7 为基准。
- 无 CJK 字体，界面用英文。

### 3.2 端侧板卡 LubanCat-4 V1（2026-11-27 勘察定稿）
**硬件**：hostname `lubancat`，RK3588，8×Cortex-A55 @2.3 GHz，7.7 GiB RAM，**无 swap**；eMMC `/dev/mmcblk0p3` 58 G（可用 48 G），`/boot` 120 M；NPU 驱动 RKNPU **v0.9.8**、**3 个 core**，无 `/dev/rknpu`，状态读 `/sys/kernel/debug/rknpu/{version,load}`（需 sudo）；GPU Mali card0/card1 + renderD128/129，X11 `:0` 有 GNOME；网络**只有 wlan0**（rtl8188ee）。

**软件**：Ubuntu 20.04.6 LTS / kernel 5.10.160 / glibc 2.31；ROS Noetic **desktop-full**（234 个包，含 gazebo_ros、rviz、rqt、image_pipeline、cv_bridge、camera_calibration、image_transport_plugins）；运行时 `librknnrt.so` **1.6.0**、`rknn_server` **1.6.0**；Python 3.8.10（无 venv），numpy 1.17.4、cv2 4.2.0（GStreamer 1.16.2）、Pillow 7.0.0、pyserial 3.5、PyYAML 5.3.1、Adafruit Blinka；gcc 9.4.0、cmake 3.16.3、catkin_tools、git 2.25.1（2026-11-27 补装）。
**缺口**：无 `ros-noetic-usb-cam`（已于 11-27 补装 0.3.7）、无 `rknn-toolkit-lite2`（Python 侧只能走 C API）。
**外设**：无 MIPI 相机、无 `/dev/ttyUSB*` 或 `ttyACM*`（MCU 未接）；GPIO gpiochip0-5；i2c-0/1/7/9/10；用户 `cat` 在 `video`、`dialout` 组；空闲 26.8 °C。
**实测 USB 相机**：Realtek `0bda:5844`，`/dev/video0`（采集）+ `/dev/video1`（metadata），MJPG/YUYV，声明 1280×720@30，实测约 **16.5 fps**（节点发布 16.6 Hz）。插相机瞬间板卡重启过一次（疑似 USB 浪涌），实机建议带供电 HUB。

**部署记录**：早期在 `feng/deploy` 上完成 `catkin init`、`catkin config --extend /opt/ros/noetic` 和全工作空间构建。当前板端使用 `codex/board-colleague-next`。单摄部署的 YOLO 模型为 `/opt/models/modelv2.rknn`，阈值为 `0.55`，以板端 `yolo11_detector.launch` 实际值为准。

**SSH 接入**：`cat@10.92.127.112`（wlan0 DHCP，**会变**；历史值 10.137.15.112、10.178.197.112 已失效）。用户 `cat` sudo 免密，主机 ed25519 公钥（注释 `feng@wsl-claude`）已加入 `authorized_keys`。`eth0 = 192.168.1.50` 为雷达专用网段（MID-360S `192.168.1.196`）。
**坑**：非交互 SSH 下 `.bashrc` 开头 `case $- in *i*) ;; *) return;; esac` 直接返回，ROS 环境不加载 → 必须 `ssh cat@<ip> 'source /opt/ros/noetic/setup.bash && <cmd>'`。
另有 `~/misc/start_tcp_adb.sh` 起 adbd 放行 TCP 5555。

### 3.3 Git / 分支 / 远程
- 远程 `origin` = `https://github.com/ChenDaoR/rescue_robot.git`；另有 `board` = `boardssh://cat@10.92.127.112/home/cat/ROS/rescue_robot`（板卡直连）。
- 分支历史：`first_demo`（主机主线）→ `feng/deploy`（板卡适配，ea2b957 起）→ `btcpp-integration`（行为树，2026-12-03 合并 feng/deploy）→ 当前主机检出 **`board-colleague-20261213`**（同伴决策层重构 + 流程二调参快照，2026-12-13）。
- 主机推 GitHub HTTPS 直连不稳（GnuTLS 错误），**必须带代理** `git -c http.proxy=http://127.0.0.1:7897 push origin <branch>`。
- 板卡到 `github.com:443` 被封，走 `ssh.github.com:443` + 专属 ed25519 部署密钥（`~/.ssh/github_deploy`，注释 `lubancat-deploy-key`，Deploy key 带 write）。
- 2026-12-13 迁移前的工作区曾出现 10 个脚本的 CRLF/LF 行尾差异，以及 Claude 本机设置和 Windows 下载标记。初始化盘点时，Git 中只显示待纳入的 `AGENTS.md` 和 `PROJECT_MEMORY.md`，未显示脚本改动。

---

## 四、代码结构与接口

### 4.1 `src/rescue_sim`
目录：`worlds/ models/ urdf/ meshes/ launch/ scripts/ msg/ srv/ config/ src/ test/`。
launch：`demo.launch`（完整仿真 + rqt 裁判）、`arena.launch`（世界+目标+机器人+裁判，`gui:=false` 无头）、`rescue_world.launch`（仅静态赛场）、`robot_motion.launch`（仅运动学 demo）、`referee.launch`、`rqt.launch`。
scripts：`referee_node`、`env_controller`、`spawn_robot`、`referee_report`。
test：`test_scene_manager` / `test_scoring` / `test_state_machine` / `test_debounce` / `test_geometry` / `manual_integration_scene_control`（纯 Python，不需 Gazebo）。
要点：裁判系统含事件驱动的计分状态机、环境动态控制、rqt 面板；面板文本必须英文。

### 4.2 `src/rescue_control`（C++ 主体）
**职责边界**：仅上位机控制逻辑（比赛任务、运动指令、机构控制），以契约 A（`doc/rescue/firmware_interface_contract.md`）为界；串口固件桥按契约 B 由下位机实现。仿真不在本包，仿真侧按本包设计做真值适配器。

节点：
| 节点 | 作用 | 关键点 |
|---|---|---|
| `dual_usb_cam_node` | 实机单摄采集 | 只启用 `camera1`，节点沿用历史名称。使用 `usb_cam` 0.3.7 的 V4L2 和 FFmpeg 采集，发布 `image_raw` 与 `camera_info`。采集超时可能终止进程。 |
| `yolo11_detector` | RKNN YOLO11 单摄检测 | 订阅 `/camera1/image_raw`，发布 `/camera1/detections` 与可选 `/camera1/debug_image`。远端定位、近距校准与框口判定共用检测结果。4 类为 material、danger、core、casualty。主机缺少 `librknnrt` 或 `librga` 时 CMake 自动跳过。 |
| `serial_bridge_node` | 上下位机串口桥 | 实现见 `include/rescue_control/host_protocol.h`（帧格式、校验和、流式重同步）；921600 8N1；`/dev/ttyS0` |
| `decision_node` | 行为树决策 | 外层使能 + 树外看门狗；参数经根黑板注入 XML，改值只改 launch |
| `bt_smoke_test` | 冒烟测试 | — |

话题（下行 6 / 上行 7）与安全不变量见 `AGENTS.md` §6；完整表在 `src/rescue_control/README.md`。
坐标：`+x` 前、`+y` 左、逆时针为正，与 `/block_perception/odom_aligned` 同向（该系 `+x` = 相机光轴；车体雷达正前在该系约 −45.5°，与 `/Odometry` 的 `body` 系不同）。
`cmd_pose` 场地系：`vx_w/vy_w` 限幅 ±1.3 m/s、`yaw` rad→0.1°（0~3600）、`wz` 限幅 ±13 rad/s；下位机做 body 变换并等比缩放到 `|v_xy| ≤ 130 − 10·|wz|`（cm/s）保证自转优先。

客户端脚本：
- `near_align_node.py`：近距校准，发布 `FineAlignFeedback`（`valid`/`ready_to_enclose`/`target_in_frame`/`vx,vy,wz`/`err_u,err_v`/`confidence`/`state`）；归一化图像误差 → 车体系速度的 2×2 增益矩阵（默认只对角项）；`near_min_v` 默认 0.52 筛图像下部候选。
- `frame_gate_node.py`：框口数量判定，按 110° 常态判断（新框四角待复核），用框口多边形 + 完整 bbox 判断框内目标数，发布 `FrameGateFeedback`（`suitable`/`separable`/`inside_target_count`/微调方向）。
- `decision_sim.py`：约 19 s 的实车链路演示序列（直行→左转→斜向→横移→停发验超时→两次 `cmd_vel_time`→舵机扫描→边走边转→停车）。
- `virtual_mcu.py`：PTY 虚拟下位机，回 `PONG`/`ACK`/`MOVE_DONE`，`CMD_POSE` 300 ms 无新帧回 `EVENT(3)`。
- `field_motion_test.py` 与 `serial_test.py`：实地单动作/串口测试（前者顶部常量为准）。

### 4.3 行为树（BT.CPP 4.11 / C++17）
`bt/main.xml` 结构：
```
ReactiveSequence[VehicleOnline, HostControlActive, NotEmergedStop, FieldStatusKnown]
└── Sequence
    ├── SubTree Departure            (流程零 越障出发)
    ├── SubTree ChargeCenter         (流程一 冲中心区 + 视觉伺服 + 近端横移 + 打散)
    ├── SubTree FirstCaptureBlocks   (首轮：套取 + 运输)
    └── KeepRunningUntilFailure[ RetryUnlessHardFail[ SubTree CaptureAndTransport ] ]
                                     (CaptureAndTransport = CaptureBlocks 流程二 → TransportSafeZone 流程三)
```
流程文件：`flows/departure.xml`、`charge_center.xml`、`capture_blocks.xml`、`transport_safe_zone.xml`、`first_capture_blocks.xml`、`scatter_slam.xml`、`lift_frame.xml`（机构自检）、`first_capture_blocks.xml`；测试树 `bt/search_test.xml`、`bt/capture_search_test.xml`、`bt/simple_motion_test.xml`。
BT 节点（22 个，`include|src/rescue_control/bt_nodes/`）：`approach_block`、`back_off`、`capture_search`、`departure`、`fine_align`、`frame_gate_guard`、`gate_conditions`、`guards`、`log`、`motion`、`offset_capture`、`post_enclose_turn`、`retry_unless_hard_fail`、`scatter_action`、`search_for_target`、`select_target`、`servo`、`servo_set`、`target_source_is`、`transport_safe_zone`。
`decision/field_layout.*`（场地几何、出生点、安全区分区）与 `decision/world_model.*`（全局状态融合）是任务树的支撑层。

关键语义：
- 每 tick 取最新 `blocks_camera`，在有效距离带内按置信度加权求整堆质心，把方位（相机系）加 `servo_yaw_offset_deg` 转车体系，`wz = clamp(gain·θ, ±max_wz)`；方位 > 约 60° 原地转，否则保持巡航。检测超时退化为直行。停车只看里程计直线位移。
- 里程计 `odom_aligned` 必需：启动后 5 s 内未出现或运行中断 > `odom_timeout` → 补零速 + 流程失败（进 `Idle`），不盲走。
- 流程二宏观：110° 常态 → 后退到观测位（兼扫描）→ 选目标锁定（`lock_gate`/`lock_timeout`）→ 粗靠近（`approach_*`）→ 框口判定与自适应搜索（微调/前推打散/后退重找）→ 近距校准 → 确认单块 → 145° 落下框住。
- 流程三：145° 推离块堆 → 145° 带块运输 → 对位安全区入口正前方 → 135° 前推 → 后退交接回流程二。
- 流程零：低速直行 + 航向闭环，大偏差（`departure_stop_threshold_deg` 8°）停车原地转正再走，过减速带后交流程一；`departure_distance=0.7` 从 `charge_distance` 中扣除。

机构（2 号舵机，`servo_id=2`）：初始化、抬起与搜索 110°，打散、套取和运输 145°，释放前推 135°，安全范围 110°～150°。规则 §4 禁止抓取、禁止把目标放车上 → 语义为贴地推/围。"夹持但贴地推行"是否算抓取尚未向赛事方确认（契约 T-18）。

### 4.4 文档地图
- 现行文档（2026-12-14 起）：`doc/rescue/bt_manual_test.md` 为唯一现行实机操作手册；`doc/rescue/` 另保留 `rules.md`、`firmware_interface_contract.md` 与 `images/`。
- 归档文档：2026-12-14 起以下说明文档移入 `doc/archive/rescue/` 保留历史内容，不再作为操作依据：`frame_servo.md`、`frame_gate_manual.md`、`flow3_transport_manual.md`、`deployment_guide.md`、`manual_test_guide.md`、`sim_task_list.md`、`urdf_adaptation_guide.md`、`referee_system_design.md`、`referee_operator_guide.md`、`test_records/`。
- `doc/commu/上位机协议.md` / `上位机协议_v2.md`（v2 为现行，28 KB）。
- `doc/lidar/`：`HANDOVER.md`（权威接口）、`OPERATION.md`、`README.md`（设计）、`README_VIZ.md`、`INTERFACE_EXTRACTION.md`（本方提取稿）。
- `doc/btcpp/` 01–07 知识库 + `doc/BTCPP-4.11-文档离线版/` 官方英文原文（33 篇 + 单文件合并版）。
- `doc/yolo/`：YOLO11 样例（C++/Python）、`HANDOFF_ROS_DEPLOYMENT.md`、`REPORT_CPP_ANALYSIS_AND_ROS_PLAN.md`、RKNN 2.5.0 SDK PDF、`best_rk3588_i8.rknn`。
- `doc/demand.pdf`（赛题原文）。

---

## 五、技术决策记录（为什么这么做）

1. **行为树替代时序脚本**：`decision_sim.py` 式硬编码脚本难维护、无法在线可视化；BT 可把"安全条件监控"与"任务流程"分离，Groot2 可在线看树。
2. **BT.CPP 4.11 的三个硬约束**：Noetic rosdep 只有 `behaviortree_cpp_v3` 3.8.6（不可用）→ 源码编译；官方只有 ROS2 封装 → ROS1 叶子节点自写；`rescue_control` 原为 C++14 → 新增决策目标必须 `CXX_STANDARD 17`。3.x 教程（`NodeConfiguration`、`tickRoot()`、`SetBlackboard`）不能照抄。
3. **单包 `rescue_sim`**：仿真/裁判/面板强耦合，拆包增加跨包依赖成本；用户明确要求。
4. **串口桥直通不换轴**：下位机固件已改为与 `odom_aligned` 同向，桥只换单位，避免双重变换成为排错黑洞。
5. **检测阈值/类别/路径全部参数化**：RKNN 样例改为 4 类、阈值可调、去每帧打印、CPU letterbox，便于现场调参而不重编译。
6. **速度参数化 + 角落局部坐标**：一场比赛以 launch 中的基准速度为全程准绳，避免逐动作调参；四角流程相似，先在一个角调通，其余用坐标变换推广，变换独立成层与任务树解耦。
7. **近距校准独立成节点**：算法可替换（改 Python 节点或另发同消息），决策树与 `decision_node` 不用动。

---

## 六、踩过的坑（按代价排序）

1. **WSL 下 `ros::package::getPath()` 段错误**：崩溃在 roslib 内部堆上、无回溯，同一进程 `NodeHandle`、订阅、BT 工厂与建树均正常；`rosrun`/launch 找包正常（rospack 可用）。2026-12-02 在 `decision_node` 复现两次。→ 用 launch `$(find pkg)/...` 或 `rosparam` 显式传参。
2. **WSL2 时钟回跳**：`CLOCK_REALTIME` 实测 −520 ms，60 s 内一次量级；`virtual_mcu.py` 用 `time.time()` 算 uptime 会让桥打印 `uptime went backwards, vehicle rebooted`。是测试环境问题，别改桥；彻底解决用 `time.monotonic()`。
3. **`usb_cam` 版本锁死**：0.3.6 下节点编译不过（`start()` 签名不同）；aliyun 源无 0.3.7 → 换 ustc 源，两端统一 0.3.7。
4. **无 CJK 字体**：`fc-list :lang=zh` 空 → Qt/rqt 中文变方块，界面字符串改英文。
5. **相机带宽**：720p YUYV 单路约 30 MB/s，两路超 USB 2.0 单控制器能力 → 只能 MJPG；`No accelerated colorspace conversion` 与 `compressedDepth` 告警属已知噪音。
6. **板卡网络双轨**：wlan0 DHCP 会变（10.137→10.178→10.92 段），`eth0` 专供雷达；连不上先 `ip neigh`/扫段。
7. **板卡 GitHub 封锁**：`github.com:443` TCP 超时，走 `ssh.github.com:443`；用户给的 PAT 无仓库权限且 HTTPS 不通，已从板卡删除。
8. **非交互 SSH 丢 ROS 环境**：`.bashrc` 非交互提前 return → 远程命令必须显式 `source`。
9. **`$(find ...)` 写进命令行**：bash 当作命令替换执行得空串 → 命令行用 `$(rospack find ...)`。
10. **板卡 `catkin build` 依赖 BT 安装**：`~/opt/btcpp-4.11` 未装时决策目标编译失败。
11. 新框标定与独立测试见 `doc/archive/rescue/frame_servo.md`。
12. **板卡插相机重启**：`0bda:5844` 插入瞬间 uptime 归零，疑似供电浪涌 → 用带供电 HUB。

---

## 七、进度与待办（截至 2026-12-13）

**当前实机阶段**：项目负责人已完成 `camera1` 单摄链路实车调试与测试。下一步直接做行为树适配调试，按 [手调手册](doc/rescue/bt_manual_test.md) 分别验证流程一视觉接管、流程二远近分支与套取、流程三运输和对中。当前单摄帧率、延迟等测量值未提供。

**已完成并验证**
- 仿真：赛场世界、目标物、减速带、裁判状态机与 rqt 面板、单元测试（2026-09-27 首版，2026-10-22 迭代）。
- 全向底盘 CAD 适配与 URDF、场地文档（2026-10-28）。
- 历史验证：相机采集节点在板卡 `usb_cam` 0.3.7 上编译通过。旧 YOLO 模型在验证图 `IMG_20261105_192700.jpg` 检出 4 框，类别与坐标与交付方评估一致。旧双路测试曾记录并行各 1 Hz、CPU 约 28%。
- 串口桥：协议 §10 的 12 条字节串逐条比对 + 主机/板卡双端 PTY 端到端 + 半帧/坏帧头/SUM 错/LEN 超限重同步验证。
- 行为树：流程零/一/二 + 流程三运输 + 自适应套取搜索；板卡 `catkin build rescue_control` 全目标通过（`decision_node`、`bt_smoke_test`、`serial_bridge_node` 等）。

**未验证 / 待办**
1. 当前单摄条件下的行为树实车调参与逐流程验收。
2. 联调时如遇视觉接管或对中偏差，核对 `servo_yaw_offset_deg`、近距锚点和 `post_enclose_min_v`。板端框口四角已配置且 `frame_calibrated=true`，以实际判定结果决定是否复核。
3. MCU 实车串口链路的独立验收结果待记录。重新部署时核对相机采集设备路径。
4. `rknn-toolkit-lite2` 未安装。历史模型转换使用 `rknn-toolkit2` 1.6.0，与板端 `librknnrt` 1.6.0 对齐。

---

## 八、术语与缩写

| 词 | 含义 |
|---|---|
| 流程零 / 一 / 二 / 三 | 越障出发 / 冲中心区撞散 / 套取物块 / 运输到安全区 |
| `odom_aligned` | 雷达侧发布的场地对齐里程计系，`+x` = 相机光轴 |
| `blocks_camera` | 雷达侧发布的相机系物块检测 |
| 框口 | 机构前方用于围住物块的方框（110° 常态角） |
| 打散 / slam | 用框撞击或抬落把贴死的物块推开，使其可被单独套取 |
| 契约 A / B | 上位机–仿真共用接口契约 / 上位机–固件串口契约 |
| `btcpp` | BehaviorTree.CPP 4.11（`~/opt/btcpp-4.11`） |
