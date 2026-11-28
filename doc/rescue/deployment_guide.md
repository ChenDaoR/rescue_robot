# rescue_control 部署指南（本地调试 → 端侧上位机）

> 状态：维护中 ｜ 维护人：控制侧 ｜ 更新日期：2026-11-28
> 适用包：`src/rescue_control`
> 相关文档：`doc/rescue/firmware_interface_contract.md`（话题/TF 约定）、`doc/rescue/urdf_adaptation_guide.md`（相机外参）
>
> **维护约定**：`rescue_control` 每次改动只要涉及"本地能跑、实机需要改配置/换依赖"的差异，就同步更新本文档的对应章节与变更记录。

## 1. 部署边界

| 环境 | 用途 | 已知情况 |
|---|---|---|
| 主机（本地） | 开发、编译、用临时相机调试 | WSL2 + Ubuntu 20.04 + ROS Noetic；USB 相机经 usbipd 直通 |
| 端侧上位电脑（目标） | 实机运行 | **野火 LubanCat-4 V1**（RK3588 级 SoC，8 核 aarch64，7.7 GB 内存），Ubuntu 20.04.6 LTS + ROS Noetic desktop-full；已在端侧本地 `catkin build` 通过（2026-11-27） |

- 不交叉编译：在目标机上 `catkin build`。端侧为 aarch64 + Ubuntu 20.04，与主机同发行版，依赖来源一致（见 §2）。
- 本工作空间 `extends` 为空，只依赖 `/opt/ros/noetic`；端侧执行 `catkin config --extend /opt/ros/noetic` 即可，不需要额外工作空间（曾 extend 过 `/home/feng/ROS/INSTALL/devel`，现已不再使用）。
- 端侧仓库位置 `~/ROS/rescue_robot`，部署分支 `feng/deploy`；git 访问方式见 §2.1。

## 2. 依赖与编译

本地（WSL）与端侧（LubanCat-4）均已验证，两端统一使用 **`usb_cam` 0.3.7**：

```bash
sudo apt install ros-noetic-usb-cam ros-noetic-image-transport-plugins ros-noetic-camera-calibration
```

> 源提醒：aliyun 的 ROS 镜像只同步到 0.3.6，需用 ustc 源（`mirrors.ustc.edu.cn/ros/ubuntu`）。主机已切换。

| 依赖 | 用途 | 部署注意 |
|---|---|---|
| `usb_cam` **0.3.7** | 相机采集实现 | **节点按 0.3.7 的 `UsbCam` 接口编写**：`start(dev, io, pf, cf, w, h, fps)`（比 0.3.6 多一个 `color_format`）+ `grab_image(Image*)`。0.3.6 下会因缺参数编译失败 |
| `camera_info_manager` | 标定文件加载、`set_camera_info` 服务 | 每路相机独立子命名空间 |
| `image_transport` + plugins | 原始/压缩图像传输 | 远程看图需要压缩插件 |
| `ffmpeg` / `v4l-utils` | MJPEG 解码、设备排查 | 0.3.7 依赖 FFmpeg 4（focal 自带）；Ubuntu 22.04（FFmpeg 5）可能无法编译 |
| `git` | 端侧拉取/推送代码 | 端侧系统未预装，需 `sudo apt install git` |

构建命令（主机与端侧相同）：

```bash
source /opt/ros/noetic/setup.bash
cd ~/ROS/rescue_robot
catkin init                      # 端侧首次
catkin config --extend /opt/ros/noetic
catkin build rescue_control --cmake-args -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

部署方式：端侧 `git clone` 后本地编译（当前采用）。`catkin config --install` 整体拷贝的方式需保证两端 ROS 版本一致，暂不推荐。

### 2.1 端侧 Git 访问

端侧到 `github.com:443` 的 TCP 连接被阻断（超时），但 `ssh.github.com:443` 可用。端侧已配置：

- 专属部署密钥 `~/.ssh/github_deploy`（ed25519，注释 `lubancat-deploy-key`）
- `~/.ssh/config` 把 `github.com` 指向 `ssh.github.com:443`
- 公钥以 **Deploy key（Allow write access）** 加在仓库上
- `origin` 为 `git@github.com:ChenDaoR/rescue_robot.git`

因此端侧 `git fetch/push` 正常，但 HTTPS 方式不可用，也不要把主机侧的 PAT 拷到端侧。

## 3. 设备号与权限

`/dev/videoX` 随插拔/上电顺序变化，两路相机可能互换。实机必须固定设备名。

- **一个 UVC 相机通常暴露两个 video 节点**（采集 + metadata）。端侧实测：`/dev/video0` 为采集、`/dev/video1` 为 metadata（在 metadata 节点上 `v4l2-ctl --list-formats` 无输出）。udev 规则会让两个节点都拿到符号链接，launch 中要填采集节点对应的那个。
- 端侧运行用户 `cat` 已在 `video` 组，无需额外授权。

1. 查看设备与稳定标识：

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
udevadm info --attribute-walk --name=/dev/video0
```

2. udev 规则模板（按序列号或 USB 端口路径固定符号链接）：

```
# /etc/udev/rules.d/99-rescue-cameras.rules
SUBSYSTEM=="video4linux", ATTRS{serial}=="<序列号1>", SYMLINK+="camera_left"
SUBSYSTEM=="video4linux", ATTRS{serial}=="<序列号2>", SYMLINK+="camera_right"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

3. 权限：运行用户需在 `video` 组（`sudo usermod -aG video $USER`，重新登录生效）。节点启动时会检查设备存在、是否为字符设备、是否可读写，失败会在日志中给出原因。

4. launch 中把 `camera*_device` 指向符号链接（如 `/dev/camera_left`），不要继续用 `/dev/videoX`。

### 3.1 下位机串口设备

`serial_bridge_node` 按 `~port` 打开与下位机相连的串口，协议参数固定 **921600 8N1、无流控**（见 [`doc/commu/上位机协议.md`](../commu/上位机协议.md)）。

实机走**板载 UART `/dev/ttyS0`**，与下位机 MCU 的串口直连（注意电平匹配），不需要 udev 规则：

- `launch/serial_bridge.launch` 的默认值即部署值：`port=/dev/ttyS0`、`baudrate=921600`、`vel_rate=50.0`、`cmd_vel_timeout=0.2`、`reconnect_interval=1.0`。50 Hz 重发 + 0.2 s 超时停车比仿真调参更灵敏，调试时勿随意放宽。
- 运行用户需在 `dialout` 组。板卡上 `cat` 用户当前**不在**该组，用 `sudo -E rosrun rescue_control serial_bridge_node ...` 启动（`-E` 保留 `ROS_*` 环境）。长期方案：`sudo usermod -aG dialout $USER` 后重新登录。
- 节点在串口打不开/断开时按 `reconnect_interval`（1.0 s）自动重试，插拔线或下位机复位后无需重启节点；日志里出现 `vehicle online` 说明 `PING`/`PONG` 判活通过。
- 若临时改用 USB 转串口（如台架联调），设备名会随插拔顺序变化为 `/dev/ttyUSB0` / `/dev/ttyACM0`，此时才需要 udev 固定：

```
# /etc/udev/rules.d/99-rescue-mcu.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="<VID>", ATTRS{idProduct}=="<PID>", ATTRS{serial}=="<序列号>", SYMLINK+="mcu", MODE="0666"
```

- 链路验证工具：
  - 无 MCU：`rosrun rescue_control virtual_mcu.py` 起 PTY 虚拟下位机（`manual_test_guide.md` 阶段 G-1）；
  - 接 MCU：`rosrun rescue_control decision_sim.py` 模拟决策层跑完整行为序列（阶段 G-2）。

## 4. 相机参数适配（实机）

本地的 BisonCam / GEMBIRD 只是调试用；端侧相机的支持范围需按实测确认：

```bash
v4l2-ctl -d /dev/camera_left --list-formats-ext   # 分辨率/帧率/像素格式
v4l2-ctl -d /dev/camera_left --list-ctrls         # 曝光/对焦等控制项
```

**端侧实测记录（2026-11-27，Realtek `0bda:5844` USB UVC 相机）**

- 像素格式：`MJPG` 与 `YUYV`；分辨率最高 1280×720，640×480 可用；描述符声明 30 fps
- **实际出图帧率只有约 16.1–16.6 fps**（绕开 ROS 用 `v4l2-ctl --stream-mmap` 实测，MJPG/YUYV 相同），节点发布的 `rostopic hz` 也是 16.6 Hz。这是相机本身的能力，不是软件瓶颈——后续感知/推理节拍按 ~16 fps 设计
- **部署取 `1280×720` + `mjpeg`**（`launch/dual_usb_cam.launch` 默认值）：720p YUYV 单路约 30 MB/s，两路超出 USB 2.0 单控制器能力，必须用 MJPG 压缩。MJPG 在 0.3.7 下走 FFmpeg 解码，每帧刷 `No accelerated colorspace conversion found from yuv422p to rgb24`，属已知现象，不影响出图与帧率
- 曝光/亮度可控项：`brightness`、`exposure_auto`、`exposure_absolute`、`gamma`；无对焦控制（定焦）
- 供电：插拔相机瞬间端侧**重启过一次**，疑似 USB 供电浪涌。实机建议使用带外部供电的 USB HUB，不要直接吃板子 USB 口的电

通用参数说明：

- `pixel_format`、`width`、`height`、`framerate` 只能填相机实际支持的值；`usb_cam` 设置失败时通常只警告，实际仍按驱动协商值出图。`framerate` 填 30 时相机仍只给 ~16.6 fps，`rostopic hz` 偏低属预期。
- `color_format`（0.3.7 新增）默认 `yuv422p`，与 usb_cam 自带节点默认值一致；相机不支持时一般无需改。
- `exposure_auto` / `focus_auto` 默认 `-1`（不改驱动默认）；实机若需要固定曝光/对焦，用 `v4l2-ctl` 确认可用值后再填入 launch。
- 带宽：YUYV 640×480 单路约 10 MB/s、1280×720 单路约 30 MB/s（按实测 16.6 fps 计），720p 两路 YUYV 超出 USB 2.0；部署用 MJPG 压缩，实际占用远低于 YUYV 估算值。若确实出现 `select timeout`，缓解顺序：降分辨率 → 降帧率 → 分插不同 USB 控制器。
- 启动策略：某一路启动失败时节点会记录错误并继续运行另一路；只有两路都不可用才退出（退出码 1）。运行中某一路掉线仍会触发 `usb_cam` 内部 `exit()`，见 §7。

## 5. 标定与 TF

- 每台相机分别标定，分辨率变化后必须重标：

```bash
rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.025 \
  image:=/camera_left/image_raw camera:=/camera_left
```

- 标定 YAML 建议放在 `/home/<user>/.ros/camera_info/<camera_name>.yaml` 或包内 `config/`，通过 `camera*_info_url` 传入（`file://` 或 `package://`）。
- `camera*_frame_id` 必须与实机 URDF/TF 中的相机 frame 一致；本节点只写 `header.frame_id`，不发布 TF，链路由 `robot_state_publisher` 提供。frame 不存在时 RViz/感知会报 TF 错误。
- 相机俯仰角可调，标定外参与安装角度绑定：调整俯仰后需要重新确认外参（内参不受影响）。

## 6. 运行时配置差异

| 项目 | 本地调试 | 实机部署 |
|---|---|---|
| `use_sim_time` | 仅仿真时为 `true` | **必须 `false`**，否则无 `/clock` 时时间戳为 0 |
| `ROS_MASTER_URI` | 多机调试时为 `http://<主机IP>:11311` | 单机部署用 `http://127.0.0.1:11311` |
| `ROS_IP` / `ROS_HOSTNAME` | 建议显式设置 | 建议显式设置，避免主机名解析到 IPv6 链路本地地址导致 "Unable to communicate with master" |
| 设备路径 | `/dev/video0` 等 | udev 固定符号链接 |
| 标定文件 | 可留空（只是 WARN） | 必须提供，否则感知使用默认内参 |
| 图像话题带宽 | 本地回环 | 远程查看用 `compressed`/`theora` 传输插件 |

建议为每台机器人单独维护一份部署 launch（放在 `launch/` 或机器人侧配置目录），只覆盖设备、分辨率、标定路径、frame_id，不修改公共 launch 的默认值。

## 7. 健壮性与守护

- `usb_cam` 在采集 `select` 超时（5 s）时直接 `exit(EXIT_FAILURE)`；由于采集在独立线程中，**一路掉线会终止整个进程**，另一路也会停止。这是上游行为，本节点无法拦截（0.3.6/0.3.7 行为一致，端侧掉线场景尚未实测）。
- 进程退出后的自动恢复手段：
  - `roslaunch rescue_control dual_usb_cam.launch respawn:=true`；
  - 或用 systemd 守护（示例）：

```ini
# /etc/systemd/system/rescue-cameras.service
# 将 User/路径/ROS_IP 替换为实机实际值；需要远程看图时 ROS_IP 改为机器人局域网地址。
[Unit]
Description=rescue_control dual USB cameras
After=network.target

[Service]
Type=simple
User=robot
Environment=ROS_MASTER_URI=http://127.0.0.1:11311
Environment=ROS_IP=127.0.0.1
ExecStart=/bin/bash -lc "source /opt/ros/noetic/setup.bash && source /home/robot/ROS/rescue_robot/devel/setup.bash && exec roslaunch rescue_control dual_usb_cam.launch"
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
```

- 启动失败日志已包含设备路径、errno 与处理建议，可直接用于现场排查。
- 若需要"单路掉线不影响另一路"，必须把两路拆成两个进程（两个 `usb_cam_node`），或在固件/驱动层解决；当前单进程双线程方案做不到进程级隔离。

## 8. 部署检查清单

- [ ] 目标机 ROS 版本为 Noetic，`usb_cam` 为 **0.3.7**（与节点接口一致）
- [ ] 端侧 `git fetch` 可用（部署密钥生效，见 §2.1）
- [ ] `catkin config --extend /opt/ros/noetic`，`catkin build rescue_control` 通过
- [ ] udev 规则生效，`/dev/camera_left`、`/dev/camera_right` 可读写
- [ ] 两路相机单独测试均能出图（`rosrun usb_cam usb_cam_node`）
- [ ] 画面亮度正常（端侧曾出现全黑帧，先排查镜头盖/环境光/曝光）
- [ ] 两路同时运行无 `select timeout`（部署配置为 1280×720 + MJPG）
- [ ] 每路相机已标定，`camera_info_url` 指向实机标定文件
- [ ] `frame_id` 与实机 URDF/TF 一致（`rosrun tf tf_echo base_link camera1_link`）
- [ ] `use_sim_time=false`，图像时间戳正常（`rostopic hz` 与 `rostopic echo --noarr` 检查 stamp）
- [ ] `ROS_IP`/`ROS_HOSTNAME` 按现场网络设置，`rqt_image_view` 可远程查看
- [ ] 守护进程/`respawn` 已启用，拔插相机后能自动恢复
- [ ] 下位机串口为 `/dev/ttyS0` 且可打开（运行用户在 `dialout` 组，或可 `sudo -E`）
- [ ] `serial_bridge_node` 日志出现 `vehicle online`，`rostopic echo /vehicle/uptime` 递增
- [ ] `decision_sim.py` 全序列跑通（速度/定时/舵机/超时补零速，见 `manual_test_guide.md` 阶段 G-2）
- [ ] 拔掉串口线 2 s 再插回，节点自动重连且重连后先发零速

## 9. 待确认（TBD）

| 编号 | 项目 | 需要的信息 | 影响 |
|---|---|---|---|
| D-01 | ~~端侧上位机型号与系统版本~~ | **已闭环（2026-11-27）**：LubanCat-4 V1 / Ubuntu 20.04.6 / ROS Noetic desktop-full | 已确定 |
| D-02 | 实机两路相机型号、序列号、支持格式 | 已实测一路（Realtek `0bda:5844`，MJPG/YUYV，实际 ~16.5 fps）；第二路待定 | launch 参数、带宽策略 |
| D-03 | 两路相机的 USB 拓扑（是否同控制器） | 当前单路经 HUB 接 USB 2.0 控制器；双路拓扑待定 | 是否需要 MJPG/降分辨率 |
| D-04 | 标定文件存放位置与命名 | 感知/控制侧 | `camera_info_url` |
| D-05 | 实机相机 frame 命名与俯仰角 | 机械/感知 | `frame_id`、外参 |
| D-06 | 是否需要远程图传（压缩插件） | 队伍分工 | 网络带宽预算 |
| D-07 | 下位机串口芯片型号（VID/PID/序列号） | 需接上 MCU 后实测 `udevadm info` | udev 规则、固定设备名 |

## 10. 变更记录

| 版本 | 日期 | 变更 | 维护人 |
|---|---|---|---|
| 0.4 | 2026-11-28 | 落实部署参数：串口改板载 `/dev/ttyS0`（50 Hz 重发 / 0.2 s 超时 / 1.0 s 重连）；相机默认 1280×720 + MJPG；检查清单改用 `decision_sim.py` | 控制侧 |
| 0.3 | 2026-11-28 | 新增 §3.1 下位机串口设备（udev 固定、`dialout` 权限、自动重连）；检查清单补串口项；新增 D-07 | 控制侧 |
| 0.2 | 2026-11-27 | 端侧落实为 LubanCat-4 V1（Ubuntu 20.04.6 / ROS Noetic desktop-full）；`usb_cam` 两端统一 **0.3.7** 并为节点补齐 `color_format` 适配；新增 §2.1 端侧 Git 访问（`ssh.github.com:443` + 部署密钥）；补端侧相机实测（~16.5 fps、推荐 YUYV、供电浪涌风险）；纠正 `extend` 说明；关闭 D-01 | 控制侧 |
| 0.1 | 2026-11-25 | 初版：部署边界、依赖、设备与权限、相机参数、标定/TF、运行时差异、健壮性、检查清单、TBD | 控制侧 |
