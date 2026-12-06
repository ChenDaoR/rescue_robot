# 板上操作手册

板子：lubancat（RK3588）· Ubuntu 20.04 · ROS Noetic
全部命令都在**板子自己的终端**里敲，不需要连电脑。

---

## 一、一键启动

```bash
perception
```

依次拉起：雷达驱动 → FAST-LIO → 相机 → YOLO → 感知节点。
每一步都会等到话题真正出数据再进下一步，大约 60 秒。

```bash
perception viz        # 同上，并启动可视化
perception --no-slam  # SLAM 已单独起好时用
perception stop       # 停止全部
perception status     # 看节点 / 话题频率 / 8080 端口
```

`perception` 是个软链接，指向 `/home/cat/ROS/start.sh`，再转发到
`/home/cat/ROS/my_project/use/scripts/start_system.sh`。
等价写法：`bash /home/cat/ROS/start.sh viz`

启动成功的标志（`perception status` 应该看到）：

```
/block_perception   /block_viz   /dual_usb_cam
/laserMapping       /livox_lidar_publisher2   /yolo11_detector
/livox/lidar            average rate: 10.0
/Odometry               average rate: 10.0
/camera1/image_raw      average rate: 60.0
/camera1/detections     average rate: 37.6
/block_perception/blocks_global   average rate: 38.0
```

---

## 二、可视化（同一局域网就能看）

可视化是板子上的网页服务，监听 `0.0.0.0:8080`，**任何同一网络的设备**都能打开：

```
http://<板子IP>:8080/
```

单帧快照：`http://<板子IP>:8080/snapshot`

### 查板子 IP

```bash
hostname -I          # 看有哪些地址
ip -4 addr show      # 看具体哪块网卡
```

注意 `eth0 = 192.168.1.50` 是**雷达专用网段**，一般不是给你看的。
要用别的设备看可视化，板子需要先接进同一个局域网（WiFi 或另插网线），
拿到该局域网的 IP 后再访问。

### 打不开时

```bash
ss -ltn | grep 8080              # 是否在监听
perception status                # 看 /block_viz 节点在不在
tail -20 /tmp/stack_viz.log      # 看报错
```

---

## 三、三个输出话题

```bash
rostopic list | grep block_perception
rostopic echo -n1 /block_perception/blocks_global
```

| 话题 | 类型 | 内容 |
|---|---|---|
| `/block_perception/odom_aligned` | `nav_msgs/Odometry` | 位姿在**左转 45°坐标系**下 |
| `/block_perception/blocks_camera` | `BlockDetectionArray` | 相机系 `forward_m / left_m / range_m / bearing_deg` |
| `/block_perception/blocks_global` | `BlockGlobalArray` | 地图系 `x / y / range_m` |

每条都带 `class_id`（0 material / 1 danger / 2 core / 3 casualty）、`class_name`、`confidence`。
不做跨帧跟踪，所以全局结果里**没有 id**。

---

## 四、改参数

唯一需要动的配置文件：

```
/home/cat/ROS/my_project/use/config/perception.yaml
```

改完重启感知即可：

```bash
rosnode kill /block_perception
roslaunch block_localizer perception.launch
```

---

## 五、日志

```bash
tail -f /tmp/stack_lidar.log        # 雷达驱动
tail -f /tmp/stack_lio.log          # FAST-LIO
tail -f /tmp/stack_cam.log          # 相机
tail -f /tmp/stack_det.log          # YOLO
tail -f /tmp/stack_perception.log   # 感知
tail -f /tmp/stack_viz.log          # 可视化
```

---

## 六、常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `perception` 卡在 1/4 说雷达无数据 | 雷达网线/IP：`ping 192.168.1.196`；`ip -4 addr show eth0` 应为 `192.168.1.50` |
| `bind failed` 或 56000 端口占用 | 上次驱动没退干净：`rosnode kill -a` 后重来 |
| 卡在 2/4 相机无图像 | `/dev/video0` 被占用（旧进程没死）：`rosnode kill -a` 后再启动 |
| YOLO 检出很少 | 在 `rescue_control` 的 `yolo11_detector.launch` 里降 `conf_threshold`（0.45~0.5） |
| 物块坐标乱跳 / 整体平移 | 机器人被搬动过，FAST-LIO 地图断了。重启 SLAM（`perception stop` 后重新启动） |
| 中文显示成 `?` | 终端 locale 问题：`LANG=C.UTF-8 cat <文件>`，或用编辑器/网页打开 |
| `Unable to communicate with master` | ROS master 没起。跑一次 `perception` 会自动拉起 |

---

## 七、常用检查

```bash
perception status                      # 一站式体检
rostopic hz /Odometry                  # SLAM 是否正常
rostopic hz /camera1/detections        # YOLO 是否正常
rostopic echo -n1 /block_perception/blocks_global
```

---

## 八、文件位置

```
/home/cat/ROS/
├── start.sh              ← perception 指向这里
├── env.sh                ← ROS 环境（rescue_robot + slam_ws）
├── my_project/use/       ← 感知包源码（config / launch / scripts / msg）
├── slam_ws/              ← FAST-LIO、雷达驱动、block_localizer 编译产物
└── rescue_robot/         ← 相机与 YOLO（队里的仓库）
```

设计文档与交接说明：`/home/cat/ROS/my_project/use/HANDOVER.md`
