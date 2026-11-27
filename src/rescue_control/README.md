# rescue_control

智能救援机器人上位机控制逻辑包（ROS 1 / Noetic，C++）。当前包含双 USB 相机节点。

> 部署到实机端侧上位机前的适配事项（设备命名、权限、标定、TF、`use_sim_time`、守护进程等）见 [`doc/rescue/deployment_guide.md`](../../doc/rescue/deployment_guide.md)。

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
sudo apt install ros-noetic-usb-cam
```

`usb_cam` 0.3.6 已包含运行所需依赖（`camera_info_manager`、`image_transport`、FFmpeg 库等）。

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
| `width` / `height` | 分辨率 | 640×480 |
| `framerate` | 请求帧率 | 30 |
| `pixel_format` | `yuyv` / `uyvy` / `mjpeg` / `rgb24` / `grey` | `yuyv` |
| `io_method` | `mmap` / `read` / `userptr` | `mmap` |
| `frame_id` | 图像 TF 帧名 | `camera1_link`、`camera2_link` |
| `camera_info_url` | 标定文件 URL；留空表示不加载 | 空 |
| `topic` | 图像基话题名 | `image_raw` |
| `focus_auto` | `-1` 不改驱动，`1` 自动对焦，`0` 手动 | `-1` |
| `exposure_auto` | `-1` 不改驱动，`1` 自动曝光，`3` 手动 | `-1` |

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

- `/dev/videoX` 会随上电顺序变化，建议用 udev 规则按序列号生成固定符号链接（如 `/dev/camera_left`）。
- 两台相机接在同一 USB 控制器上时，高分辨率会争抢带宽；必要时降低分辨率、改用 `mjpeg` 或分插不同控制器。
- `usb_cam` 0.3.6 在采集 `select` 超时（5 s，如相机掉线）时会直接调用 `exit()` 终止整个进程。需要自动恢复时可用 `respawn:=true`，或在外部用守护进程拉起。
- 两路相机必须使用不同设备号；同名或同设备会拒绝启动。
- 启动时逐路检查：某一路设备缺失或打开失败时只记录错误并继续运行另一路；只有两路都不可用时节点才退出（退出码 1）。单路运行时会有 `only one camera is running` 的警告。
