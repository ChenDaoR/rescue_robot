# 可视化使用说明

## 一、启动（板端）

```bash
source /home/cat/ROS/env.sh
bash /home/cat/ROS/stack.sh viz      # 只起可视化（需要 camera + detector + block_localizer 已在跑）
bash /home/cat/ROS/stack.sh full     # 或者一次全起
```

启动成功的标志：

```
可视化已就绪: http://<主机>:8080/
```

## 二、观看（主机端）

板子只有 LiDAR 网段（192.168.1.50），没有 WiFi 地址，所以**走 adb 端口转发**：

```bash
~/.local/opt/platform-tools/adb forward tcp:8080 tcp:8080
```

然后浏览器打开：

- **实时视频流**：<http://127.0.0.1:8080/>
- **单帧快照**：<http://127.0.0.1:8080/snapshot>

> 命令行验证：`curl -o /tmp/a.jpg http://127.0.0.1:8080/snapshot`

## 三、画面内容

版面是「每路相机一列 + 底部一条全局地图」：

```
┌──────────────────────────────┬─────────────┐
│ 顶栏  fps / 每路检测数 / (* = 未标定)        │
│ ┌───────────┐                │             │
│ │ 原图 + 框 │                │  原图 + 框   │
│ │ 类别 置信度│                │             │
│ │ fwd/left/r│                │             │
│ └───────────┘                │             │
│ ┌───────────┐                │             │
│ │相机系俯视图│                │ 未标定则不画 │
│ └───────────┘                │             │
├──────────────────────────────┴─────────────┤
│ world map  vert span 6.0m  blocks=2  ┌────┐│
│  ┌──────────────────────────────┐    │图例││
│  │      ● 物块   ▲ 机器人        │    └────┘│
│  └──────────────────────────────┘          │
└────────────────────────────────────────────┘
```

| 元素 | 含义 |
|---|---|
| 彩色方框 | YOLO 检测框，颜色按类别（绿=material 红=danger 黄=core 蓝=casualty） |
| 框上方文字 | `类别 置信度 \| fwd 前向距离 left 左向距离 r 水平距离` |
| 框中心十字 | 参与解算的框中心 `(u, v)` |
| 黄色虚线 | 地平线 `v = cy − tan(pitch)·fy`，往上打不到地面 |
| 相机系俯视图 | 相机在底部中央，`+x` 朝上、`+y` 朝左，圆点 = 地面落点 |
| `no ground hit` | 该框在地平线以上，或超出 `min/max_range_m` |

### 底部全局地图（world map）

订阅 `/Odometry` 与 `/block_localizer/blocks_json`，画在**地图坐标系**里：

| 元素 | 含义 |
|---|---|
| 蓝色三角 | 机器人当前位姿（位置 + 朝向） |
| 橙色折线 | 机器人航迹（保留最近 600 个位姿） |
| 紫色细线 | 相机视场角边界（`camera_yaw_deg ± hfov/2`） |
| 彩色圆点 | 物块全局坐标，旁边标 `类别 (x, y)` |
| 右上角图例 | 全部物块一览；`(stale)` 表示超过 1 秒没更新 |
| 网格 | `+x` 向右、`+y` 向上，步长按量程自动选 1/2/5×10ᵏ |

**`vert span` 只约束纵向量程**，面板是横长条，所以横向看到的范围更宽
（`宽/高 × span`）。这样既能看清机器人附近的物块，又能看到几米长的航迹。

判读：机器人移动时，物块的全局坐标应该**基本不动**。若物块跟着机器人一起挪，
说明 `camera_offset_{x,y}` / `camera_yaw_deg` 有偏差（见 README「相机-雷达外参标定」）。

## 四、参数

```bash
roslaunch block_localizer viz.launch viz_fps:=12 map_span_m:=3.0 world_span_m:=6.0
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `viz_fps` | 12 | 可视化刷新率上限；设 0 表示不限制（很吃 CPU） |
| `map_span_m` | 3.0 | 单相机俯视小地图的量程（米） |
| `world_view` | true | 是否画底部全局地图 |
| `world_span_m` | 6.0 | 全局地图的**纵向**量程（米） |
| `world_height` | 300 | 全局地图面板高度（像素） |
| `odom_topic` | `/Odometry` | 位姿来源 |
| `blocks_topic` | `/block_localizer/blocks_json` | 物块全局坐标来源 |
| `http_port` | 8080 | 网页服务端口 |
| `jpeg_quality` | 75 | 画面 JPEG 质量 |
| `config` | `static_test.yaml` | 必须先于 `cameras_file` 加载，提供单相机几何 |

## 五、故障排查

| 现象 | 原因 | 处理 |
|---|---|---|
| 浏览器一直转圈 | 没有帧 | `rostopic hz /camera1/image_raw` 确认相机在出图 |
| `no frame yet` (503) | 同上 | 同上 |
| 画面有但没有框 | 检测节点没起 | `rostopic hz /camera1/detections` |
| 有框但没有 fwd/left | `blocks_json` 没收到 | 检查 `block_localizer` 是否在跑 |
| 打开是旧画面 | 浏览器缓存 | `Ctrl+Shift+R` |
| adb 断开后打不开 | 端口转发随 adb 断 | 重新 `adb forward tcp:8080 tcp:8080` |

## 六、CPU 占用

RK3588 上：

```
111%  → 无限制（60 fps 全渲染）
 79%  → viz_fps=20
 81%  → viz_fps=20 + 无订阅时不序列化 viz_image
```

温度稳定在 40 °C 左右。如果和其他节点抢资源，把 `viz_fps` 降到 10。
