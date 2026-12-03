# block_localizer — 物块感知定位

> **交接请先读 [HANDOVER.md](HANDOVER.md)** —— 三个输出话题、一键启动、精度与局限。
> 本文是设计文档，包含完整几何推导与多阶段调试历史。

## 怎么跑（TL;DR）

```bash
bash ~/ROS/my_project/use/scripts/start_system.sh --viz
```

三个输出：

| 话题 | 类型 | 内容 |
|---|---|---|
| `/block_perception/odom_aligned` | `nav_msgs/Odometry` | 左转 45° 坐标系下的位姿 |
| `/block_perception/blocks_camera` | `BlockDetectionArray` | 相机系 forward / left / range |
| `/block_perception/blocks_global` | `BlockGlobalArray` | 地图系 x / y |

---

# 原设计文档


YOLO11 检测框 + FAST-LIO2 全局里程计 → 四类物块（0/1/2/4）的全局位置，
并在多帧之间维护一张**持久地图**：同一物块只保留一个条目，漏检不立刻删除。

## 版本

| 目录 | 内容 |
|---|---|
| `use/` `test/`（当前） | **v2**：单帧反投影 + 跨帧关联 + 持久地图 |
| `v1/use` `v1/test` | v1：只有单帧解算，无跨帧跟踪。独立可跑，59 个测试全过 |

v1 与 v2 的单帧几何部分完全相同（`block_geometry.py` 未改），差别只在节点层多了 `block_tracking.py`。

## 目录

```
use/                         # catkin 包根目录（包名 block_localizer）
├── scripts/
│   ├── block_geometry.py    # 单帧解算：几何 + 检测适配（纯标准库）
│   ├── block_tracking.py    # 跨帧地图：关联 / 融合 / 删除（纯标准库）
│   └── block_localizer_node.py
├── config/block_localizer.yaml
└── launch/block_localizer.launch
test/
├── test_block_geometry.py   # 59 例
├── test_block_tracking.py   # 22 例
└── run_tests.sh
```

## 数据流

```
/Odometry ──┐
            ├─→ CoarseLocalizer.estimate()  ──→ BlockMap.update() ──→ MarkerArray + JSON
检测框 ─────┘        每帧 (x, y)                关联/融合/删除            持久地图
```

# 一、单帧解算

主推 `range_model=ground_ray`：把框中心的 `(u, v)` 还原成射线，与地平面求交。
它只用像素位置，与物块尺寸、朝向无关。

**内参**

```
fx = (W/2)/tan(HFOV/2)        # 1280 × 120° -> 369.54
fy = fy_px > 0 ? fy_px : fx
cx = W/2 = 640
cy = cy_px > 0 ? cy_px : H/2
```

**像素 → 相机射线 → 机体系**（θ = pitch，ψ = 机体航向 + 相机偏航）

```
a = (u−cx)/fx,  b = (v−cy)/fy
rx =  a·sinψ − b·cosψ·sinθ + cosψ·cosθ
ry = −a·cosψ − b·sinψ·sinθ + sinψ·cosθ
rz = −b·cosθ − sinθ
```

**与地面 z = −h 求交**

```
h  = effective_camera_height          # camera_height_m > 0 ? 它 : camera_offset_z_m
rz ≥ 0  →  打不到地面，丢弃
t  = h/(−rz);   dx = t·rx, dy = t·ry;   R = t·√(rx²+ry²)
X  = cam_x + dx,   Y = cam_y + dy
```

`cam_x/cam_y` 由杠杆外参随机体航向旋转得到。位移 `dx/dy` 已含总航向旋转，直接是地图系。

**方位角**（仅输出用）`bearing = atan2(a, cosθ − b·sinθ)`

### 三个容易搞错的量

- **`camera_pitch_deg` 是与水平面的夹角**。光轴与地面夹角 65° → 填 25。
- **地平线** `v_horizon = cy − tan(θ)·fy`，默认约 187.7；其上方像素永远解算不出地面点。
- **可见地面是环形带**：h=0.35 m、θ=25° 时，画面底行约 0.13 m，地平线处趋于无穷。

### `v_source`

`center`（默认）用框中心，物块有高度会让距离系统性偏大：

```
R_measured = R_true · h / (h − H/2)     # 5cm 物块、h=0.35 约 +7.7%
```

`bottom` 用 `y2`，物块贴地时几何正确，但依赖底边可见（被裁切或遮挡时失效）。

### 精度敏感度

`R = h/tanθ` → `dR/dθ = −h/sin²θ`，h=0.35、θ=25° 时约 **−3.4 cm/度**。
最值得标定的是 `camera_pitch_deg`、`camera_offset_z_m`、`cy`、`fy`。

# 二、跨帧地图（v2）

每个物块对应一个 `BlockTrack`：`id`、`class_id`、融合位置、`hits`、`misses`、`first/last_stamp`。

## 关联（匹配误差）

每帧的检测与 track 之间做**一对一最优分配**（匈牙利算法，`optimal_assignment`）：

1. 只有 **`class_id` 相同** 的 track 才可能是候选；
2. 位置偏差 ≤ 该距离下对应的门限 `gate(R)`，超出的配对直接禁用；
3. 在「所有可用配对」上最小化**总距离**，每个 detection 和 track 最多匹配一次；
4. 匹配上的做融合，没匹配上的 detection **新建** track。

### 为什么不用贪心

贪心按距离升序逐个占用，密集场景会出问题：

```
track  ──0.03──  检测A        track 有两个，检测也有两个
track  ──0.04──  检测B
        0.05      检测B 到另一个 track，但那个已被 A 抢占
```

贪心先让 A 抢走最近的 track，B 剩下的候选可能超出门限，于是 B **新建一条重复 track**；
下一帧这条重复 track 和原 track 又互相竞争，id 就开始跳。
最小化总距离能把这种互相顶掉解开（`0.03+∞` vs `0.04+0.05`）。

### 门限随距离分档（已按实测收紧）

单帧解算误差随距离增长（`R = h/tanθ` 的敏感度按 `1/sin²θ` 放大），
所以门限不能是一个固定值。`match_radius_table` 用查表给出**分档门限**：

```yaml
match_radius_table:
  - [0.6, 0.12]    # 距离 ≤ 0.6 m -> 门限 0.12 m
  - [1.2, 0.18]    # ≤ 1.2 m     -> 0.18 m
  - [2.5, 0.30]    # ≤ 2.5 m     -> 0.30 m
  - [99.0, 0.45]   # 更远        -> 0.45 m
```

取值依据：本机实测同一物块跨帧全局坐标散布 **6~35 mm**（0.3~0.8 m 距离），
门限取 4~8 倍噪声，同时远小于两个物块的实际最小间距，密集场景下不会并成一个。

规则：

- 取**第一个** `max_range ≥ R` 的档位，边界闭合（`R = 0.6` 落在第一档）；
- 超出最后一档**沿用最后一档**，不外推、不拒绝；
- 表内顺序无所谓，加载时按距离升序排好；
- 写 `[0.6, 0.12, 1.2, 0.18]` 这种扁平写法也能识别；
- 表为空（`[]`）时退回 `gate = match_radius_m + match_radius_growth · R`。

`R` 取的是**本次观测**的相机水平距离，不是 track 的历史距离。
启动日志会打印实际生效的策略。

### 密集场景防 id 跳变

光收紧门限不够 —— 实测（600 帧、两个同类物块、40% 丢检）门限从 0.30 收到 0.12，
归属翻转次数**没有变化**。真正起作用的是另外两条：

**① sticky 折扣**（`sticky_bonus_m`，默认 0.03 m）
上一帧刚匹配上的 track，代价减去这个折扣。两个同类目标几乎等距时，
按"谁上帧被看见"决定归属，而不是让噪声决定。

**② 歧义拒融合**（`ambiguity_ratio`，默认 1.25）
每个检测在候选 track 里取最近与次近，若 `最近 × ratio > 次近`，说明分不清是哪一个：
该帧**只续命、不动位置**（`_touch()`），`hits+1`、`misses` 清零、`last_stamp` 更新，
但 `x/y` 保持原值。这样既不丢 id，也不会把一个 id 的坐标拽到另一个物块上。

实测（两个同类物块、间距 0.10~0.40 m、噪声 20~50 mm、40% 丢检，600 帧）：

| 间距 | 噪声 | 归属翻转 | 新建 track | 最终 track |
|---|---|---|---|---|
| 0.40 m | 20 mm | 0 | 2 | 2 |
| 0.30 m | 35 mm | 0 | 2 | 2 |
| 0.20 m | 50 mm | 0 | 2 | 2 |
| 0.15 m | 50 mm | 0 | 2 | 2 |
| 0.10 m | 50 mm | 0 | 2 | 2 |

关掉这两条时，间距 0.15 m + 噪声 50 mm 会出现 2 次归属翻转。

## 融合

```
x ← (1−α)·x + α·x_obs          α = position_alpha
```

`α=1` 完全跟随最新观测，`α` 小则更平滑、更滞后。`confidence`、`range`、`area` 直接取最新值。

## 确认

`hits ≥ confirm_hits` 才标记 `confirmed`。默认 `publish_tentative=false`，
所以未确认的 track 不发布、不进 JSON —— 用来滤掉单帧误检。
（未确认的 track 仍在内部参与关联，否则永远长不大。）

## 未命中与删除

本帧没匹配上的 track：`misses += 1`，位置和其他状态保持不变，**继续留在地图上**。

删除条件（满足任一，各自可用 `<=0` 关闭）：

```
max_misses > 0      且  misses ≥ max_misses          # 连续漏检帧数
miss_timeout_s > 0  且  now − last_seen > 超时       # 兜底：检测整体停摆时也能清理
```

匹配成功后 `misses` 归零。默认 `max_misses=25`（检测约 38 Hz，约 0.65 s）、`miss_timeout_s=1.5`。
宽松一点是为了容忍密集场景里目标被短暂遮挡 —— 每次误删都会让 id 变一次。

删除后该 id **不复用**，并在 MarkerArray 中发 `DELETE` 立刻从 RViz 移除。

## 容量

`max_tracks > 0` 时超出上限则丢弃**最久未见**的 track。

## 状态图

```
            观测                 hits ≥ confirm_hits
  (无) ──────────→ 待确认 ────────────────────────→ 已确认
                     │                                 │
                     │ misses ≥ max_misses             │ misses ≥ max_misses
                     │ 或 超时                          │ 或 超时
                     └──────────→ 删除 ←───────────────┘
                                    ↑
                     已确认/待确认 ──┘  （匹配成功则 misses 归零，留在图上）
```

# 三、分阶段调试

三个阶段对应代码里的三层，可以独立验证，前一层不过不要往下走。

| 阶段 | 目的 | 需要 SLAM | 需要跟踪 | 输出 |
|---|---|---|---|---|
| 一、静态定位 | 验证几何与外参 | 否 | 否 | 相机系 `forward` / `left` |
| 二、全局定位 | 验证位姿接入 | 是 | 否 | 地图系 `x` / `y` |
| 三、跨帧跟踪 | 验证地图维护 | 是 | 是 | 持久 `tracks` |

## 静态标定前的三个检查

**1. 检测框不能贴边。** 框的任何一条边压到图像边界（`x1=0`、`x2=W-1`、
`y1=0`、`y2=H-1`）都说明物体被裁掉了一部分，此时框中心不是物体的真实中心，
`v` 也不是真实的底边，解算必然偏。标定时务必让物块完整落在画面内。

**2. 目标要在画面中下部。** `v < 地平线` 的像素根本打不到地面（默认地平线在
v≈188），目标太靠上会直接解不出来。

**3. 尽量靠近画面中心做标定。** 广角镜头边缘的畸变/等效焦距偏差最大，
±60° 边缘处比中心更容易偏。

## 阶段一：静态定位（照片定位）

只用单帧像素，不需要任何位姿。适合先单独调 `camera_pitch_deg` 和
`camera_offset_z_m`——这两个量对精度影响最大（约 30 mm/度）。

### 离线先看一眼

不装 ROS 也能跑：

```bash
# 给框的四角
./test/probe_boxes.py --box 620,400,660,440 --box 900,300,940,340

# 给框中心 + 边长
./test/probe_boxes.py --center 640,420,40

# 带上卷尺实测值，直接看误差
./test/probe_boxes.py --center 640,420,40 --truth 0.50 --pitch 30
```

输出：

```
内参: 1280x720  fx=369.50 fy=369.50 cx=640.0 cy=360.0
外参: pitch=25.0 deg  height=0.300 m  model=ground_ray  v_src=center
地平线 v=187.7  (v 大于它才可能打到地面)
画面底行 v=719 对应 0.114 m

  #    框(x1,y1,x2,y2)          forward     left    range  bearing    truth     err%
  #0   620,400,660,440           0.441    0.000    0.441     0.00    0.500   -11.8%
敏感度: dR/dpitch ≈ -29.3 mm/deg
```

`err%` 是估算相对实测的偏差。**如果系统性偏小，说明实际俯仰角比填的大**，
按 `err` 反推调整 `--pitch` 再跑一次。

### 上 ROS 跑

```bash
roslaunch block_localizer phase1_static.launch
```

等价于 `config/static_test.yaml` 里 `static_mode: true`。此模式下：

- **不订阅里程计**（`rostopic list` 里看不到 `/Odometry` 的订阅）
- JSON 的 `mode` = `static_camera`，`frame_id` = `camera`
- 输出的 `x` 就是 `forward`，`y` 就是 `left`
- 不做跨帧关联，每个检测独立一条

看结果：

```bash
rostopic echo /block_localizer/blocks_json
```

### 标定流程

1. 物块放在正前方，卷尺量出相机到物块的水平距离 `R_true`
2. 读 JSON 里的 `range`
3. 若 `range < R_true`（偏小），说明实际俯仰角更大 → 调大 `camera_pitch_deg`
4. 至少测 0.5 / 1.0 / 2.0 m 三个点，确认误差方向一致后一次性定参数

注意 **`v_source`**：用框中心（`center`）时，物块有高度会让距离系统性偏大
（`R·h/(h−H/2)`，5 cm 物块在 h=0.35 时约 +7.7%）。嫌偏大就改 `bottom`。

## 阶段二：全局定位

接上里程计，关掉跟踪：

```bash
rosrun block_localizer block_localizer_node.py _track_enabled:=false
```

- JSON 的 `mode` = `map`，`frame_id` 取自里程计的 `header.frame_id`
- 每帧独立换算，同一物体在相邻帧会得到不同 `id`（都是从 0 开始的序号）
- 验证方法：把机器人转 90°，物块的 `x/y` 应该绕机器人转，而不是跟着画面走

### 相机-雷达外参标定（`camera_yaw_deg` + `camera_offset_{x,y}_m`）

阶段一标定的是**相机自身**的几何（`pitch` / `fy` / `h`），跟安装位置无关。
还有两个量只在接上里程计后才可观测：

| 参数 | 含义 |
|---|---|
| `camera_yaw_deg` | 相机光轴相对机体前向的偏转，**左正** |
| `camera_offset_{x,y}_m` | 相机相对 FAST-LIO 定位原点的安装偏移，x 向前、y 向左 |

采集：机器人**用轮子**移动到若干位姿（每次停稳），每帧记一条

```bash
python3 ~/ROS/my_project/use/scripts/snap_frame.py --note pose1 --jsonl ~frames.jsonl
```

物块在这段时间里必须物理静止；朝向跨度越大越好（建议 90° 以上）。

求解：

```bash
python3 ~/ROS/my_project/use/scripts/extrinsic_fit.py ~frames.jsonl
```

`extrinsic_fit.py` 是纯标准库，开发机上直接 `python3` 跑也行。

原理分两步，因为两个量的可观测性不同：

- **`camera_yaw`** 用「相机位移」解。由相机系观测反推的相机位移
  `d_cam(Δ) = R(Δ)·d_cam(0)`，必须等于刚度模型的预测
  `d_pred = (pos1−pos0) + R(yaw1)·offset − R(yaw0)·offset`，
  于是 `Δ = atan2(d_pred) − atan2(d_cam(0))` 有闭式解。用全部物块的质心，
  不需要跨帧的物块身份对应。
- **`camera_offset`** 在固定 `yaw` 下最小化「同一物块在各帧全局坐标的散布」。

两者是耦合的（偏移项最多贡献 `2·sin(Δyaw/2)·|offset|`），所以最后做
`(yaw, offset)` 三维联合网格 + 逐轮收缩细化。**只交替求解会卡在斜谷上**，
残差能降到 mm 级但到不了真值。

判读：

- 输出的 `位移尺度比` = 相测距离 / 里程计距离，应接近 1；偏离几个百分点说明
  `pitch` / `fy` 还有系统误差
- 最终 `rms` 是同一物块跨帧的全局坐标散布，正常应 ≤ 10 mm
- 朝向跨度不足时 `yaw` 和 `offset` 分不干净，会看到「多组参数 rms 差不多」

## 阶段三：跨帧跟踪

默认配置就是这一阶段：

```bash
roslaunch block_localizer block_localizer.launch
```

详细行为见「跨帧地图」一节。启动方式：

```bash
roslaunch block_localizer phase3_tracking.launch
```

## 地图坐标系对齐摄像头光轴

`odom_yaw_offset_deg` 把里程计位姿绕地图原点整体旋转后再使用：

```
yaw_map     = yaw_odom + odom_yaw_offset_deg
(x, y)_map  = R(odom_yaw_offset_deg) · (x, y)_odom
```

这只是**换一张坐标纸**，不改任何相对几何：相机相对机体的角度、安装偏移、
测出的距离全都不变。取 `-45.0` 时，摄像头光轴成为地图 `+x`：

| 参数 | 值 |
|---|---|
| `camera_yaw_deg` | 45.5 |
| `odom_yaw_offset_deg` | **−45.0** |
| 结果 | 地图 `+x` = 摄像头正前方；机体（雷达）正前方在地图上显示为 −45.5° |

`rotate_pose()` 的 `robot_yaw` 用**弧度**，`offset_deg` 用人读的角度，
和管线里其余位姿量保持一致。

要改回「雷达前向 = 地图 +x」，把 `odom_yaw_offset_deg` 设 0 即可。

**三处必须同时改**，否则地图上的机器人会歪：

| 位置 | 参数 |
|---|---|
| `block_localizer` | `odom_yaw_offset_deg`（`phase3_tracking.yaml` / `phase2_global.yaml`）|
| `block_viz` | `odom_yaw_offset_deg`（`viz.launch`）|
| 记录脚本 | `snap_frame.py` 自动读 `/block_localizer/odom_yaw_offset_deg` |

## 跨帧匹配验证

`block_tracking.py` 的规则就是需求里的三条：**位置相近且同类 = 同一个物体**、
**连续未命中超时或达到 `max_misses` 就删除**、**新位置就新建**。

```bash
# 板端，阶段三节点在跑
python3 watch_tracks.py --seconds 20
```

输出每个 track id 的观测数 / 存在时长 / hits / 全局均值 / sd / 最大偏移，
外加 added、pruned 事件表和位置跳变报警。

判读：

| 现象 | 结论 |
|---|---|
| 每个物块只出现 1 个 id，`hits` 持续增长 | 匹配正确 |
| 同一位置反复 added / pruned | 门限太小，或检测本身不稳 |
| 同一 id 位置跳变 | 门限太大，把两个物块并成一个 |

`phase3_tracking.yaml` 里默认 `confirm_hits: 2`、`max_misses: 20`、
`miss_timeout_s: 1.5`、分档门限 `[[0.6,0.30],[1.2,0.45],[2.5,0.70],[99,1.00]]`。

# 三点五、SLAM 输出与坐标系

## 三个位姿话题（板端实测，雷达平装）

| 话题 | frame → child | position | rpy (deg) |
|---|---|---|---|
| **`/Odometry`** | `camera_init` → **`body`** | (+0.0034, −0.0272, +0.0066) | (−0.46, +0.15, −0.26) |
| `/Odometry_lidar` | `camera_init` → `body_lidar` | (−0.0075, −0.0501, +0.0509) | (−0.46, +0.15, −0.26) |
| `/Odometry_base` | `camera_init` → `base_link` | (+0.0034, −0.0272, +0.0066) | (+0.63, −0.02, −0.26) |

| 差值 | 实测 | 说明 |
|---|---|---|
| `lidar − body` | (−0.0110, −0.0229, +0.0443)，水平 **2.54 cm**，drpy = **0.00** | 与手册 `extrinsic_T` 一致：`/Odometry_lidar` 是雷达光心位姿，**朝向与 body 完全相同** |
| `base − body` | (0, 0, 0)，仅 roll **+1.09°** | `/Odometry_base` 位置与 `/Odometry` 相同，只把安装 roll 抬平 |

三个话题的 roll/pitch 都在 **±0.5°** 以内 —— 雷达是平装的，没有大倾角。

## 本项目用 `/Odometry`

`odom_topic: /Odometry`，**不做任何基准换算**。所有标定参数、历史数据、
脚本默认话题都基于 `body` 系，保持一致：

| 参数 | 值 | 基准 |
|---|---|---|
| `camera_offset_x_m` / `_y_m` | 0.0125 / 0.0225 | `body` 系，三会话联合拟合 |
| `camera_yaw_deg` | 45.5 | `body` 系 |
| `odom_yaw_offset_deg` | −45.0 | 地图 +x = 摄像头光轴 |

交叉印证：拟合偏移 2.57 cm @60.9°，实测 IMU→雷达水平距离 **2.54 cm** ——
两者几乎相等，说明相机基本贴着雷达光心，这块位移被算进了 `camera_offset`。

## 位姿的三个层次

```
① 里程计   /Odometry 的 pose          系：camera_init，原点 = 开机时位置
      ↓ odom_yaw_offset_deg = -45.0
② 地图系   blocks_json 的 x / y        +x = 摄像头光轴
      ↓ camera_offset + camera_yaw
③ 相机系   blocks_json 的 forward / left
```

`odom_yaw_offset_deg` 是节点内部变换，`/Odometry` 本身不变。

## 其它话题

| 话题 | 类型 | 频率 | 帧 |
|---|---|---|---|
| `/cloud_registered` | `PointCloud2` | 10 Hz | `camera_init` |
| `/cloud_registered_body` | `PointCloud2` | 10 Hz | `body` |
| `/Laser_map` / `/path` / `/tf` | — | — | — |

雷达驱动另发 `/livox/lidar`（10 Hz）、`/livox/imu`（200 Hz）。

核对脚本：[check_odom_frames.py](scripts/check_odom_frames.py) 会打印三个话题的
`child_frame_id` / 位姿 / 两两差异。

# 四、与 rescue_robot 对接

对接目标：`ChenDaoR/rescue_robot`（分支 `feng/deploy`），ROS Noetic + catkin tools。

## 实际接口

| 项 | 仓库里的定义 |
|---|---|
| 检测话题 | `/camera1/detections`、`/camera2/detections` |
| 检测类型 | `rescue_control/Detection2DArray`（自定义，板上没装 `vision_msgs`） |
| 单条检测 | `uint8 class_id`、`string class_name`、`float32 score`、`uint16 x1,y1,x2,y2` |
| 数组级 | `header`（= 输入图像的 header）、`image_width`、`image_height` |
| 类别顺序 | `0 material / 1 danger / 2 core / 3 casualty`，文档明确「不要改类别顺序」 |
| 本模块类别 | `target_class_ids: [0,1,2,3]`，四类全部定位 |
| 里程计 | 契约里的 `/odom` 是**固件轮式里程计**（`frame_id=odom`、`child_frame_id=base_footprint`、50 Hz、开赛清零），不是全局位姿 |
| TF | `odom → base_footprint → base_link → camera1_link/camera2_link`，由 `robot_state_publisher` 提供 |
| 相机 | 1280×720 / `mjpeg` / 请求 60 fps，**端侧实测约 16.5 fps**；俯仰可调，调后需复核外参 |
| 坐标约定 | `base_link` 为 REP-103（+x 前、+y 左），与本模块一致 |

`rescue_control/Detection2DArray` 已内建支持（`class_name` 字段不用，类别以 `class_id` 为准）。
消息里带的 `image_width/image_height` 默认会覆盖配置的内参，参数 `use_msg_image_size` 可关。

## 类别语义

| id | 名称 | 说明 |
|---|---|---|
| 0 | material | 普通物资，5 分 |
| 1 | danger | **危险目标，非救援目标**：移入安全区本轮即结束 |
| 2 | core | 核心物资，10 分 |
| 3 | casualty | 伤员，15 分，实物是 80×40×40 长方体 |

四类都定位，但**下游必须按类别区分**：class 1 只能用于避让，不能当救援目标去转运。
若不想跟踪某类，把它从 `target_class_ids` 去掉即可，启动日志会打印「以下类别不会被定位」。

## 里程计

仓库契约里的 `/odom` 是固件轮式里程计（`frame_id=odom`、`child_frame_id=base_footprint`、
50 Hz、开赛清零），**不是全局位姿**。本模块需要全局定位里程计，由外部单独接入：

```yaml
odom_topic: /Odometry     # 按实际话题名填写
```

要求：`nav_msgs/Odometry`，取 `pose.pose` 的 x/y + 四元数（只用 yaw），
`header.frame_id` 会作为输出坐标系透传。

## 仍需确认

- 全局里程计的话题名与 `frame_id`（本仓库内没有）。
- 用 `camera1` 还是 `camera2`（本模块是单相机）。
- `camera1_link`/`camera2_link` 尚未出现在 `rescue_sim/urdf` 中，外参 TBD。

# 五、话题与输出

| 方向 | 话题 | 类型 | 默认 |
|---|---|---|---|
| 订阅 | `~odom_topic` | `nav_msgs/Odometry` | `/Odometry` |
| 订阅 | `~det_topic` | `~det_msg_type` | `/yolo/detections` |
| 发布 | `~markers_topic` | `visualization_msgs/MarkerArray` | `/block_localizer/markers` |
| 发布 | `~json_topic` | `std_msgs/String` | `/block_localizer/blocks_json` |

**注意 v2 的语义变化**：这两个话题发布的是**地图快照**，不是“本帧检测结果”。

MarkerArray 内容：

- `ns="camera"` 箭头：当前相机位置与朝向，核对杠杆外参与偏航符号
- `ns="blocks"` 方块、`ns="labels"` 文字：**id 用 track id**，所以位置更新不会闪烁
- 被删除的 track 发 `ns="blocks"/"labels"` 且 `action=DELETE`
- `marker_lifetime_s` 默认 **0（常驻）**，删除靠 DELETE，不再靠生命周期

JSON：

```json
{"header": {"stamp": 100.05, "frame_id": "map"},
 "tracks": [{"id": 1, "class_id": 0, "x": 0.6434, "y": 0.0, "range": 0.6434,
             "hits": 2, "misses": 0, "age_s": 0.05, "confirmed": true,
             "confidence": 0.9}],
 "pruned": [{"id": 7, "class_id": 2}]}
```

`pruned` 只在本帧确实发生了删除时非空。

`det_msg_type` 支持 `vision_msgs/Detection2DArray`、`yolov8_msgs/DetectionArray`、
`std_msgs/Float32MultiArray`（`[cls,conf,x1,y1,x2,y2]*N`）、`std_msgs/String`(JSON)。

# 六、参数

## 单帧解算

| 参数 | 默认 | 说明 |
|---|---|---|
| `static_mode` | false | 阶段一：不订阅里程计，输出相机系 |
| `track_enabled` | true | 阶段二设为 false：出全局坐标但不做跨帧关联 |
| `class_names` | material/danger/core/casualty | 仅用于日志与校验，顺序同 rescue_labels.txt |
| `use_msg_image_size` | true | 用消息里的 image_width/height 覆盖内参 |
| `image_width` / `image_height` | 1280 / 720 | 消息不带尺寸时使用 |
| `hfov_deg` | 120.0 | 去畸变后的等效水平视场角 |
| `fy_px` / `cy_px` | 0.0 / -1.0 | ≤0 表示自动（`fy=fx`、`cy=H/2`） |
| `camera_offset_x_m` | 0.0 | 相机相对 SLAM 中心，向前 |
| `camera_offset_y_m` | 0.0 | 向左 |
| `camera_offset_z_m` | 0.30 | 向上，同时作为默认离地高度 |
| `camera_yaw_deg` | 0.0 | 光轴相对机体 +x 的偏航，左正 |
| `odom_yaw_offset_deg` | 0.0 | 里程计 -> 地图的整体旋转；取 `-camera_yaw_deg` 可让地图 +x 对齐光轴 |
| `camera_pitch_deg` | 25.0 | 光轴相对水平面向下的俯仰 |
| `camera_height_m` | 0.0 | >0 时覆盖 `camera_offset_z_m` |
| `range_model` | `ground_ray` | `ground_ray` / `area` |
| `v_source` | `center` | `center` / `bottom` |
| `tilt_model` | `pitch` | 仅 `area` 用 |
| `face_area_m2` / `area_gain` | 0.0025 / 1.0 | 仅 `area` 用 |
| `target_class_ids` | `[0,1,2,3]` | 四类全部定位 |
| `min_confidence` | 0.25 | |
| `min_area_px` / `max_area_px` | 80 / 200000 | |
| `min_range_m` / `max_range_m` | 0.15 / 6.0 | 作用在相机水平距离 `R` |
| `max_odom_age_s` | 0.25 | ≤0 关闭 |

## 跨帧地图

| 参数 | 默认 | 说明 |
|---|---|---|
| `match_radius_table` | 见上 | **匹配误差**：按距离分档的门限表，非空时优先 |
| `match_radius_m` | 0.15 | 仅表为空时生效：基础门限 |
| `match_radius_growth` | 0.0 | 仅表为空时生效：门限随距离线性增长（m/m） |
| `confirm_hits` | 3 | 累计命中达到该值才算确认 |
| `max_misses` | 15 | **删除误差**：连续未命中帧数上限，≤0 关闭 |
| `miss_timeout_s` | 1.0 | **删除误差**：未再观测的时长上限，≤0 关闭 |
| `position_alpha` | 0.35 | 位置融合 EWMA 系数 |
| `sticky_bonus_m` | 0.03 | 上一帧已关联 track 的代价折扣，防等距时来回跳 |
| `ambiguity_ratio` | 1.25 | 最近/次近距离比低于此值即判歧义，只续命不融合（≤1 关闭） |
| `max_tracks` | 64 | 地图容量，≤0 不限 |
| `publish_tentative` | false | 是否发布未确认的 track |
| `marker_lifetime_s` | 0.0 | 0 = 常驻 |

# 七、运行与验证

```bash
ln -s /path/to/my_project/use ~/catkin_ws/src/block_localizer
cd ~/catkin_ws && catkin_make && source devel/setup.bash
roslaunch block_localizer block_localizer.launch
```

本机（无 ROS）跑纯逻辑单测：

```bash
./test/run_tests.sh
```

# 八、已知近似

- 物块底部贴地、地面水平；坡道/台阶不成立。
- 只用 `u`、`v` 两个像素，框的像素噪声直接变成距离噪声，未做多角点最小二乘。
- 未接 `camera_info`；`fy≠fx` 需手动填。
- 相机外参只有平移 + 偏航 + 俯仰，无 roll；机体 roll/pitch 也被丢弃。
- 机体高度 `z` 不参与运算：默认 SLAM 原点在地面。
- 关联只用圆形距离门限，未用马氏距离/协方差；两个靠得很近的同类物块可能互相抢匹配。
- 两个 track 收敛到同一点时不会自动合并。
- 检测与里程计未做时间戳对齐/插值。`rescue_control/Detection2DArray.header`
  与图像一致，对齐所需的输入已经具备，目前只做了「里程计过期就丢弃」。
- 单相机：仓库是双路相机（`camera1`/`camera2`），本模块一次只处理一路。
- 外参写死在参数里，没有从 TF（`base_link → cameraN_link`）读取。
- 删除依赖“连续漏检”，短暂完全遮挡超过 `max_misses` 会丢失并换成新 id。

# 九、RK3588 注意事项

- 只用标准库 + rospy，无 numpy/OpenCV，aarch64 开箱即用。
- 单帧开销百微秒级，tracking 是 O(N·M) 小规模比较，可忽略；瓶颈在 YOLO 推理。
- 若 `max_odom_age_s` 频繁报警，先确认相机与 FAST-LIO2 同一时钟。
