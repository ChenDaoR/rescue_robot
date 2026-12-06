# 雷达感知（block_perception）接口提取与接入说明

> 性质：本方（决策/上位机侧）根据 `doc/lidar/` 下交接文档整理，**不是权威定义**。
> 权威来源：[HANDOVER.md](HANDOVER.md)、[OPERATION.md](OPERATION.md)。
> 设计文档 [README.md](README.md) 中的 v2 跟踪、`/block_localizer/*` 话题是早期遗留，不在交接范围。
> 该侧代码在板卡，本仓库不包含、也不应改动。

整理日期：2026-12-03

---

## 一、节点定位

`block_perception`（包名 `block_localizer`）是一个**单帧坐标换算器**：

- 输入 `/Odometry`（FAST-LIO 全局里程计，10 Hz，`camera_init → body`，原点 = SLAM 启动时刻机器人位置）；
- 输入 `/camera1/detections`（本仓库 `rescue_control/Detection2DArray`，约 38 Hz，来自 `yolo11_detector`）；
- 将 YOLO 检测框的像素点（框中心或框底）反投影为射线，与地平面求交，得到物块落地点坐标；
- **每帧独立换算，不做跨帧跟踪、不维护地图，输出中没有 id**；
- 单相机，只处理 `camera1`；`camera2` 未标定。

对我们的价值：把"画面里有一个 material"变成"坐标空间里有一个点"。

```
Livox Mid-360S → livox_ros_driver2 → FAST-LIO → /Odometry ─┐
                                                          ├→ block_perception
USB 相机 → dual_usb_cam → /cameraN/image_raw → YOLO11 ───┘
                                                          │
              ┌────────────────────────┬──────────────────┴────────────┐
              ▼                        ▼                               ▼
   /block_perception/       /block_perception/               /block_perception/
     odom_aligned             blocks_camera                    blocks_global
   （+x = 相机光轴）          （相机系相对量）                  （地图系坐标）
```

---

## 二、三个输出话题

### 1. `/block_perception/odom_aligned` — 对齐后的机器人位姿

| 项 | 值 |
|---|---|
| 类型 | `nav_msgs/Odometry` |
| 频率 | 10 Hz（与输入里程计同频） |
| `header.frame_id` | `camera_init` |
| `child_frame_id` | `camera_aligned`（**虚拟帧，不是 TF 实体，不要 tf lookup**） |
| 内容 | `/Odometry` 位姿整体旋转 `odom_yaw_offset_deg = −45°` 后的结果 |

效果：**地图 `+x` = 相机光轴方向**；机器人（雷达）正前方在该坐标系中约显示为 −45.5°。

```
yaw_map    = yaw_odom − 45°
(x, y)_map = R(−45°) · (x, y)_odom
```

下游直接使用 `pose.pose`（位置 + 四元数，仅取 yaw），**不需要自己再做 45° 换算**。

> **控制约定（全项目）**：控制速度接口的轴向统一为 `+x` 前、`+y` 左、俯视逆时针为正，
> 与 `/block_perception/odom_aligned` 各轴同向；下位机已同步为同一约定，串口 `CMD_VEL` /
> `CMD_VEL_TIME` / `CMD_MOVE` / `CMD_POSE` 直通，`serial_bridge` 不做轴交换。
> 注意本系 `+x` 是**相机光轴方向**，车体（雷达）正前方在该系中约为 −45.5°；
> 定位、对位与规划统一使用 `odom_aligned` / `blocks_global` 的坐标，不要混用 `/Odometry` 的 `body` 系。

### 2. `/block_perception/blocks_camera` — 相机系检测结果

| 项 | 值 |
|---|---|
| 类型 | `block_localizer/BlockDetectionArray` |
| 频率 | 约 38 Hz（与检测同频） |
| `header.frame_id` | `camera_aligned`（虚拟帧） |

每条 `BlockDetection`：

| 字段 | 含义 |
|---|---|
| `class_id` | 0 material / 1 danger / 2 core / 3 casualty |
| `class_name` | 可读名 |
| `confidence` | YOLO 置信度 |
| `forward_m` | 相机系 x，向前为正 |
| `left_m` | 相机系 y，**向左为正** |
| `range_m` | 相机到地面落点的水平距离 |
| `bearing_deg` | 相对光轴方位角，**图像右侧为正**（与 `left_m` 符号方向相反） |
| `v_px` | 实际参与解算的像素行（框中心或框底），调试用 |

**完全不含位姿。** 适合"前方 0.8 m、偏左 0.3 m 有 material"这类反应式判断。

### 3. `/block_perception/blocks_global` — 地图系物块坐标

| 项 | 值 |
|---|---|
| 类型 | `block_localizer/BlockGlobalArray` |
| 频率 | 约 38 Hz |
| `header.frame_id` | 里程计的 `frame_id`（`camera_init`） |

每条 `BlockGlobal`：`class_id` / `class_name` / `confidence` / `x` / `y` / `range_m`。

坐标系与 `odom_aligned` 一致：`+x` = 相机光轴，原点 = SLAM 启动时刻位置。

**没有 id、没有速度、没有协方差、没有尺寸。** 同一物块在相邻帧是数组中的不同元素，
跨帧身份需下游自行按位置关联。

---

## 三、类别语义

| id | 名称 | 分值 | 用法约束 |
|---|---|---|---|
| 0 | material | 5 | 普通救援目标 |
| 1 | **danger** | — | **危险目标，不是救援对象**：只能避让；移入安全区后本轮即结束 |
| 2 | core | 10 | 救援目标 |
| 3 | casualty | 15 | 救援目标，实物 80×40×40 |

四类均会出现在输出中（对外配置 `target_class_ids: [0,1,2,3]`），决策层需自行过滤 danger。

---

## 四、能拿到什么 / 拿不到什么

**能拿到：**
- 每帧全部检测的相机系相对位置与水平距离；
- 每帧全部检测的地图系坐标（与对齐后的机器人位姿同系）；
- 对齐后的机器人全局位姿（10 Hz）；
- 类别与置信度。

**拿不到：**
- 物块 id、跨帧跟踪、速度、协方差、尺寸、历史轨迹；
- `camera2` 的坐标（未标定，只画框）；
- 与里程计做时间对齐的插值结果（只做了"里程计超过 0.25 s 未更新则丢帧"）。

---

## 五、应用建议（与决策层对接）

1. **全局物块表**：`WorldModel` 目前仅订阅状态/事件/场地，是接入点。订阅 `blocks_global`，
   自建物块表；因无 id，需按"同类 + 位置门限"做关联。文档实测门限可参考：
   0.6 m 内门限 0.12 m、1.2 m 内 0.18 m、2.5 m 内 0.30 m（实测跨帧散布 6–35 mm）。
2. **近距离行为**：避让、对准、"块在正前方多近"用 `blocks_camera`，无需坐标系变换。
3. **导航/位姿**：`odom_aligned` 提供与物块同系的机器人位姿；如需要车体系原始位姿，
   可直接订阅 `/Odometry`（`camera_init → body`）。不建议下游自行做 45° 换算。
4. **频率处理**：38 Hz 远高于决策 tick，缓存最新一帧即可，不要逐帧处理。
5. **最省事起步**：不做跨帧关联，直接用最新一帧做反应式决策（文档明确支持）。

---

## 六、使用边界（设计时必须按此假设）

- **有效检测距离 0.4–1.5 m**；2 m 处框仅约 18×18 px，检出率低。距离精度约 1.3%（阶段一实测），静止抖动 2 mm。
- **全局坐标只在单次 SLAM 会话内有效**：重启清零、跨会话不可比；机器人被搬动会导致地图断裂、
  全局坐标整体平移（实测 23 cm）。决策层不应依赖长期绝对坐标。
- 地平线以上像素解不出地面点：当前俯仰 10.53°、`cy=360`、`fy=634` 时，约 `v < 242 px` 无效。
- 物块高度未建模（框中心模式使距离系统性偏大，5 cm 物块约 +7.7%），只能当粗估计。
- 单相机：只用 `camera1`。
- 板端时钟不准（停在 2024-06），跨机对比时间戳时注意；同板内对齐不受影响。

---

## 七、本方集成前提

1. **消息定义**：`BlockDetectionArray` / `BlockGlobalArray` 定义在板卡的 `block_localizer` 包中，
   本仓库没有。C++ 订阅需在 `rescue_control` 内补一份**字段完全一致**的 `.msg`
   （字段一致则 md5 相同，可互通），或将 `block_localizer` 纳入本方构建环境。**不改动对方代码。**
2. **运行环境**：与本节点同 ROS master；板卡 `env.sh` 已同时 source `rescue_robot` 与 `slam_ws`。
3. **启动职责**：感知由板卡 `perception` 一键脚本拉起，本方只订阅，不负责启动。

上板验证（只读）：

```bash
rosmsg show block_localizer/BlockGlobalArray
rosmsg show block_localizer/BlockDetectionArray
rostopic echo -n1 /block_perception/blocks_global
rostopic hz /block_perception/blocks_global
```

---

## 八、文档矛盾与待确认事项

| 事项 | 说明 | 处理 |
|---|---|---|
| 类别 id | README.md 开头写"0/1/2/4"，其余各处均为 0/1/2/3 | 以 0/1/2/3 为准，建议向雷达侧确认 |
| 启动方式 | `start_system.sh` / `stack.sh` / `perception` 软链接三种写法并存 | 以板端 `perception` 为准 |
| 早期版本话题 | README.md 设计文档含 v2 跟踪与 `/block_localizer/blocks_json` | 不在交接范围，不接入 |
| 消息字段 | 未在板端实测核对 | 上板后按第七节命令确认 |

---

## 九、文件位置参考（板卡）

```
/home/cat/ROS/
├── my_project/use/        感知包源码（msg / config / launch / scripts）
├── slam_ws/               FAST-LIO、雷达驱动、block_localizer 编译产物
└── rescue_robot/          相机与 YOLO（本仓库部署副本）
```
