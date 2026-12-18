# 坐标系梳理：感知对齐、场地系与流程三对位（只读调研）

> 日期：2026-12-06
> 状态：**只读调研，未修改任何代码**。板卡当时不可达（`ping 10.178.197.112` 无路由），
> 本文依据仓库内交接文档、本地源码、最近一次实车日志与操作手口述整理。
> 目的：先把“到底有几个坐标系、谁定义、谁在用”讲清楚，后续改动以本文为准。

---

## 0. 一句话结论

1. **感知侧只定义了两条坐标链**：FAST-LIO 的 `/Odometry`（`camera_init → body`），以及在它基础上整体旋转
   `-45°` 得到的 `odom_aligned` / `blocks_global`。感知侧**没有场地系**，也不知道红/蓝安全区在哪。
2. **2026-12-06 已核对板卡源码 + 实车日志**：`odom_aligned` 的 `+x` 是上电时相机光轴；
   实车相机与底盘同向，雷达/IMU 斜装约 **45.5°**，因此：
   - 地图 `+x` = **上电时底盘车头方向**；
   - `odom_aligned` 报出的 yaw 是**雷达 yaw**，**底盘 yaw = odom yaw + 45.5°**；
   - 流程三之前把 `odom yaw` 当底盘 yaw 用，位置整体少转了 **45.5°**。
3. 流程三目前把三件互相独立的事混进了 `flow3_map_rotation_deg` 一个参数：
   - 场地系 → 地图系的旋转（由出发点位置和摆放朝向决定）；
   - 雷达/相机相对底盘的安装角；
   - 出发点摆放误差。
   一个角度不可能同时修好位置和朝向，还会把两者绑死。
4. “朝向对了、位置飞出场地”是几何必然：`map_rotation_deg=90` 是把整条路线**绕出发点**逆时针转 90°。
   1 号出发点到对位点的半径约 **1.27 m**，转 90° 后 map 目标从 `(1.15, -0.54)` 变成 `(0.54, 1.15)`；
   若 map 与场地系大致同向，对应场地系约 `(-0.76, 2.45)`，已经越过 `y=1.5 m` 的围栏约 **0.95 m**。
   这与“差点飞出去、被障碍物卡住”的现场描述一致。
5. **已修复**：底盘/雷达 yaw 分开（`chassis_yaw_offset_deg = 45.5`），流程三的规划、绝对朝向、
   平移换轴、`select_target`/`ApproachBlock` 的 map 换算都改用底盘 yaw；修复记录见第 13 节。
   下一步**不要继续调 `flow3_map_rotation_deg`**，先按第 8 节核对实际场地/摆放朝向。

---

## 1. 坐标系总表

| 代号 | 名称 | `+x` / `+y` | 原点 | 谁定义 / 谁发布 | 主要使用者 |
|---|---|---|---|---|---|
| **F** | 场地系 | 东 / 北（图面上右 / 上） | 场地中心 | 规则图纸，**没有节点发布** | 流程三路线规划（`field_layout.cpp`） |
| **C** | 底盘系 | 车头 / 车左 | 底盘参考点（轮系中心） | 下位机 / `cmd_vel` 契约 | 轮子、下位机、串口桥 |
| **B** | 雷达/IMU 体系（FAST-LIO `body`） | 雷达前向 / 左 | IMU/雷达光心 | FAST-LIO `/Odometry` 的 `child_frame_id` | 感知、`blocks_global`、`odom_aligned` |
| **W0** | SLAM 世界系（`camera_init`） | 上电时与 B 对齐 | SLAM 启动时机器人位置 | FAST-LIO `/Odometry` 的 `header.frame_id` | FAST-LIO 点云、轨迹 |
| **M** | 感知对齐地图系（`camera_aligned` / `odom_aligned`） | **上电时相机光轴** / 相机左 | 同 W0 | `block_perception` | 决策层全部位姿/位置 |
| **A** | 相机系（`blocks_camera`） | 相机光轴 / 相机左 | 相机光心（投影到地面） | `block_perception` | 视觉伺服、近端选择 |
| **G** | 物块全局坐标（`blocks_global`） | 数值同 M | 同 M | `block_perception` | 当前决策层**没有订阅** |
| **T** | 任务系 / 上电系（建议） | 上电车头 / 车左，yaw=0 | 上电时机器人位置 | 操作手约定（“上电就是 0 0 0”） | 尚未实现，见第 9 节 |

### 1.1 关系图

```
场地系 F（东/北，场地中心）
   │  摆放：未知的平移 + 旋转（由出发区和车头朝向决定）
   ▼
底盘系 C（车头 +x，左 +y） ── 固定安装角 γ ──► 雷达/IMU 系 B（FAST-LIO body）
   │                                                │
   │ cmd_vel 轴                                     │ /Odometry：camera_init → body
   ▼                                                ▼
轮子 / 下位机                            SLAM 世界系 W0（camera_init，上电时 = B）
                                                    │ R(odom_yaw_offset_deg = -45°)
                                                    ▼
                                        地图系 M（camera_aligned / odom_aligned）
                                                    │ camera_yaw / pitch / offset
                                                    ▼
                                          相机系 A（blocks_camera）
```

> 注意：图中的 `γ` 是**待测量**的固定安装角（雷达/IMU 相对底盘，左正）。
> 交接文档默认 `γ=0`（把 FAST-LIO body 当成车体）；操作手口述“雷达斜装了 45°”则 `γ≈±45°`。
> 这两种模型在第 7 节分别列出，第 8 节给出一次测量就能判定的方法。

---

## 2. 每个坐标系的精确定义

### 2.1 场地系 F

来自 `doc/rescue/rules.md` 与场地图纸（`doc/rescue/images/field_top_view.png`）：

- 场地 3000×3000 mm，中心为原点；`+x` 东、`+y` 北、逆时针为正。
- 红色安全区在北侧中央，蓝色在南侧中央。
- 红色：物资放置区在西（左），伤员放置区在东（右）；蓝色相反。
- 出发区 1–4 分别在西北、东北、西南、东南四角，中心距相邻两边各约 200 mm，
  即约 `(∓1.30, ±1.30)`。
- 安全区外廓 `x∈[-0.33, 0.33]`，入口 `|y|=1.14`，后缘 `|y|=1.50`；
  物资/伤员半区中心 `x=±0.15`。

**关键：F 只存在于图纸和规划代码里，没有任何节点发布它，也没有任何传感器直接测它。**

### 2.2 底盘系 C

- `+x` 车头，`+y` 车左，`+z` 上，yaw 逆时针为正（ROS REP-103）。
- `/cmd_vel`、串口 `CMD_VEL` / `CMD_VEL_TIME` / `CMD_MOVE` / `CMD_POSE` 的轴向都按这个约定，
  下位机**直通、不做轴交换**（`doc/rescue/firmware_interface_contract.md` 第 2 节）。
- 这是“车头正前方”的物理参考，也是操作手摆放机器人时能直接看到的系。

### 2.3 雷达/IMU 体系 B（FAST-LIO `body`）

- `/Odometry`：`header.frame_id = camera_init`，`child_frame_id = body`，10 Hz。
- 雷达平装，roll/pitch 在 ±0.5° 内；yaw 安装角文档没有单独列出。
- 交接文档把 `body` 直接称为“车体”，并说 `camera_yaw_deg` 是“光轴相对车体前向”；
  操作手则说“雷达斜装了 45°，需要转回来”。**这两句话只能靠实测统一**。

### 2.4 SLAM 世界系 W0（`camera_init`）

- FAST-LIO 启动时建立，原点 = 启动瞬间机器人位置；姿态做重力对齐，yaw 取启动时的 IMU 航向。
- 只在**单次 SLAM 会话**内有效；重启清零；机器人被搬动会让地图断裂、全局坐标整体平移
  （交接文档实测 23 cm）。
- 因此“上电 0 0 0”严格来说应表述为“**SLAM 启动那一刻** 0 0 0”。

### 2.5 地图系 M（`camera_aligned` / `odom_aligned`）

`block_perception` 在 W0 上做一次**绕原点整体旋转**：

```text
yaw_M     = yaw_odom + odom_yaw_offset_deg
p_M       = R(odom_yaw_offset_deg) · p_odom
odom_yaw_offset_deg = -45.0
```

- 结果：`M +x = 上电时相机光轴`；`M +y = 相机左`。
- 原点和 W0 相同 = SLAM 启动位置。
- **`odom_aligned` 报出的 yaw 是 B（雷达/IMU）的 yaw，不是相机 yaw，也不一定是底盘 yaw。**
- 启动瞬间，B 在 M 中的 yaw 恒为约 **-45°**（这是由变换本身决定的，与机器人实际朝哪无关）：
  实测四元数 `z=-0.382, w=0.924 → yaw≈-45°`，与文档一致。
- 这条“恒为 -45°”很重要：**`initialYaw()` 几乎不携带任何“机器人实际朝哪”的信息**，
  它只是相机安装角在 map 里的像。流程三把它当成“上电时车头朝向”来用，是当前设计最大的隐患之一。

### 2.6 相机系 A（`blocks_camera`）

- `BlockDetection.forward_m` / `left_m` 的注释是“相机系 x / y”；
  `bearing_deg` 是“相对光轴的方位角，**图像右侧为正**”。
- 像素 → 地面落点的解算里，`ψ = 机体航向 + 相机偏航`；相对输出时相当于 `ψ = camera_yaw`。
- 符号陷阱：
  - `bearing_deg`（消息字段）：**右正**；
  - 节点内部 `bearing_rad = atan2(left_m, forward_m)`：**左正**；
  - `VisionServoCharge` 用内部值加 `servo_yaw_offset_deg` 转到“车体系”。
- `camera_yaw_deg = 45.5°`（左正），`camera_pitch_deg = 10.53°`，`camera_height_m = 0.15`。

### 2.7 物块全局坐标 G（`blocks_global`）

- 数值在 M 系；但 `header.frame_id` 写的是 `camera_init`（W0）。
- 这是一个**消息头与数值不一致**的点，使用时不要被 `frame_id` 误导。
- 当前决策层只订阅 `blocks_camera`，没有订阅 `blocks_global`；远端目标的 map 坐标是
  决策层自己用 `blocks_camera + odom` 重算的（见 4.2）。

### 2.8 任务系 T（建议引入，尚未实现）

操作手口述的“上电那一刻位置 0 0 0、车头 0°”可以精确化为：

- 原点 = SLAM 启动瞬间机器人位置；
- `+x` = 启动瞬间**底盘**车头方向；
- 启动瞬间 yaw = 0。

在 T 里，流程三只需要两个量：**出发点在 F 中的位姿**、**T 与 F 的旋转关系**。
它不依赖相机/雷达安装角，前提是“上电车头方向”和“出发点朝向”被明确固定。
这是第 9 节推荐的统一口径。

---

## 3. 变换公式与未知量

统一符号（角度全部左正 / 逆时针为正）：

| 符号 | 含义 | 已知/未知 |
|---|---|---|
| `θ_BM0` | 启动瞬间 B 在 M 中的 yaw | `initialYaw()`，实测约 `-45°`，几乎恒定 |
| `β` | 相机光轴相对 B 的 yaw（左正） | 文档 `camera_yaw_deg = +45.5°` |
| `γ` | B 相对 C 的 yaw（左正，`B = C + γ`） | **未知，必须实测** |
| `θ_CF0` | 出发点处底盘在 F 中的 yaw | 假设值：1 号 `-45°`、2 号 `-135°`、3 号 `+45°`、4 号 `+135°` |
| `θ_MF` | M 的 `+x` 在 F 中的方向（场地→地图旋转） | 未知，由摆放决定 |
| `Δθ0` | 实际摆放朝向与假设 `θ_CF0` 的差 | 未知 |

### 3.1 恒等式

启动瞬间，M 的 `+x` 被定义为相机光轴，因此：

```text
θ_BM0 + β = 0        →        θ_BM0 = -β ≈ -45.5°
θ_CM0 = θ_BM0 - γ             （底盘在 M 中的启动 yaw）
θ_MF  = θ_CF0 - θ_CM0 = θ_CF0 - θ_BM0 + γ
```

> 前提：FAST-LIO 启动时把位姿初始化为单位阵（实测 `/Odometry` 的 rpy 约 0）。
> 若以后改成磁力计或外部航向初始化，`θ_BM0` 不再恒定，本节结论要重算。
> 另外 `camera_yaw_deg=45.5` 与 `odom_yaw_offset_deg=-45.0` 有 0.5° 的取整差，
> 启动时 `M +x` 可能残留 +0.5° 的偏差，属小量，先记录不补偿。

### 3.2 当前流程三公式

`field_layout.cpp`：

```text
map_yaw_world = start.yaw - start_body_map_yaw - map_rotation
              = θ_CF0_assumed - θ_BM0 - ψ
```

与真实值相比：

```text
θ_MF_actual - θ_MF_code = γ + Δθ0 + ψ
```

结论：

- **`γ`（雷达/底盘安装角）只影响位置，不影响最终车头朝向。**
  原因：规划器和航向控制器用的是同一个 B yaw，`γ` 在“世界→地图”和“地图→底盘”两次变换里抵消。
- **`Δθ0`（摆放朝向误差）同时影响位置和朝向，且影响量相同。**
- **`ψ`（`flow3_map_rotation_deg`）同时把位置和朝向旋转 `ψ`。**

### 3.3 航向控制链

`TransportToSafeZone` 的旋转/最终朝向阶段把 **`odom.yaw`（B）** 驱动到 `entry_yaw_map`：

```text
底盘在 M 中的 yaw = odom.yaw - γ
底盘在 F 中的 yaw = θ_MF_actual + entry_yaw_map - γ
                  = θ_entry_F + Δθ0 + ψ
```

所以：

- 若只是 `γ` 错，**位置会转，朝向仍然对**；
- 若只是 `Δθ0` 错，**位置和朝向一起错同样的角度**；
- 若只是 `ψ` 错，**位置和朝向一起转 `ψ`**。
- 位置旋转量和朝向旋转量都由 `(γ + Δθ0 + ψ)` 决定；`γ` 只在朝向里被抵消，在位置里不会。

### 3.4 平移控制链

`kTranslate` 用 `odom.yaw` 把 map 误差转到车体：

```cpp
ex_b =  cos(odom.yaw) * ex + sin(odom.yaw) * ey;
ey_b = -sin(odom.yaw) * ex + cos(odom.yaw) * ey;
publish(vx, vy, 0.0);
```

正确的换轴应当用**底盘** yaw（`odom.yaw - γ`）。若 `γ≠0`，下发的车体速度方向会整体偏 `γ`。
位置闭环最终仍会把误差压到 0，但**轨迹会画弧/斜着走**，这也会加重“轨迹不对”的观感。
这也是“旋转和平移分离”之后仍然需要检查的一项。

---

## 4. 决策层各节点实际用了哪些坐标

### 4.1 WorldModel

```cpp
// world_model.cpp
initial_yaw_ = 第一帧 odom 的 yaw;     // = θ_BM0，约 -45°
odom_.yaw    = 每帧 yaw;               // B 的 yaw
odom_.x/y    = 每帧位置;               // M 系位置
```

注意：`initialYaw()` 是**决策节点收到第一帧 odom 时**的 yaw，不是 SLAM 启动瞬间；
如果先起 SLAM、再挪车、再起决策，这个值就不代表出发点姿态。流程三把它当“上电姿态”用，
需要保证启动顺序（先摆车 → 再起感知 → 再起决策）。

### 4.2 SelectTarget / SearchForTarget

```cpp
// select_target.cpp
map_x = odom.x + cos(yaw)*forward - sin(yaw)*left;
map_y = odom.y + sin(yaw)*forward + cos(yaw)*left;
```

这里把 `(forward, left)` 当成“车体系”向量，用 `odom.yaw` 转到 map。
**2026-12-06 已确认**：板卡 `block_geometry.py` 的 `_solve_ray()` 以 `yaw=0` 求落点，
`forward_m/left_m` 是**相机系**；实车相机与底盘同向、雷达斜装 45.5°。
因此正确的旋转角是 **底盘 yaw = `odom.yaw + 45.5°`**，旧代码少了一个安装角，
远端目标的 map 坐标整体偏 45.5°（近端 FineAlign 用图像闭环，掩盖了这个问题）。
**已修复**：`findBestTarget()` 改用 `WorldModel::chassisYaw()`。

### 4.3 VisionServoCharge（流程一）

- 用内部 `bearing_rad = atan2(left, forward)`（左正，相机系）加 `servo_yaw_offset_deg` 得到“车体系”方位，
  再转 `wz`。
- 相对转向、航向保持、自转累积都只用到 odom yaw 的**变化量**，安装角会抵消。
- 所以流程一/二对 `γ` 不敏感，只有绝对朝向和绝对位置（流程三）敏感。

### 4.4 TransportToSafeZone（流程三）

| 阶段 | 用到的量 | 受哪个未知量影响 |
|---|---|---|
| `kPlan` | `spawn_id` / `safe_zone` / `target_class` / `initialChassisYaw` / `map_rotation` | `γ + Δθ0 + ψ`（位置） |
| `kTranslate` | `odom.x/y` + `chassisYaw()` 转车体 | 位置受 `γ+Δθ0+ψ`；速度方向受 `γ` |
| `kRotateToEntry` | `chassisYaw()` → `entry_yaw_map` | `Δθ0 + ψ`（朝向）；`γ` 抵消 |
| `kPush` | 沿 `entry_yaw_map` 的 odom 位移 | 同朝向 |

### 4.5 近端相关节点

`near_align_node.py`、`frame_gate_node.py`、`PostEncloseTurn` 全部只处理**像素/图像坐标**，
不参与 map/场地变换，本文的旋转问题不影响它们。

---

## 5. 场地系 F 的几何与摆放假设

### 5.1 出发点位姿（`field_layout.cpp`）

| 出发点 | 场地系位置 | 假设朝向 | 说明 |
|---|---|---|---|
| 1 西北 | `(-1.30, 1.30)` | `-45°`（东南，朝场地中心） | 当前测试用的点 |
| 2 东北 | `(1.30, 1.30)` | `-135°`（西南） | |
| 3 西南 | `(-1.30, -1.30)` | `+45°`（东北） | |
| 4 东南 | `(1.30, -1.30)` | `+135°`（西北） | |

“车头朝向场地中心”不是规则硬性要求，而是 `doc/rescue/bt_manual_test.md` 的操作约定
（“车头大致对准场地中心即可”）。**如果实际摆放不是这个朝向，`Δθ0` 会直接进入路线。**

### 5.2 地图原点与场地原点的关系

- M 的原点是 **SLAM 启动时的机器人位置**，不是场地中心。
- 规划器默认“机器人正好站在出发区中心 `(-1.30, 1.30)`”。
- 实际摆放偏 10 cm，整条路线就整体平移 10 cm；**没有任何场地标志物反馈来纠正**。
- 实际摆放朝向偏 10°，整条路线就整体旋转 10°，位置和朝向一起偏。

这是“坐标算得不对”的另一个独立来源，和安装角问题叠加在一起。

---

## 6. 流程三当前算法与 90° 补偿的数值后果

### 6.1 1 号 / 红方 / 物资（material）的标称路线

| 点 | 场地系 F | 无补偿时 map M（假设 `θ_MF=0`） |
|---|---|---|
| 对位点 | `(-0.15, 0.76)` | `(1.15, -0.54)` |
| 推入终点 | `(-0.15, 1.11)` | `(1.15, -0.19)` |
| 入口朝向 | `+90°`（向北） | `+90°` |
| 出发点到对位点 | 半径 `1.27 m`，方向 `-25.2°` | 同左 |

### 6.2 加 `flow3_map_rotation_deg = 90` 之后

map 目标被逆时针转 90°：

| 点 | map M | 若 `θ_MF=0`，对应场地系 F |
|---|---|---|
| 对位点 | `(0.54, 1.15)` | `(-0.76, 2.45)` |
| 推入终点 | `(0.19, 1.15)` | `(-1.11, 2.45)` |
| 入口朝向 | `180°` | 底盘朝向 `180°`（向南） |

`y=2.45` 比场地北边界 `1.5` 还远 **0.95 m**。即使 `θ_MF` 实际是 ±45°，这个点也落在
场地外侧或红线边缘（见下表）：

| 实际 `θ_MF` | 对位点物理位置（F） | 是否在场地内 |
|---|---|---|
| `0°` | `(-0.76, 2.45)` | 否（北侧场外） |
| `-45°` | `(-0.10, 1.73)` | 否（安全区后方） |
| `+45°` | `(-1.73, 2.50)` | 否（西北场外） |

**结论：`map_rotation_deg` 转的是“绕出发点”的路线，不是“绕场地中心”的场地系。**
出发点在角落，任何大角度旋转都会把对位点甩出 3×3 m 的场地。这解释了现场现象。

### 6.3 为什么“朝向对了，位置却不对”

位置和朝向的误差来源不同：

| 误差来源 | 对位置的影响 | 对朝向的影响 |
|---|---|---|
| `γ`（雷达安装角） | 旋转 `γ` | **无**（两次变换抵消） |
| `Δθ0`（摆放朝向） | 旋转 `Δθ0` | 旋转 `Δθ0` |
| `ψ`（`map_rotation`） | 旋转 `ψ` | 旋转 `ψ` |
| 出发点位置偏 | 平移 | 无 |
| 安全区半区 x 符号错 | 横向镜像/平移 | 无 |

所以：

- 如果现场“位置本来大致对、只是半区左右错，朝向错约 90°”，那么**位置误差不是 90° 旋转**；
  用 `ψ=90°` 修朝向，必然把位置转飞。事实也如此。
- 如果“位置和朝向都错 90°”，那么 `ψ=90°` 应该同时修好两者；但现场是“朝向好了、位置飞了”，
  说明**至少存在两个独立误差**（例如半区 x 符号 + 朝向 90°，或摆放平移 + `γ`）。
- 因此，**不能再用一个标量补偿同时代理位置和朝向**。

### 6.4 关于“红方右侧”的可能原因（待日志确认）

1. 半区 `x` 符号：红方物资应在西 `x=-0.15`；若规划/地图的 x 方向反了，就会落到东 `+0.15`。
2. 安全区整体被旋转 90°/180°：由 `θ_MF` 错误或场地摆放方向导致。
3. 出发点位置/朝向假设错误：整条路线平移/旋转。
4. `blocks_camera` 的相机安装角未应用（4.2），远端物块 map 坐标有 45° 偏差，
   但这一项主要影响“去抓哪个块”，不直接决定安全区对位点。

没有当时的 `plan` 日志，不能在这四条里下定论；第 8 节的测量可以逐条排除。

---

## 7. 安装模型：已确认是“相机=底盘、雷达斜装”

### 结论

- 相机与底盘基本同向；FAST-LIO 的 `body`（雷达/IMU）相对底盘斜装约 `+45.5°`。
- 启动时：B（雷达）在 M 中 yaw ≈ `-45°`；**底盘**在 M 中 yaw ≈ `0°`。
- 因此 **底盘 yaw = `odom.yaw + 45.5°`**；`odom_aligned` 的 yaw 不能当车头朝向。
- 地图 `+x` = 上电时相机/底盘朝向；世界→地图旋转应使用**底盘**的上电 yaw（≈0），
  而不是 `initialYaw()`（≈-45°）。

### 板上源码证据

- `block_geometry.py`：`_solve_ray()` 固定 `yaw=0` 求落点，`forward_m/left_m` 是**相机系**；
  `estimate_one()` 用 `robot_yaw + camera_yaw` 和相机安装偏移转到全局。
- `block_perception_node.py`：`map_pose()` 只做 `odom_yaw_offset_deg=-45°` 的整体旋转；
  `odom_aligned` 的 yaw 就是 `odom yaw - 45°`，即 FAST-LIO body 的 yaw。
- 板卡 `perception.yaml`：`camera_yaw_deg: 45.5`（光轴相对 body，左正）、`odom_yaw_offset_deg: -45.0`。

### 实车日志证据（2026-12-06 最近一次运行）

```text
[DriveStraightYawHold:departure] start: yaw0=-43.24 deg pos=(0.01, 0.01) ...
[DriveStraightYawHold:departure] departure done: 0.78 m ... final yaw error -0.06 deg
[VisionServoCharge:charge] start: ... start=(0.76, -0.06, -43.0 deg)
```

- 车在 `cmd_vel vx>0` 直行 0.78 m 后，map 位移是 `(0.75, -0.07)`，方向约 **-5.3°**；
- 同期 odom yaw 保持 **-43.2°**；
- 若 odom yaw 就是车头，位移应沿 -43°；实际沿约 -5°，说明 **车头/控制轴 ≈ odom yaw + 38~45°**。
  这与 `camera_yaw_deg=45.5` 和“雷达斜装”的口述一致（差值来自减速带打滑与标定取整）。

### 仍需现场核对

上面的 45.5° 是**标称值**；实车可能因安装/标定在 38~45.5° 之间。用第 8.2/8.6 节测一次，
把 `chassis_yaw_offset_deg` 调到实测值即可，不需要改代码。

> 注意：`bearing_deg` 在消息里是**右正**。如果物块在车头正前方、结果显示 `-45`，
> 说明相机在底盘右侧 45°，对应符号相反。

---

## 8. 下一步测量方案（只读/现场，不改代码）

按顺序做，全部记录到一张表里。

### 8.1 台架测量（机器人断电，卷尺/量角器/俯视照片）

1. 量出**雷达/IMU 的 `+x`** 与**底盘车头**的夹角 `γ`（左正）。记录符号。
2. 量出**相机光轴**与**底盘车头**的夹角（左正）。记录符号。
3. 量出相机/雷达相对底盘的位置偏移（水平 2–3 cm 量级，流程三可先忽略）。

验收：`相机-底盘 ≈ β - γ`，与 8.2 的实测应一致（±3° 内）。

### 8.2 静止读相机方位（起感知栈后，机器人不动）

物块放在车头正前方 0.8 m：

```bash
rostopic echo -n1 /block_perception/blocks_camera
```

记录 `bearing_deg`、`forward_m`、`left_m`，推断相机-底盘夹角，判定模型 A/B。

### 8.3 静止读 odom_aligned

```bash
rostopic echo -n1 /block_perception/odom_aligned
```

记录 `pose.position.x/y`（应≈0,0）和 `pose.orientation` 的 yaw（应≈-45°）。
**注意：这个 -45° 是 B 的 yaw，不是车头 yaw**；模型 B 下车头在 M 中是 0°。

### 8.4 读 blocks_global 并与卷尺对比

把物块放在车头正前方、卷尺量出 `d`：

```bash
rostopic echo -n1 /block_perception/blocks_global
```

- 若物块在车头正前方、相机与底盘同向，`blocks_global` 的 `(x,y)` 应≈`(d,0)` 加上机器人 map 位置；
- 若相机在底盘左侧 45°，应≈`(d·cos45, d·sin45)`。
- 这一步同时验证 `blocks_global` 是否真的在 M 系、以及它的 `frame_id` 是否可忽略。

### 8.5 出发点实际位姿（关键）

把车放到 1 号出发区，车头按操作约定朝向场地中心：

1. 用卷尺量出车中心到场地两条边的距离，得到实际 `(x0,y0)`；
2. 用地面胶带/激光线量出车头与场地边的夹角，得到实际 `θ0`；
3. 读 `rostopic echo -n1 /block_perception/odom_aligned`，记录 `θ_BM0`；
4. 计算 `θ_MF_actual = θ0 - θ_BM0 + γ`，与规划日志里的 `start_yaw_map` / `rot` 对比。

如果 `θ_MF_actual` 与规划值差很多（≥10°），**先修这个**，不要动 `flow3_map_rotation_deg`。

### 8.6 平移方向验证（低速、架空或空旷）

发一段低速纯 `+x` 或纯 `+y`（例如 0.1 m/s，0.3 m），读 odom 位移方向：

```bash
rostopic echo /block_perception/odom_aligned/pose/pose/position
```

- 纯 `+x` 若在 M 中走出 45° 斜线，说明 `cmd_vel` 轴与 M 轴差 `γ`，对应模型 B；
- 若走直线，说明 `cmd_vel` 轴与 M 轴一致，`γ` 在该方向上为 0 或已被下位机补偿。

### 8.7 记录表模板

| 量 | 实测 | 备注 |
|---|---|---|
| 雷达-底盘 `γ` | | 左正 |
| 相机-底盘 | | 左正；与 `β-γ` 对照 |
| `θ_BM0`（odom_aligned 启动 yaw） | | 预期 ≈ -45° |
| `bearing_deg`（物块在车头正前） | | 右正 |
| `blocks_global`（物块在车头正前 d） | | 与 `(d,0)` / `(d·cos, d·sin)` 对照 |
| 出发点实际 `(x0,y0)` | | 卷尺 |
| 出发点实际 `θ0` | | 量角器/胶带 |
| `θ_MF_actual` | | 由上式算 |
| 规划日志 `stage` / `yaw` / `rot` | | 同一次运行 |

---

## 9. 修改建议（2026-12-06 已按此实施）

> 本节原则保留；具体落地记录见第 13 节。核心变化：
> 绝对朝向和 map↔车体换轴统一用 `chassisYaw() = odom.yaw + chassis_yaw_offset`；
> 规划器使用 `initialChassisYaw()`（≈0），不再使用雷达 `initialYaw()`（≈-45°）。

### 9.1 原则

1. **位置和朝向分开**：`flow3_map_rotation_deg` 这种“整条路线旋转”的参数只能用于
   “场地系整体摆放旋转”，不能用来修“朝向差 90°”。朝向差只改 `entry_yaw`。
2. **统一到一个显式的场地→地图变换** `T_MF`（旋转 + 平移），由出发点位姿和实测安装角计算；
   不要让每个节点各自用 `odom.yaw` 猜。
3. **绝对朝向一律用底盘 yaw**：在 `WorldModel` 增加 `chassisYaw()`（= `odom.yaw` 按实测 `γ` 修正），
   所有“转到某个绝对角度”和“map 误差转车体速度”的地方都用它。
   相对转向（自转、航向保持、搜索步进）保持现状，不受影响。
4. **不要把 `initialYaw()` 当成车头朝向**：它只是 B 的启动 yaw，几乎恒为 `-β`。
   如果要用“上电 0 0 0”的口径，显式引入任务系 T（2.8），并记录上电时底盘朝向。
5. **出发点位姿参数化**：把 `(x0, y0, θ0)` 从硬编码的出发区中心改成可配置/可实测的量，
   启动时打印实际使用的值；有条件时用场地标志物（围栏/安全区）做一次校正。
6. **先验证 `blocks_camera` 的坐标系**：如果 `forward/left` 是相机系，
   `select_target` 的 map 换算必须补 `β`（或改用 `blocks_global`）。

### 9.2 建议的落地顺序

1. 完成第 8 节测量，填表，判定模型 A/B；
2. 在 `WorldModel` 加一个 `FrameModel`（参数：`β`、`γ`、出发点位姿、`θ_MF`），先只做日志，
   把 `stage` / `entry_yaw` 在 F 和 M 两套坐标同时打印出来，与实车对照；
3. 确认日志数值与实车一致后，再改 `field_layout.cpp` 的变换和 `TransportToSafeZone` 的
   `chassisYaw` / `kTranslate`；
4. 最后再考虑是否需要保留 `flow3_map_rotation_deg`（建议先置 0，或改名为
   `flow3_field_rotation_deg` 并明确旋转中心是**场地中心**）。

### 9.3 短期安全措施（不改代码也能做）

- 把 `flow3_map_rotation_deg` **先改回 0** 再测试，观察“朝向差多少、位置差多少”，
  用数据而不是猜测来定方向；
- 测试时把对位点先改近（例如 `flow3_stage_distance` 减小），避免车直接冲出场；
- 记录每次运行的 `plan` 日志和实际停车点（卷尺量），建立“计划 vs 实际”表。

---

## 10. 证据与出处

| 内容 | 出处 |
|---|---|
| `odom_aligned` 变换公式、`-45°`、`+x=相机光轴` | `doc/lidar/INTERFACE_EXTRACTION.md:40-63`；`doc/lidar/README.md:404-425, 490-500` |
| `camera_yaw_deg=45.5`、`camera_pitch=10.53`、`camera_height=0.15` | `doc/lidar/HANDOVER.md:115-126`；`doc/lidar/LAUNCH_MANUAL.md:316-319` |
| `blocks_camera` / `blocks_global` 字段与 frame | `doc/lidar/HANDOVER.md:43-79`；`doc/lidar/INTERFACE_EXTRACTION.md:65-101` |
| 三个位姿话题（`/Odometry`、`_lidar`、`_base`） | `doc/lidar/README.md:459-474` |
| “雷达平装、roll/pitch ±0.5°” | `doc/lidar/README.md:461-474` |
| 场地几何、红/蓝、出发区 | `doc/rescue/rules.md:20-37`；`doc/rescue/images/field_top_view.png` |
| 出发点朝向约定“车头大致对准中心” | `doc/rescue/bt_manual_test.md:88` |
| 出发区到中心约 1.9 m | `doc/rescue/bt_manual_test.md:139` |
| 流程三规划公式 | `src/rescue_control/src/decision/field_layout.cpp:91-136` |
| `TransportToSafeZone` 的 plan/translate/rotate | `src/rescue_control/src/bt_nodes/transport_safe_zone.cpp:314-494` |
| `initialYaw` 捕获逻辑 | `src/rescue_control/src/decision/world_model.cpp:34-63` |
| `select_target` 的 map 换算 | `src/rescue_control/src/bt_nodes/select_target.cpp:37-72` |
| `servo_yaw_offset_deg` 默认 0、标定方法 | `src/rescue_control/launch/decision.launch:73`；`doc/rescue/bt_manual_test.md:96-98` |
| `flow3_map_rotation_deg` 默认 90 | `src/rescue_control/launch/decision.launch:168` |

---

## 11. 待确认问题清单

已确认（2026-12-06）：

1. **雷达/IMU 与底盘夹角 `γ`**：标称 **+45.5°**（`camera_yaw_deg`）；实车可能 38~45.5°，用 `chassis_yaw_offset_deg` 微调。
2. **相机与底盘夹角**：**≈0°**（相机与底盘同向）。
3. **`odom_aligned` 的 yaw**：是**雷达/IMU（body）**的 yaw，不是底盘 yaw。
4. **`blocks_camera.forward/left`**：**相机系**（`_solve_ray` 以 `yaw=0` 求落点）。
7. **板卡 `servo_yaw_offset_deg`**：**0.0**（板卡 `decision.launch` 实测）。
8. **板卡 `perception.yaml`**：`camera_yaw_deg=45.5`、`odom_yaw_offset_deg=-45.0`（实测）。
9. **`blocks_global`**：数值在 M 系，`header.frame_id=camera_init` 只是历史遗留（源码确认）。

仍需现场确认：

5. **测试时 `spawn_id` 实际是几？车实际放在哪个角、车头朝哪？**（8.5 + 板卡 `field_status`）
6. **测试时安全区是红/蓝？红方物资区在物理场地的哪一侧？**（现场确认）
10. **流程三失败时实际停车点的 map 坐标和场地坐标各是多少？**（下次运行必须记录）
11. **`flow3_map_rotation_deg=90` 是否就是实际场地/摆放旋转？** 下次运行看
    `plan: start_chassis_yaw_map=... rot=90 -> stage=...`，并用卷尺量实际停车点；
    如果位置还差固定角度，优先调 `chassis_yaw_offset_deg` 或出发点朝向，不要继续叠加 `rot`。

---

## 12. 附：符号与常见坑

- 所有角度默认**左正 / 逆时针为正**；消息字段 `bearing_deg` 是**右正**，两者符号相反。
- `R(θ) = [[cosθ, -sinθ], [sinθ, cosθ]]`（逆时针）。
- `p_M = R(-θ_MF) · (p_F - p_start_F)`；反变换 `p_F = p_start_F + R(θ_MF) · p_M`。
- `odom_aligned`：`p_M = R(-45°) p_odom`，`yaw_M = yaw_odom - 45°`；不是 `+45°`。
- `blocks_global` 的 `header.frame_id` 是 `camera_init`，但数值是 M 系，**不要按 frame_id 去 tf lookup**。
- `initialYaw()` ≈ `-45°` 是常数，不是“车头朝向”；不要用它推断机器人面向场地的哪个方向。
- 地图原点在机器人上电位置，不在场地中心；摆放误差会整体平移/旋转路线，且没有反馈。
- 旋转整条路线要绕**场地中心**或直接重算 `T_MF`；绕出发点旋转会把角落附近的点甩出场外。

---

## 13. 2026-12-06 修复记录

### 13.1 根因

流程三把 **雷达/IMU 的 yaw** 当成了**底盘车头 yaw**：

```text
odom_aligned 的 +x = 上电相机光轴 = 上电底盘朝向
odom_aligned 的 yaw = 雷达 yaw = 底盘 yaw - 45.5°
```

- 规划器用 `initialYaw()`（≈-45°）当“上电底盘 yaw”，导致 `map_yaw_world` 多加了 45.5°，
  整条路线的**位置**绕出发点少转 45.5°；
- 绝对朝向目标也直接下发给 `odom.yaw`，少减了 45.5°；
- `kTranslate` 用 `odom.yaw` 做 map→车体换轴，速度方向整体偏 45.5°，轨迹斜/画弧；
- `select_target`/`ApproachBlock` 用 `odom.yaw` 把相机系 `forward/left` 转到 map，远端目标偏 45.5°。

之前加的 `flow3_map_rotation_deg=90` 实际承担了“场地/摆放相对上电朝向旋转 90°”的标定；
它把航向修对了，但位置里的 45.5° 没修，所以出现“角度对、位置飞”。

### 13.2 代码改动

| 文件 | 改动 |
|---|---|
| `world_model.h/.cpp` | 新增 `chassis_yaw_offset_`、`setChassisYawOffset()`、`chassisYaw()`、`initialChassisYaw()` |
| `decision_node.cpp` | 新增参数 `chassis_yaw_offset_deg`（默认 45.5），启动时写入 WorldModel，并打印 |
| `field_layout.h/.cpp` | 参数改名为 `start_chassis_map_yaw`；公式不变，但传底盘 yaw |
| `transport_safe_zone.h/.cpp` | `kPlan` 传 `initialChassisYaw()`；旋转/最终朝向/推进/交接用 `chassisYaw()`；平移换轴用 `chassisYaw()` |
| `select_target.cpp` | `findBestTarget()` 用 `chassisYaw()` 把相机系检测转到 map |
| `approach_block.cpp` | `targetInBody()` / 检测刷新用 `chassisYaw()` |
| `decision.launch`（主机） | 新增 `chassis_yaw_offset_deg=45.5` 的 arg/param |

板卡 `decision.launch` **未改动**：节点默认值 45.5 生效，`flow3_map_rotation_deg` 保留 90.0。

### 13.3 同一组输入下的变化（1 号 / 红 / 物资）

| 量 | 修复前 | 修复后 |
|---|---|---|
| `start_*_yaw_map` | `-45.0°`（雷达） | `+0.5°`（底盘） |
| `map_yaw_world`（rot=90） | `-90°` | `-135.5°` |
| `stage` map | `(0.539, 1.150)` | 约 `(-0.43, 1.20)` |
| 平移换轴 | `odom.yaw` | `chassisYaw = odom.yaw + 45.5°` |
| 朝向目标（odom） | `-180°` | 约 `-180.5°`（物理车头基本不变） |
| 物理对位点 | 偏 45.5° | 回到 `(-0.15, 0.76)`（前提：场地/摆放就是 90° 标定） |

> 朝向的物理行为基本不变（两次 45.5° 误差在朝向里抵消）；变的是**位置**和**速度方向**。
> 这正是这次现场“角度对了、位置不对”的原因。

### 13.4 下次运行的验证点

1. 启动日志应出现：

   ```text
   [decision] chassis yaw offset=45.5 deg ...
   ```

2. `plan` 日志应变成：

   ```text
   plan: ... start_chassis_yaw_map=0.5 deg rot=90.0 deg -> stage=(-0.43, 1.20) ...
   ```

   （具体数值随 `initialYaw` 的实际值略有浮动。）

3. `translate` 日志里的 `cmd=(vx, vy)` 应让车沿 map 误差方向直线走，不再明显斜 45°。
4. 用卷尺量实际停车点，与 `stage` 在场地系的位置对照：
   - 若位置还差一个**固定角度**：先调 `chassis_yaw_offset_deg`（实测值），不要继续加 `rot`；
   - 若安全区整体相对出发点转了：调 `flow3_map_rotation_deg`（它同时转位置和朝向）。
5. `servo_yaw_offset_deg` 保持 **0**：相机与底盘同向，视觉伺服的相机系方位就是底盘方位。
