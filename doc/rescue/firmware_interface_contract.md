# 固件/实机通讯接口约定

> 版本：v0.2-draft ｜ 状态：待固件团队评审 ｜ 维护人：仿真侧 ｜ 更新日期：2026-10-25
> 配套文档：`doc/archive/rescue/sim_task_list.md`（仿真侧执行计划）

## 1. 范围与术语

### 1.1 两份契约

| 契约 | 边界 | 内容 | 变化频率 |
|---|---|---|---|
| **契约 A** | 上位机 ↔ 运行实体 | `/cmd_vel`、`/odom`、`/gripper/cmd`、TF、时序与失败语义 | 稳定，仿真/实机一致 |
| **契约 B** | mock ↔ 真实固件（HIL 时：仿真 ↔ 固件） | 算法职责边界、纯函数接口、轮系约定、串口协议 | 随固件实现细化 |

- **运行实体**：仿真中为 mock 固件节点；实机上为"固件桥接节点"（把串口帧转成 ROS 话题）。
- 契约 A 在仿真与实机中**完全一致**；mock 与真实固件只需满足契约 B 的语义，上位机代码无需感知实现差异。

### 1.2 路线背景

当前采用 **mock-first**：仿真侧按本约定实现 mock，先打通上位机与仿真闭环；后续以 HIL（真实 STM32 + 串口）替换 mock 的 I/O 后端，契约 A 不变。

### 1.3 术语

| 术语 | 含义 |
|---|---|
| 上位机 | 运行导航/比赛任务逻辑的 ROS 端 |
| 固件 | STM32 侧程序，负责运动学、里程计、轮速 PID、保护 |
| mock | 仿真侧的固件替身，语义上等价于固件 |
| backend | mock 的 I/O 实现层：`SimBackend`（仿真）或 `SerialBackend`（HIL） |
| HIL | 硬件在环：真实 STM32 与仿真世界交换传感器/执行器数据 |
| 轮序号 | 1/2/3，分别位于 θ = 0°/120°/240°（从机体 +x 逆时针） |

### 1.4 状态标记

- **TBD（提供方）**：值未确定，不得猜测；确定后在 §6 与 §10 同步更新。
- **暂定**：仿真侧提出的建议值，待固件团队确认后转为正式值。
- 本文件所有串口定义均标注"草案"，以固件团队评审通过为准。

## 2. 坐标系与单位

遵循 REP-103（坐标轴）与 REP-105（frame 体系）：

- `x` 向前、`y` 向左、`z` 向上；yaw 逆时针为正。
- 单位：长度 m，速度 m/s，角度 rad，角速度 rad/s，时间 s。配置中允许使用 deg，进入算法前统一转 rad。
- **控制速度接口**（`/cmd_vel`、串口 `CMD_VEL` / `CMD_VEL_TIME` / `CMD_MOVE` / `CMD_POSE`）统一采用上述轴向：`+x` 前、`+y` 左、俯视逆时针为正，与 `/block_perception/odom_aligned` 各轴同向；下位机已同步为同一约定，串口**直通、无轴交换**。仿真与实机一致。

| frame | 含义 | 发布者 |
|---|---|---|
| `world` | Gazebo 世界系（场地中心为原点），环境控制与裁判使用 | Gazebo（真值） |
| `odom` | 里程计原点（比赛/运行开始时清零） | 运行实体 |
| `base_footprint` | 机器人地面投影 | 运行实体 / robot_state_publisher |
| `base_link` | 机器人机身 | robot_state_publisher |
| `wheel_1_link`…`wheel_3_link` | 三轮 | robot_state_publisher |
| `lidar_link`、`imu_link`、`camera_link`… | 传感器（后期） | robot_state_publisher |
| `gripper_base_link`、`gripper_jaw_link` | 抓取/推运机构（后期） | robot_state_publisher |

TF 链：`odom → base_footprint → base_link → wheel/sensor/gripper`。**`world` 不是 TF 必需环节**：裁判与环境控制直接使用 Gazebo `ModelStates` 真值，不要求 `world→odom` 变换。

## 3. 契约 A（ROS 接口）

### 3.1 接口表

| 接口 | 类型 | 方向 | 频率 | frame | 说明 |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 上位机 → 运行实体 | 建议 20–50 Hz | — | `linear.x=vx`、`linear.y=vy`、`angular.z=ω`；轴向与 `/block_perception/odom_aligned` 一致（`+x` 前、`+y` 左）；其余字段必须为 0 |
| `/odom` | `nav_msgs/Odometry` | 运行实体 → 上位机 | 50 Hz | `header.frame_id=odom`，`child_frame_id=base_footprint` | 位姿与机体速度；时间戳使用 ROS 时间（仿真中为仿真时间） |
| `/joint_states` | `sensor_msgs/JointState` | 仿真内部（ros_control → mock） | 50 Hz | — | 轮位/轮速，充当 mock 的"编码器"；实机对应串口编码器数据 |
| TF `odom→base_footprint` | `tf2` | 运行实体 → 全网 | 50 Hz | — | 由运行实体发布 |
| TF `base_footprint→base_link→…` | `tf2` | `robot_state_publisher` | 随 `/joint_states` | — | 由 URDF 与关节状态派生 |
| `/firmware/reset_odometry`（proposed） | `std_srvs/Empty` | 上位机/环境控制 → 运行实体 | 事件触发 | — | 里程计位姿清零并立即发布一次 |
| `/gripper/cmd`（proposed） | `std_msgs/Float64` | 上位机 → 运行实体 | 事件触发，≤ 10 Hz | — | 归一化目标位置：`0.0`=全开、`1.0`=全闭；越界夹紧到 `[0,1]` |
| `/gripper/state`（proposed，可选） | `std_msgs/Float64` | 运行实体 → 上位机 | 50 Hz | — | 机构实际位置（区间同 `/gripper/cmd`）；舵机无反馈时回填最后目标值 |
| `/diagnostics`（proposed，可选） | `diagnostic_msgs/DiagnosticArray` | 运行实体 → 上位机 | 1 Hz | — | 看门狗、限幅、backend 状态 |

### 3.2 语义与失败处理

- **指令解释**：仅使用 `linear.x`、`linear.y`、`angular.z`；其余字段非零时报错并丢弃该消息。
- **坐标约定**：`/cmd_vel` 与串口速度指令同向直通——`+x` 前、`+y` 左、俯视逆时针为正，与 `/block_perception/odom_aligned` 各轴一致；上下位机均不做轴交换。
- **非法值**：`NaN/Inf` 一律丢弃并记录故障计数；连续 3 条非法消息按超时处理（三轮归零）。
- **限幅**：速度与加速度限幅由运行实体执行（数值见 §6，TBD）。
- **看门狗**：超过 `watchdog_timeout`（建议 0.2–0.3 s，暂定）未收到合法 `/cmd_vel` → 三轮目标速度归零；收到下一条合法指令后恢复。
- **里程计**：使用**实测轮速**（仿真取 `/joint_states`，实机取编码器）做正解与积分；仅在启动或收到 `/firmware/reset_odometry` 时清零；发布连续、不跳变。
- **时间**：仿真全程 `use_sim_time=true`；消息时间戳取 `rospy.Time.now()`。HIL 下仿真时间与墙钟的映射方式见 §7（TBD）。
- **多发布者**：`env_controller` 在场景重置前会向 `/cmd_vel` 连发 4 次零速（现有行为）。所有发布者必须发布完整 Twist；运行实体对"最后收到的合法指令"生效。
- **机构指令**：`/gripper/cmd` 为**事件型**指令，不是周期流；运行实体保持最后合法目标位置，不因超时归零。失联动作暂定"保持"（`grip_lost_action=hold`），若改为"失联张开"须同步更新 §6 与 §9。
- **机构限幅**：目标位置夹紧到 `[0,1]`；速率与力矩限制由运行实体执行（实机为舵机行程时间与堵转保护，仿真为关节 effort/velocity 限幅），数值见 §6。
- **规则约束**：机构只允许**贴地推/围**——目标全程不离地、不放到车体上（`doc/rescue/rules.md` §4 禁止机械臂抓取、禁止把目标放在机器人上）。接口不提供抬起/吸附语义，上位机不得下发此类动作。
- **机构重置**：场景重置时 `/gripper/cmd` 回到全开 `0.0`，避免闭合框条卡住目标或影响复位流程。
- **裁判不使用 `/odom`**：裁判的机器人区域判定来自 Gazebo `ModelStates` 真值；`/odom` 只服务于上位机逻辑。

### 3.3 重置时序（建议）

1. 上位机停止发送或发送零速；
2. `env_controller` 重置场景（现有流程，含零速广播）；
3. 调用 `/firmware/reset_odometry`；
4. 机器人放回出发区（由环境控制/生成流程完成）；
5. 等待下一条合法 `/cmd_vel`，看门狗重新计时。

## 4. 契约 B（算法边界）

### 4.1 职责矩阵

| 职责 | 上位机 | 仿真侧（mock） | 固件 |
|---|---|---|---|
| 产生 `/cmd_vel` | ✔ | — | — |
| 逆运动学（vx,vy,ω → 三轮速度） | — | ✔（同一套算法） | ✔ |
| 速度/加速度限幅 | — | ✔（与固件同参数） | ✔ |
| 轮速闭环 PID | — | 不实现（Gazebo 速度接口视为理想电机） | ✔ |
| 编码器解码 | — | 直接读 `/joint_states`（可选量化） | ✔ |
| 正运动学 + 里程计积分 | — | ✔（同一套算法） | ✔ |
| 看门狗 / 急停 / 状态机 | — | ✔（同语义） | ✔ |
| 产生 `/gripper/cmd` | ✔ | — | — |
| 机构目标位置限幅 | — | ✔（与固件同参数） | ✔ |
| 机构位置伺服 / 堵转保护 | — | 不实现（Gazebo 位置控制器视为理想伺服） | ✔（实机） |
| 机器人物理、场景、传感器仿真 | — | ✔ | — |
| 串口协议实现 | — | HIL 后端 | ✔ |

说明：mock 的目标是验证**逻辑与接口**，不追求电机电流环/通信延迟的保真；这些由 HIL 验证。

### 4.2 C 接口草案（供固件团队实现，纯函数、无 HAL 依赖）

```c
/* 纯函数接口草案：不包含任何 HAL/CMSIS/RTOS 头文件，可在 PC 上编译与单元测试 */

typedef struct {
    float vx;   /* m/s，机体 +x（前） */
    float vy;   /* m/s，机体 +y（左） */
    float wz;   /* rad/s，逆时针为正 */
} omni_cmd_t;

typedef struct {
    float wheel_rad_s[3];   /* 轮角速度，rad/s，按轮 1/2/3 顺序 */
} omni_wheel_t;

typedef struct {
    float x;     /* m */
    float y;     /* m */
    float yaw;   /* rad，[-pi, pi) */
} omni_pose_t;

/* 参数由调用方传入（与 config/robot.yaml 同源），库内不硬编码 */
typedef struct {
    float wheel_radius;        /* R, m */
    float wheel_ring_radius;   /* L, m */
    float wheel_angle_rad[3];  /* theta_i, rad */
    float wheel_sign[3];       /* 电机/编码器正方向修正，取 +1 或 -1 */
} omni_params_t;

void omni_inverse(const omni_params_t *p, const omni_cmd_t *cmd, omni_wheel_t *out);
void omni_forward(const omni_params_t *p, const omni_wheel_t *meas, omni_cmd_t *out);
void omni_odom_step(omni_pose_t *pose, const omni_cmd_t *meas, float dt);
```

要求：

1. 上述函数不 include 任何 HAL/CMSIS/FreeRTOS 头，不访问全局硬件状态；
2. 在 x86 上用 CMake/gcc 可编译并运行单元测试；
3. 限幅、看门狗、状态机可放在 `omni_inverse` 外层，但**必须与 mock 使用同一组限幅参数**。

### 4.3 轮序号与符号

| 轮 | 方位角 θᵢ（从 +x 逆时针） | 驱动方向（单位向量） |
|---|---|---|
| 1 | −60.6° | (+0.871, +0.491)（+y 偏 +x） |
| 2 | 180° | (0, −1)（−y 切向） |
| 3 | +60.6° | (−0.871, +0.491)（+y 偏 −x） |

- 正轮速 = 沿上表驱动方向滚动。
- 安装角来自 CAD 装配（`src/rescue_sim/rescue_bot_1/robot.urdf`，w1=−60.6°、w2=180°、w3=+60.6°）；此布局三轮相隔 120°，轮位半径 L=112 mm、轮半径 R=35 mm。
- 装配后电机正转、编码器计数方向可能与定义相反，通过 `wheel_sign[3]`（±1）修正：

```
wheel_rad_s[i] = wheel_sign[i] * u_i / R
```

`wheel_sign` 为 **TBD（固件+机械，装配标定）**。

### 4.4 编码器语义

- 编码器计数 → 轮角：`wheel_angle_rad = 2π × counts / (CPR × gear_ratio)`。
- `CPR` 与 `gear_ratio` 为 TBD（固件/电气）。
- 仿真中 `/joint_states` 的关节位置/速度视为理想编码器；可选按分辨率量化、加噪声（默认关闭）。

### 4.5 抓取/推运机构（舵机）语义

- **位置语义**：接口使用归一化位置 `q ∈ [0,1]`，`0.0`=全开、`1.0`=全闭；上位机不感知舵机 PWM（约 500–2500 µs）或具体角度。
- **映射**：`angle = angle_open + q · (angle_close − angle_open)`，`angle_open/angle_close` 与行程见 §6（TBD）。
- **限幅与速率**：运行实体按 `grip_max_rate`（归一化/秒，等价于 `grip_travel_time`）限制变化率；仿真用关节 velocity 限幅实现，实机用舵机行程时间与力矩保护。
- **保持行为**：无新指令时保持最后目标位置，不参与 `/cmd_vel` 看门狗。
- **规则约束**：仅贴地推/围，不提供抬起/吸附语义；目标是否离地由 Gazebo 真值判定，不需要额外接口。

```c
/* 纯函数：归一化目标 -> 本周期可执行位置（限幅 + 速率限制） */
float gripper_step(float q_cmd, float q_prev, float rate, float dt);
```

## 5. 三轮全向运动学

### 5.1 几何

- 三轮沿圆周均布（各相隔 120°），第 i 个轮接触点方位角 `θᵢ`，距中心距离 `L = 112 mm`（轮位半径）。
- 轮轴沿径向，**驱动方向沿切向**：`tᵢ = (−sinθᵢ, cosθᵢ)`。
- 轮半径 `R = 35 mm`；轮缘线速度 `uᵢ`，轮角速度 `uᵢ / R`。
- 安装角来自 CAD 装配：θ₁=−60.6°、θ₂=180°、θ₃=+60.6°。

### 5.2 逆运动学

```
uᵢ = −sinθᵢ · vx + cosθᵢ · vy + L · ω
```

取 CAD 安装角 θ = −60.6° / 180° / +60.6°：

| 轮 | uᵢ |
|---|---|
| 1 | `+0.871·vx + 0.491·vy + L·ω` |
| 2 | `−1.0·vy + L·ω` |
| 3 | `−0.871·vx + 0.491·vy + L·ω` |

矩阵形式 `u = J · [vx, vy, ω]ᵀ`：

```
J = [+0.871   +0.491   L]
    [ 0.000   −1.000   L]
    [−0.871   +0.491   L]
```

### 5.3 正运动学

```
vx = (+0.5739·u1 + 0.0000·u2 − 0.5739·u3)
vy = (+0.3354·u1 − 0.6707·u2 + 0.3354·u3)
ω  = (+0.3354·u1 + 0.3293·u2 + 0.3354·u3) / L
```

### 5.4 里程计积分

用实测轮速做正解得到 `vx, vy, ω`，按 REP-103 积分：

```
x  ← x + (vx·cosψ − vy·sinψ)·dt
y  ← y + (vx·sinψ + vy·cosψ)·dt
ψ  ← wrap_to_pi(ψ + ω·dt)
```

- `dt` 来自控制/发布周期，建议与里程计发布周期一致（50 Hz）。
- 角度统一归一化到 `[-π, π)`。
- 里程计原点在启动/复位时清零；不做 `world→odom` 变换。

### 5.5 公式自检用例（CAD 参数：R=0.035 m, L=0.112 m）

| 指令 | 期望轮速 |
|---|---|
| `vx=0, vy=0, ω=0.5` | 三轮同速 `u = 0.5·L = 0.056` m/s |
| `vx=0.2, vy=0, ω=0` | `u1=+0.174`、`u2=0`、`u3=−0.174` m/s |
| `vx=0, vy=0.2, ω=0` | `u1=+0.098`、`u2=−0.200`、`u3=+0.098` m/s |

## 6. 参数表

| 符号 | 含义 | 值 | 单位 | 状态 | 提供方 |
|---|---|---|---|---|---|
| R | 轮半径 | TBD | m | 待测 | 机械组 |
| L | 轮位半径（中心到轮滚动线） | TBD | m | 待测 | 机械组 |
| θ₁–θ₃ | 三轮安装角 | −60.6 / 180 / +60.6 | ° | CAD 实测 | 机械组 |
| wheel_sign[3] | 电机/编码器方向修正 | TBD | ±1 | 装配标定 | 固件 + 机械 |
| gear_ratio | 减速比 | TBD | — | 待定 | 固件 / 电气 |
| CPR | 编码器线数（每转计数） | TBD | counts/rev | 待定 | 固件 / 电气 |
| max_wheel_rpm | 最大轮速 | TBD | rpm | 待定 | 固件 / 电气 |
| max_accel | 最大轮加速度 | TBD | rad/s² | 待定 | 固件 |
| cmd_rate | `/cmd_vel` 建议频率 | 20–50 | Hz | 暂定 | 仿真侧 |
| odom_rate | `/odom` 发布频率 | 50 | Hz | 暂定 | 仿真侧 |
| watchdog_timeout | 指令超时停车 | 0.2–0.3 | s | 暂定 | 双方 |
| serial_baud | 串口波特率 | TBD | bps | 待定 | 固件 |
| serial_format | 串口数据位/校验/停止位 | TBD（建议 8N1） | — | 待定 | 固件 |
| hil_sensor_rate | HIL 编码器/IMU 帧率 | TBD（建议 200） | Hz | 暂定 | 双方 |
| mu_drive | Gazebo 驱动方向摩擦 | 1.0 | — | 暂定，需标定 | 仿真侧 |
| mu_lateral | Gazebo 轮轴方向摩擦 | 0.05 | — | 暂定，需标定 | 仿真侧 |
| grip_open | 机构全开位置 | 0.0 | 归一化 | 暂定 | 双方 |
| grip_close | 机构全闭位置 | 1.0 | 归一化 | 暂定 | 双方 |
| grip_angle_open/close | 全开/全闭对应舵机角度 | TBD | rad | 待测 | 机械 / 固件 |
| grip_travel_time | 全行程时间 | TBD | s | 待测 | 机械 / 固件 |
| grip_max_torque | 舵机力矩上限 | TBD | N·m | 待测 | 电气 / 机械 |
| grip_max_rate | 目标位置变化率 | TBD | 1/s | 待测 | 双方 |
| grip_cmd_rate | `/gripper/cmd` 频率 | 事件触发，≤ 10 | Hz | 暂定 | 仿真侧 |
| grip_state_rate | `/gripper/state` 频率 | 50 | Hz | 暂定 | 仿真侧 |
| grip_lost_action | 指令失联动作 | hold（保持） | — | 暂定 | 双方 |

## 7. 串口协议草案（待固件团队确认）

### 7.1 物理层与帧格式

- UART，**波特率/电平/双工方式 TBD**；建议数据格式 8N1。
- 帧结构（小端）：

| 偏移 | 字段 | 长度 | 说明 |
|---|---|---|---|
| 0 | `0xAA` | 1 | 帧头 1 |
| 1 | `0x55` | 1 | 帧头 2 |
| 2 | `LEN` | 1 | 负载长度（0–255） |
| 3 | `TYPE` | 1 | 消息类型 |
| 4 | `SEQ` | 1 | 序号，回绕 |
| 5 … 5+LEN−1 | `PAYLOAD` | LEN | 负载 |
| 5+LEN … 6+LEN | `CRC16` | 2 | 小端；覆盖 `LEN` 至负载末尾 |

- CRC16-CCITT（多项式 0x1021，初值 0xFFFF）**草案，待确认**。
- 多字节字段一律小端。未在本文档定义的 TYPE 一律丢弃。

### 7.2 P1：实机正常运行（上位机 ↔ 固件）

| TYPE | 名称 | 方向 | 频率 | 负载草案 |
|---|---|---|---|---|
| 0x01 | `SET_VELOCITY` | 上位机 → 固件 | 50 Hz | `int16 vx_mm_s, int16 vy_mm_s, int16 wz_mrad_s`（6 B） |
| 0x02 | `TELEMETRY` | 固件 → 上位机 | 100 Hz | `int32 x_mm, int32 y_mm, int16 yaw_mrad, int16 wheel_rpm[3], uint16 status`（16 B） |
| 0x03 | `HEARTBEAT` | 双向 | 10 Hz | `uint8 counter, uint8 state`（2 B） |
| 0x04 | `ESTOP` | 上位机 → 固件 | 事件 | 空负载；固件立即断使能 |
| 0x05 | `ACK/NACK` | 双向 | 事件 | `uint8 acked_type, uint8 code`（2 B） |
| 0x06 | `SET_GRIPPER` | 上位机 → 固件 | 事件，≤ 10 Hz | `uint16 target_milli`（0–1000，`0`=全开、`1000`=全闭）（2 B） |
| 0x07 | `GRIPPER_STATE` | 固件 → 上位机 | 50 Hz | `uint16 target_milli, uint16 actual_milli, uint8 status`（5 B；无反馈时 `actual` 回填 `target`） |

### 7.3 P2：HIL 扩展（仿真 ↔ 固件）

| TYPE | 名称 | 方向 | 频率 | 负载草案 |
|---|---|---|---|---|
| 0x10 | `SIM_ENCODER` | 仿真 → 固件 | 200 Hz（TBD） | `int32 counts[3]`（12 B） |
| 0x11 | `SIM_IMU` | 仿真 → 固件 | 200 Hz（TBD） | `int16 acc_mg[3], int16 gyro_mrad_s[3]`（12 B） |
| 0x12 | `ACTUATOR` | 固件 → 仿真 | 200 Hz（TBD） | `int16 pwm[3]` 或 `int16 rpm[3]`（6 B，待定语义） |
| 0x13 | `SYNC`（可选） | 仿真 → 固件 | 每步 | `uint32 sim_time_us`（4 B），用于 lockstep |
| 0x14 | `GRIPPER_ACTUATOR` | 固件 → 仿真 | 事件，≤ 10 Hz | `uint16 target_milli`（2 B），语义同 §7.2 `SET_GRIPPER` |
| 0x15 | `SIM_GRIPPER_STATE` | 仿真 → 固件 | 50 Hz | `uint16 actual_milli, uint8 status`（3 B）；舵机无反馈时可不使用（TBD） |

### 7.4 超时与错误处理（草案）

- 固件连续 `watchdog_timeout` 未收到 `SET_VELOCITY` → 三轮归零；`ESTOP` 优先于其他消息。
- 机构：未收到 `SET_GRIPPER` 不触发超时动作，保持最后目标位置（`grip_lost_action=hold`，TBD）。
- CRC 错误/长度非法/未知 TYPE：丢弃并计数；连续错误超过阈值进入安全状态（阈值 TBD）。
- 序号跳变：仅记录丢帧统计，不阻塞控制。
- HIL：仿真端超过约定时间未收到 `ACTUATOR` → 视为断链，停止发送编码器帧并保持最后安全状态。

## 8. 版本与变更流程

- 版本号：`v0.x`（草案期）；正式后按语义化版本：破坏性变更升 major，兼容性新增升 minor。
- **双端评审**：契约 A 改动需仿真侧 + 上位机确认；契约 B/串口改动需仿真侧 + 固件团队确认。
- 每个 TBD 关闭时必须附证据（数据手册、实测值或装配标定记录），同步更新 §6 与 §10。
- mock 与固件实现均须通过 §9 的同一套接口验收；任一实现不通过则视为契约未达成。
- 变更记录：

| 版本 | 日期 | 变更 | 参与方 |
|---|---|---|---|
| v0.1-draft | 2026-10-24 | 初版：契约 A/B、运动学公式、串口草案、TBD 清单 | 仿真侧 |
| v0.2-draft | 2026-10-25 | 新增抓取机构（舵机）契约：`/gripper/cmd`、`/gripper/state`、`gripper_step`、P1/P2 帧、参数与验收 | 仿真侧 |

## 9. 验收准则

| 项目 | 方法 | 通过标准 |
|---|---|---|
| 运动学自检 | 纯旋转、纯前进、纯横移、组合指令 | 轮速方向与 §5.5 一致 |
| 逆/正解往返 | 随机指令 → 逆解 → 正解 | 相对误差 < 1e-6 |
| 阶跃响应 | 施加 `vx/vy/ω` 阶跃并保持 2 s | 位移/航向方向正确，稳态误差 < 5% |
| 看门狗 | 停止发布 `/cmd_vel` | 超时后 ≤ 20% 容差内停转 |
| 里程计精度 | 5 m 复合路径对比 Gazebo 真值 | 位置误差 < 5%，航向误差 < 5°（暂定） |
| 串口解析 | 构造合法/非法帧 | CRC、长度、序号处理符合 §7.4 |
| mock/固件等价 | 相同指令序列对比轮速与里程计输出 | 方向一致，量值误差 < 5%（暂定） |
| 机构开合 | 全开→全闭→全开指令 | 到位时间在 `grip_travel_time` 容差内，不越限位 |
| 推行目标 | 全闭后以 `/cmd_vel` 推行 ≥ 1 m | 目标随动、不离地、无穿透/弹飞 |
| HIL 联调 | 真实 STM32 接入 | 启动顺序、心跳、急停、断链保护、10 分钟连续运行通过 |

## 10. 附录：TBD 清单

| 编号 | 参数/项 | 提供方 | 使用位置 | 状态 |
|---|---|---|---|---|
| T-01 | 轮径 R | 机械组 | §5/§6、URDF、控制器 | 未关闭 |
| T-02 | 轮位半径 L | 机械组 | §5/§6、URDF | 未关闭 |
| T-03 | 安装角复核 | 机械组 | §4.3/§6 | ✓ 已关闭（CAD 实测：−60.6/180/+60.6°） |
| T-04 | 符号表 `wheel_sign[3]` | 固件 + 机械 | §4.3、mock/固件 | 未关闭 |
| T-05 | 减速比 | 固件 / 电气 | §4.4/§6 | 未关闭 |
| T-06 | 编码器 CPR | 固件 / 电气 | §4.4/§6 | 未关闭 |
| T-07 | 最大轮速/加速度 | 固件 | §3.2/§6 | 未关闭 |
| T-08 | 看门狗阈值确认 | 双方 | §3.2/§6 | 暂定 |
| T-09 | 串口物理参数 | 固件 | §7.1/§6 | 未关闭 |
| T-10 | 串口帧格式与 CRC | 固件 | §7 | 草案待确认 |
| T-11 | P1/P2 消息定稿 | 固件 | §7.2/§7.3 | 草案待确认 |
| T-12 | HIL 帧率与时间同步 | 双方 | §7.3/§7.4 | 未关闭 |
| T-13 | 传感器型号与外参 | 硬件/感知组 | 任务列表 T7 | 未关闭 |
| T-14 | 验收容差（里程计/等价性） | 双方 | §9 | 暂定 |
| T-15 | 机构几何与开合方式（转轴、行程） | 机械组 | §4.5、任务列表 T9 | 未关闭 |
| T-16 | `/gripper/cmd` 语义与串口帧定稿 | 双方 | §3.1/§7.2 | 草案待确认 |
| T-17 | 舵机力矩、行程时间、失联动作 | 固件 / 机械 | §4.5/§6 | 未关闭 |
| T-18 | 规则解释：夹持但贴地推行是否合规 | 队内 + 赛事方 | 任务列表 T9 | 未关闭 |
