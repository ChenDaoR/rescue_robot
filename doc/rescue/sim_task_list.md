# 仿真侧任务列表

> 状态：维护中 ｜ 维护人：仿真侧 ｜ 配套文档：`doc/rescue/firmware_interface_contract.md`（接口约定，v0.1-draft）

## 1. 目标与范围

### 1.1 路线决策

- **不做完整 SITL 固件编译**：固件移植到 PC 的成本主要在固件侧的 HAL/RTOS 适配，收益与赛程不匹配。
- **采用 mock-first**：仿真侧实现固件替身节点（mock），按接口约定执行三轮全向的运动学、里程计、限幅与看门狗，使上位机与仿真环境先形成闭环。
- **后续接 HIL**：用串口后端替换 mock 的 I/O 层，由真实 STM32 执行算法；契约 A 保持不变，仅替换契约 B 的实现方。

### 1.2 职责边界

| 角色 | 负责 | 交付物 |
|---|---|---|
| 仿真侧（本人） | 世界/模型/URDF、ros_control、mock 固件、参数单一来源、测试、HIL 桥、文档 | 本任务列表、接口约定、仿真资产与测试 |
| 固件团队 | STM32 运动学/里程计/轮速 PID/保护逻辑、串口协议实现 | 参数值、帧实现、HIL 端 |
| 机械组 | SolidWorks 装配、质量属性、轮系几何与安装 | 装配模型、轮径/轮位半径/安装角 |
| 上位机团队 | 导航与比赛任务逻辑 | 仅依赖契约 A（`/cmd_vel`、`/odom`） |

### 1.3 交接物

- 仿真侧 → 固件团队：本任务列表 + 接口约定（契约 B、串口协议草案、TBD 参数清单）。
- 固件团队 → 仿真侧：轮径、轮位半径、符号表、减速比、编码器 CPR、限幅、串口参数；协议帧实现；HIL 设备与联调时间。
- 共同验收：接口约定 §9 的验收准则。

## 2. 现状与差距

| 能力 | 现状 | 差距 |
|---|---|---|
| 静态场地（world/models） | 已完成：`worlds/rescue_field.world`、`models/` | — |
| 裁判 / 环境控制 / rqt | 已完成：`referee_node`、`env_controller`、`rqt_referee` | — |
| 机器人（差速） | `urdf/rescue_bot.urdf` + `libgazebo_ros_diff_drive`，`/cmd_vel`、`/odom` 可用 | 非最终底盘（三轮全向） |
| 三轮全向模型 | 无 | T1 |
| ros_control 速度接口 | 无（差速插件直驱） | T2 |
| mock 固件替身 | 无 | T3 |
| 参数单一来源 | 无（散落在 URDF/launch/代码） | T4 |
| 自动化测试 | 裁判逻辑已有纯 Python 单测 | 运动学/里程计/看门狗测试（T6） |
| 传感器 | 无 | T7（后期） |
| 抓取/推运机构（舵机方框） | 无 | T9（后期，依赖机构定稿与规则确认） |
| HIL | 无 | T8（后期） |

## 3. 阶段总览

| 阶段 | 目标 | 主要任务 | 退出标准 | 依赖 |
|---|---|---|---|---|
| M0 基线 | 确认现有环境可跑 | 冒烟 `arena.launch` / `demo.launch` | 裁判与场景正常 | — |
| M1 全向模型 | 三轮全向进入 Gazebo | T1 | 模型生成、三轮独立可控、TF 正确 | 机械参数 |
| M2 ros_control | 速度接口替代黑盒插件 | T2 | 速度指令驱动三轮、`/joint_states` 正常 | T1 |
| M3 mock 固件 | `/cmd_vel`→`/odom` 闭环 | T3、T4 | 单测通过、闭环运动正确 | T1/T2、接口约定 |
| M4 集成 | 并入 arena 全流程 | T5 | 整场运行、裁判不受影响、重置正确 | T1–T4 |
| M5 测试验收 | 形成可回归的验收矩阵 | T6 | §5 矩阵全部通过 | T3 |
| M6 传感器 | 雷达/IMU/相机可用 | T7 | 话题/帧/频率符合约定 | 硬件选型 |
| M7 HIL | 真实固件接入仿真 | T8 | 接口约定 §9 HIL 检查表通过 | 固件协议、硬件 |
| M8 抓取机构 | 舵机方框启闭进入仿真 | T9 | 机构可启闭、能贴地推行目标、不违反规则语义 | T1/T2、机构定稿 |

## 4. 详细任务

### T1 三轮全向模型（SolidWorks → URDF）

**动作**

1. 用 sw2urdf 导出 SolidWorks 装配到临时目录；只保留需要相对运动的部件：底盘固定件合并为一个刚体，螺丝、垫片、装饰件不导出。
2. 定义结构：`base_footprint` → `base_link`；3 个轮 link 用 `continuous` 关节，**关节轴沿径向**，link 原点在轮心，三轮朝向统一（建议驱动方向对齐同一局部轴）。
3. `visual` 使用导出 mesh；**`collision` 全部改为简化几何**（轮 = 圆柱，底盘 = 简化盒/凸包）。
4. 全向轮近似：每轮各向异性摩擦，驱动方向 `mu≈1.0`，轮轴方向 `mu2≈0.05`，`fdir1` 指向切向驱动方向（随各轮 120° 安装角旋转）。
5. 每个轮关节加 `<transmission>`（VelocityJointInterface）；关节 `<limit>` 用电机真实限值（值见接口约定 §6，TBD 项先留空）。
6. 新增文件 `urdf/rescue_bot_omni.urdf`（或 `.xacro`）与 `meshes/`；**不覆盖**现有差速 `rescue_bot.urdf`。

**验收**：`gz sdf -p` 转换通过；Gazebo 生成不穿地；RViz 中 TF 树正确；三轮单独给定速度时转向与符号表一致。

**依赖**：机械组装配与质量属性；轮径 R、轮位半径 L、安装角、符号（接口约定 §6）。

**涉及文件**：`src/rescue_sim/urdf/rescue_bot_omni.urdf`、`src/rescue_sim/meshes/`、`config/robot.yaml`（T4）。

### T2 ros_control 速度接口

**动作**

1. 在新 URDF 中加入 `gazebo_ros_control` 插件，声明三轮速度接口的 `transmission`。
2. 新增 `config/controllers.yaml`：三轮使用一个 `JointGroupVelocityController`（或三个 `JointVelocityController`），并提供 `joint_state_controller`。
3. launch 中启动 `controller_manager` 与 controller spawner；确认 `/joint_states` 发布轮位/轮速。

**验收**：发布一轮 `Float64MultiArray`（3 个轮速）→ 三轮按符号表转动；`/joint_states` 频率稳定；关节限幅生效。

**依赖**：T1。

**涉及文件**：`config/controllers.yaml`、`urdf/rescue_bot_omni.urdf`、`launch/arena.launch`（在 T5 接入）。

### T3 mock 固件替身

**动作**

1. `src/rescue_sim/omni_kinematics.py`：纯函数实现逆解、正解、里程计积分（不 import rospy，便于单测）。
2. `src/rescue_sim/mock_firmware.py`：ROS 节点。订阅 `/cmd_vel`；逆解 → 限幅 → 发布三轮速度指令；订阅 `/joint_states` 作为"编码器"；正解 + 积分 → 发布 `/odom` 与 TF `odom→base_footprint`；实现看门狗（建议 0.2–0.3 s，待定）、NaN/Inf 防护与输出限幅。
3. `src/rescue_sim/firmware_backend.py`：I/O 抽象。`SimBackend` 使用 ros_control 话题与 `/joint_states`；预留 `SerialBackend`（T8）。
4. `scripts/mock_firmware` 薄入口（导入 `rescue_sim.mock_firmware.main`）；`launch/mock_firmware.launch`。
5. 可选增强（默认关闭）：按编码器分辨率量化轮位、轮速加噪声，用于测试固件的滤波逻辑。

**验收**：运动学与看门狗单测通过；Gazebo 中 `vx/vy/ω` 指令产生对应运动；超时后三轮停转；`/odom` 与 Gazebo 真值满足 §5 指标。

**依赖**：T1、T2；接口约定 §3–§5。

**涉及文件**：`src/rescue_sim/omni_kinematics.py`、`mock_firmware.py`、`firmware_backend.py`、`scripts/mock_firmware`、`launch/mock_firmware.launch`、`config/robot.yaml`。

### T4 参数单一来源

**动作**

1. 新增 `config/robot.yaml`：轮径 R、轮位半径 L、三轮安装角、符号表、最大轮速/加速度、控制与发布频率、看门狗阈值。
2. mock 与控制器配置引用同一份文件；URDF 通过 xacro 变量或生成脚本与该文件保持一致。
3. 增加一致性测试：从 URDF/生成结果与 `robot.yaml` 读取常量，断言一致。

**验收**：修改 `robot.yaml` 后，一致性测试能检出 URDF/代码中的旧值；代码中不存在重复硬编码参数。

**依赖**：T1、T3。

**涉及文件**：`config/robot.yaml`、`urdf/`、`src/rescue_sim/test/`。

### T5 集成到现有仿真

**动作**

1. `arena.launch` 的 `robot_description` 切换到新全向 URDF；加入 mock 节点（`launch/mock_firmware.launch`）。
2. **spawn 模型名保持 `rescue_bot` 不变**：`config/match.yaml` 的 `robot.model_name` 与裁判的 `ModelStates` 判定均依赖此名。
3. 从新 URDF 中移除 `libgazebo_ros_diff_drive`，避免与 mock 重复发布 `/odom` 与 TF。
4. 重置流程：沿用 `env_controller` 的零速停车行为，并调用 `/firmware/reset_odometry`（proposed，接口约定 §3）复位里程计。
5. `robot_motion.launch` 二选一：保留为差速试验台（在文档中标注 legacy），或同步升级为全向 mock 演示。

**验收**：`roslaunch rescue_sim arena.launch gui:=false` 完整运行；裁判计分、场景重置不受影响；TF 无重复发布者；重置后机器人停止且 `/odom` 归零。

**依赖**：T1–T4。

**涉及文件**：`launch/arena.launch`、`launch/mock_firmware.launch`、`launch/robot_motion.launch`、可选 `src/rescue_sim/env_controller.py`。

### T6 测试与验收

**动作**

1. `test/test_omni_kinematics.py`：纯旋转（三轮同速 `Lω/R`）、纯前进（`u1=0`、`u2<0`、`u3>0`）、纯横移、组合运动；逆解→正解往返误差。
2. `test/test_odometry.py`：合成轮速积分、闭合路径、角度归一化（±π）。
3. `test/test_watchdog.py`：`/cmd_vel` 超时停车、NaN/Inf 指令拒绝。
4. 场景脚本：纯横移（`vx=0, vy=0.2`）→ 世界位移沿机身 +y；原地旋转 → 航向变化正确；5 m 复合路径对比 Gazebo 真值。
5. backend 切换一致性：mock 与外部实现（未来固件/串口）在同一指令序列下输出等价。

**验收**：见 §5 验收矩阵。

**依赖**：T3。

**涉及文件**：`src/rescue_sim/test/`。

### T7 传感器接入（后期）

**动作**

1. 激光雷达：URDF 挂载 link + `<sensor type="ray">` + `libgazebo_ros_laser`（或 GPU 版），发布 `/scan`；FOV、分辨率、量程、频率按型号（TBD）。
2. IMU：`<sensor type="imu">` + `libgazebo_ros_imu`，发布 `/imu/data`。
3. 相机：`camera` 或 `depth` 传感器 + 对应插件，发布图像/深度/点云话题。
4. 建立传感器外参（相对 `base_link` 的位姿）、frame 命名与 RViz 配置；评估噪声参数。

**验收**：各话题频率与 frame 符合约定；RViz 可视化正常；TF 无断链；数据可用于后续避障/识别。

**依赖**：硬件选型与外参（接口约定 §6 TBD）。

**涉及文件**：`urdf/`、`config/`、`launch/`、`rviz/`（新建）。

### T8 HIL（后期）

**动作**

1. 实现 `SerialBackend`：按接口约定 §7 编解码 P2 帧（编码器/IMU 注入、执行器回读）。
2. 统计延迟、丢帧、抖动；明确仿真时间与墙钟的映射。
3. 安全停机：看门狗、急停、串口断链处理。
4. 与固件团队联调并通过 §9 HIL 检查表。

**验收**：真实 STM32 驱动仿真机器人完成契约 A 的指令响应；延迟与丢帧在双方约定预算内（TBD）。

**依赖**：固件协议实现、HIL 硬件。

**涉及文件**：`src/rescue_sim/firmware_backend.py`、`scripts/`、`launch/`。

### T9 抓取/推运机构（舵机方框，后期）

**动作**

1. 机构建模：`gripper_base_link` 以 fixed 关节接 `base_link`；框条按开合方式拆为 1–2 个 `revolute` 关节（水平剪式启闭轴沿 z，上下放门轴沿 y），link 原点在转轴；`collision` 用简化盒，质量与外形计入整车和出发区尺寸检查。
2. **规则对齐**：机构语义限定为**贴地推/围**——目标全程不离地、不放到车体上（`doc/rescue/rules.md` §4 禁止机械臂抓取、禁止把目标放在机器人上）。仿真不实现"抬起/吸附/上车"类行为，避免仿真通过而实机判罚。
3. 驱动：在 `gazebo_ros_control` 中为框条关节声明 `JointPositionController`（position 接口 + 力矩/速度限幅），对应真实舵机的位置伺服特性；对称闭合不依赖 URDF `<mimic>`（Gazebo 不支持），改用两个控制器或一个自定义节点发布两路目标角。
4. 接口：按接口约定 §3.1 接入 `/gripper/cmd`（归一化目标位置，0=全开、1=全闭）与可选 `/gripper/state`；指令为事件型，不做超时归零，失联保持最后目标位置（TBD）。
5. 接触调参：调 ODE 接触 `kp/kd`、`max_contacts` 与摩擦，验证 40 mm 立方体与 80×40×40 伤员目标在推行中不穿透、不抖动、不被弹飞；必要时限制推行速度上限。
6. 原型（可选）：用 `gazebo_ros_link_attacher` 在闭合瞬间固定目标，仅用于任务逻辑早期验证，**不得**作为验收依据。

**验收**：全开↔全闭在 `grip_travel_time` 容差内到位且不越限位；闭合后以 `/cmd_vel` 推行目标 ≥ 1 m，目标随动、不离地、无穿透或弹飞；裁判计分与环境重置不受影响。

**依赖**：T1/T2、机构定稿（几何/行程/力矩）、规则解释确认（夹持贴地推行是否合规）。

**涉及文件**：`urdf/rescue_bot_omni.urdf`（或 `urdf/gripper.urdf.xacro`）、`config/robot.yaml`、`config/controllers.yaml`、`launch/arena.launch`、可选 `src/rescue_sim/gripper_node.py`。

## 5. 验收矩阵与命令

| 项目 | 命令 / 方法 | 通过标准 |
|---|---|---|
| 构建 | `catkin build rescue_sim` | 无错误 |
| 单元测试 | `python3 -m unittest discover -s src/rescue_sim/test -v` | 全部通过 |
| 整场冒烟 | `roslaunch rescue_sim arena.launch gui:=false` | 节点正常、无 TF/话题报错 |
| 速度闭环 | `rostopic hz /odom`、`rostopic echo /odom` | `/odom` 约 50 Hz，位姿连续 |
| 纯横移 | `rostopic pub -r 20 /cmd_vel geometry_msgs/Twist '{linear: {y: 0.2}}'` | 沿机身 +y 位移，横向角度误差小 |
| 原地旋转 | `rostopic pub -r 20 /cmd_vel geometry_msgs/Twist '{angular: {z: 0.5}}'` | 航向按 ω 变化，位置漂移小 |
| 里程计精度 | 5 m 复合路径，对比 `gz model -m rescue_bot -p` | 位置误差 < 5%（验收指标，见接口约定 §9） |
| 看门狗 | 发送速度后终止发布者 | 在超时时间内停转 |
| TF 检查 | `rosrun tf view_frames` / `rosrun tf tf_echo odom base_footprint` | `odom→base_footprint→base_link→wheel` 连通 |
| 机构开合 | `rostopic pub -1 /gripper/cmd std_msgs/Float64 1.0`（全闭）后发 `0.0`（全开） | 到位时间在 `grip_travel_time` 容差内，不越限位 |
| 推行目标 | 全闭后 `rostopic pub -r 20 /cmd_vel ...` 推行 ≥ 1 m | 目标随动、不离地、无穿透/弹飞 |
| backend 切换 | `firmware_backend:=mock|external`（T8 后） | 同一指令序列响应等价 |

## 6. 依赖与风险

| 风险 | 影响 | 缓解 |
|---|---|---|
| TBD 参数缺失（轮径、L、符号、减速比、CPR） | 模型与控制无法最终验收 | 先用占位值并在 `config/robot.yaml` 标注；参数到位后回归 |
| ODE 全向摩擦近似误差 | 横移/旋转出现滑移偏差 | 标定 `mu/mu2/fdir1`；记录近似局限，不追求与实机完全一致 |
| mock 与真固件行为漂移 | "仿真通过、实机不通" | 以接口约定为单一事实；同一套验收；尽早 HIL |
| 两套机器人模型并存 | 维护成本、配置混淆 | T5 完成后差速模型标注 legacy，仅作试验台，设定弃用节点 |
| `/cmd_vel` 多发布者（`env_controller` 零速） | 指令语义混淆 | 在接口约定中明确"任一合法 Twist 都会被消费"；必要时后续引入专用急停话题 |
| HIL 非实时 | 联调结论失真 | 记录实时因子、延迟与丢帧；验收按预算而非墙钟直觉 |
| 机构语义与规则冲突（夹持离地、把目标放到车上） | 实机被判本轮结束，仿真结论作废 | 机构保持贴地推/围；仿真不实现违规行为；赛前向裁判确认规则解释 |
| 小目标在 ODE 接触中抖动/穿透 | 推行测试不可复现 | 调接触 `kp/kd` 与 `max_contacts`、限制推行速度；记录有效参数 |

## 7. 变更记录

| 版本 | 日期 | 变更 | 维护人 |
|---|---|---|---|
| 0.1 | 2026-10-24 | 初版：mock-first 路线、M0–M7 阶段与 T1–T8 任务 | 仿真侧 |
| 0.2 | 2026-10-25 | 新增 M8/T9 抓取/推运机构任务、验收项与风险 | 仿真侧 |
