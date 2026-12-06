# 行为树手调验证手册

> 用途：行为树决策层每实现一个流程，都先在实机上按本文档验证通过，再进入下一阶段。
> 当前覆盖：流程零 —— 越障出发；流程一 —— 冲向中心区撞散物块；流程二 —— 后退选块、粗靠近、近距校准与套取。
> 相关代码：`src/rescue_control/bt/`、`src/rescue_control/src/decision_node.cpp`、`src/rescue_control/scripts/near_align_node.py`。

---

## 0. 通用准备与安全

- 实车验证时确保遥控器在手、急停可用；第一次跑动作把轮子架空或清空场地。
- 板卡上启动节点由你操作；本文档只给命令与判据。
- 每个流程单独验收，通过后在文末记录表打勾，再开始下一流程的设计。

---

## 1. 流程一：冲向中心区（视觉伺服）

### 1.1 行为定义

- **方向**：以发车时的车体 +x 为基准前进；远端 `blocks_camera` 能看到物块堆时，用整堆质心方位修正航向。
- **速度**：`cruise_speed`，板卡当前 `0.7 m/s`；远端方位超过约 60° 时先原地转。
- **远端丢失后的接管**：远端检测不到目标后，若近端校准节点（`camera2`）有可用反馈，
  改用近端图像横向误差做横移伺服，同时用里程计保持航向；近端也没有目标时退化为纯航向保持。
- **启动即降框**：流程零结束后、流程一正式前进之前，先把舵机降到 155° 打散中间态
  （`ServoSet precharge_frame`），不再等近端触发才降框。
- **触发打散**：走的过程中近端反馈报告目标进入框内并持续 `near_trigger_dwell` 后，
  继续前冲 `scatter_extra_distance`（框已经在 155°），然后原地自转一周
  （`scatter_turn_deg`，默认 360°），最后把框抬回 `scatter_rest_angle_deg`（135°）。
- **到点必转**：如果始终没有触发，里程计直线位移达到 `charge_distance` 后**不再直接结束**，
  而是在当前位置原地自转一周（同样用 `scatter_turn_*`），再抬回 135°；不额外前冲。
- **感知/里程计保护**：里程计缺失或中断立即停车；近端反馈缺失只影响接管，不影响距离保底和 360° 自转。
- **只执行一次**：流程子树内置 `RunOnce`，完成后不会重跑。

> 旧的“流程一结束后抬框 90°→落平 135°”补打散子树已从正式树移除（实际打散效果不好）。
> `bt/flows/scatter_slam.xml` 文件保留但不再被 `main.xml` 引用；90° 参数保留给机构自检。

> 套取不再先抬 90°：135° 常态直接落到 160° 框住；`lift_angle_deg`（90°）仅用于
> `bt/flows/lift_frame.xml` 机构自检，单独验证见 1.8。

流程一子树结构：

```
ChargeCenter (RunOnce)
└── Sequence
    ├── LogMessage   [flow1] charge toward center
    ├── ServoSet precharge_frame  框降到 155° 中间态并等待
    ├── VisionServoCharge
    │   ├── kRunning:      远端质心伺服 → 远端丢失后近端横向伺服 → 都无效时 odom 航向保持
    │   │                  同时监视近端 target_in_frame；里程到点后直接进入 kScatterSpin
    │   ├── kScatterDrop:  触发后再次确认 155° 并等待
    │   ├── kScatterPush:  触发路径才前冲 scatter_extra_distance
    │   ├── kScatterSpin:  原地自转一周（360°）；触发路径和到点路径都会走
    │   └── kScatterRest:  框抬回 135°，流程一结束
    └── LogMessage   [flow1] charge finished
```

远端伺服律：每 tick 取最新 `blocks_camera`，在有效距离带内按置信度加权求质心方位 `θ_cam`，
`θ_body = θ_cam + servo_yaw_offset_deg`，`wz = clamp(servo_gain·θ_body, ±servo_max_wz)`。
近端接管：`vy = clamp(-near_lateral_gain · err_u, ±near_max_vy)`，`wz` 用里程计保持进入流程时的航向。

### 1.2 前提检查

1. 板卡感知栈已启动，里程计与检测都正常：

   ```bash
   rostopic hz /block_perception/odom_aligned
   ```

   ```bash
   rostopic hz /block_perception/blocks_camera
   ```

   预期分别约 10 Hz、38 Hz。没有里程计流程会等待并超时失败；没有检测只会直行。

2. 串口桥已启动，实车能收到速度指令：

   ```bash
   roslaunch rescue_control serial_bridge.launch
   ```

   ```bash
   rostopic echo /vehicle/online
   ```

   预期 `data: true`。

3. 机器人已放入出发区，车头大致对准场地中心即可，不需要非常精确（伺服会修正）。

4. **相机偏角标定**（第一次上实车做一次）：把一块物块放在车头正前方约 0.8 m：

   ```bash
   rostopic echo -n1 /block_perception/blocks_camera
   ```

   看 `bearing_deg`。接近 0 说明相机光轴与车头基本一致，保持 `servo_yaw_offset_deg=0`；
   若明显非 0，按数值设置 `servo_yaw_offset_deg`（例：物块在车头正前方时 `bearing_deg=+45`，
   说明光轴偏向车头左侧 45°，填 `45`；`bearing_deg=-45` 则填 `-45`）。

### 1.3 启动

正式比赛树：

```bash
roslaunch rescue_control decision.launch cruise_speed:=0.3 charge_distance:=2.0
```

只跑流程一（单独调试用，树外看门狗仍生效）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/charge_center.xml cruise_speed:=0.3 charge_distance:=2.0
```

参数（都在 launch 里改，不用重新编译）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `cruise_speed` | `0.3` | 巡航线速度（m/s），一场比赛以此为准 |
| `charge_distance` | `2.0` | 直线位移目标（m），从起步点起算 |
| `servo_id` | `2` | 抬框流程用的舵机编号（实机安装为 2 号；当前正式树未接入） |
| `lift_angle_deg` | `90.0` | 抬框流程角度（标定值：常态 135° / 抬起 90° / 放下 160°） |
| `lift_settle` | `1.0` | 抬框流程发指令后等待机构到位的秒数 |
| `odom_timeout` | `0.5` | 里程计最大允许中断时长（s），超时立即停车 |
| `blocks_timeout` | `0.4` | 检测最大允许中断时长（s），超时按无目标直行 |
| `servo_gain` | `1.5` | 方位误差 → 角速度增益（(rad/s)/rad） |
| `servo_max_wz` | `1.0` | 伺服角速度上限（rad/s） |
| `servo_yaw_offset_deg` | `0.0` | 相机光轴相对车头的偏角，左正；按 1.2 的相机偏角标定 |
| `servo_range_min` | `0.4` | 有效检测距离下限（m） |
| `servo_range_max` | `1.5` | 有效检测距离上限（m） |
| `near_trigger_dwell` | `0.05` | 近端目标在框内持续多久确认触发（s） |
| `scatter_extra_distance` / `scatter_speed` | `0.25` / `0.6` | 触发后继续前冲的距离（m）与速度（m/s） |
| `scatter_push_timeout` | `3.0` | 前冲超时（s） |
| `scatter_mid_angle_deg` / `scatter_mid_settle` | `155.0` / `0.5` | 打散中间角（度）与降框后等待（s） |
| `scatter_turn_deg` | `360.0` | 原地自转角度（度） |
| `scatter_turn_wz` / `scatter_turn_dir` | `1.0` / `1` | 自转角速度（rad/s）与方向 |
| `scatter_turn_timeout` | `8.0` | 自转超时（s） |
| `scatter_rest_angle_deg` / `scatter_rest_settle` | `135.0` / `0.5` | 打散后框抬回角度（度）与等待（s） |

场地参考：场地约 3000×3000 mm，出发区 300×300 mm 位于四角，出发区中心到场地中心的直线距离约 **1.9 m**。
`charge_distance=2.0` 是"到中心并稍微压过一点"的起步值，按实车实测调整。

### 1.4 预期日志

从上到下依次出现（`[decision]`、`[flow1_*]`、`[VisionServoCharge:charge]` 前缀）：

```
[decision] loaded tree: .../bt/main.xml
[decision] params: cruise_speed=0.300 m/s charge_distance=2.00 m ...
[decision] lift params: servo_id=2 lift_angle=90.0 deg lift_settle=1.00 s
[decision] servo params: gain=1.50 max_wz=1.00 rad/s yaw_offset=0.0 deg ...
[decision] IDLE: waiting (vehicle offline)
[decision] IDLE: waiting (control source is not HOST)
[decision] IDLE: waiting (FIELD_STATUS not received)
[decision] ARMED: spawn=N safe_zone=M
[flow1_start] [flow1] charge toward center
[ServoSet:precharge_frame] command servo 2 -> 155.0 deg, settle 0.50 s
[VisionServoCharge:charge] servo params: ...
[VisionServoCharge:charge] start: vx=0.300 m/s distance=2.00 m ...
[decision] tree status -> RUNNING
[VisionServoCharge:charge] start: vx=0.700 m/s distance=2.00 m ...
[VisionServoCharge:charge] near servo params: timeout=0.30 s ...
[VisionServoCharge:charge] target acquired: 3 detections, bearing 16.2 deg (body), range 1.48 m
[VisionServoCharge:charge] progress 0.60 / 2.00 m, 2.0 s, target=3, bearing=-1.2 deg, cmd vx=0.700 vy=0.000 wz=-0.031
...（每秒一条，bearing 收敛到 0 附近）
[VisionServoCharge:charge] far target lost at 1.25 m, switching to near servo
[VisionServoCharge:charge] near servo active: err_u=-0.017 state=centering, cmd vx=0.700 vy=0.017 wz=-0.090
[VisionServoCharge:charge] near target in frame at 1.25 m (state=centering), waiting 0.05 s to confirm
[VisionServoCharge:charge] scatter trigger confirmed: frame -> 155.0 deg, wait 0.50 s, then push 0.25 m at 0.60 m/s and spin 360.0 deg
[VisionServoCharge:charge] command servo 2 -> 155.0 deg
[VisionServoCharge:charge] scatter push start: 0.25 m at 0.60 m/s, frame held at 155.0 deg
[VisionServoCharge:charge] scatter push 0.10 / 0.25 m, yaw err=0.0 deg, cmd vx=0.600 wz=0.000
[VisionServoCharge:charge] scatter push done: 0.2x m; spin 360.0 deg in place at 1.00 rad/s
[VisionServoCharge:charge] scatter spin 180.0 / 360.0 deg, cmd wz=1.000
[VisionServoCharge:charge] scatter spin done: 36x.x deg in x.xx s; frame -> 135.0 deg
[VisionServoCharge:charge] command servo 2 -> 135.0 deg
[VisionServoCharge:charge] scatter done: pushed 0.25 m, spun 360.0 deg, frame back to 135.0 deg
[flow1_done] [flow1] charge finished
[decision] tree status -> SUCCESS
```

如果没有触发近端条件，里程到点后**也会原地自转 360°**（不额外前冲）：

```text
[VisionServoCharge:charge] distance reached: 2.00 m in x.xx s; mandatory spin 360.0 deg at 2.50 rad/s dir=-1
[VisionServoCharge:charge] scatter spin done: -36x.x deg in x.xx s; frame -> 135.0 deg
[VisionServoCharge:charge] scatter done: pushed 0.00 m, spun 360.0 deg, frame back to 135.0 deg
[flow1_done] [flow1] charge finished
```

### 1.5 验收检查表

| # | 检查项 | 判据 | 结果 |
|---|---|---|---|
| 1 | 里程计频率 | `rostopic hz /block_perception/odom_aligned` ≈ 10 Hz | ☐ |
| 2 | 检测频率 | `rostopic hz /block_perception/blocks_camera` ≈ 38 Hz | ☐ |
| 3 | 节点参数加载 | 日志 `params:` / `servo params:` 与 launch 一致 | ☐ |
| 4 | 使能迁移 | `IDLE → ARMED`，spawn/safe_zone 与实际一致 | ☐ |
| 5 | 流程启动 | 出现 `[flow1] charge toward center` 与 `start:` 日志 | ☐ |
| 6 | 目标捕获 | 靠近到约 1.5 m 内出现 `target acquired` | ☐ |
| 7 | 伺服方向 | 物块堆在左前方时车向左修正（`wz>0`），在右前方时向右（`wz<0`） | ☐ |
| 8 | 方位收敛 | `bearing` 日志逐渐收敛到 0 附近，车头对准堆 | ☐ |
| 9 | 速度正确 | 实际巡航速度与 `cruise_speed` 相符（目测/编码器） | ☐ |
| 10 | 距离保底 | 未触发近端条件时，`distance reached` 的位移 ≈ `charge_distance`，随后仍执行 360° 自转 | ☐ |
| 11 | 停车为零速 | 自转结束后不再前进；`rostopic echo -n1 /decision/cmd_vel` 为零 | ☐ |
| 12 | 只执行一次 | 进入 `Idle`，随后不再出现 `start:` | ☐ |
| 13 | 无检测退化 | 遮住相机/不放物块：日志 `no target`，车沿车头方向直行 | ☐ |
| 14 | 中途中止 | 运行中把控制源切回遥控（`source=0`）：日志 `halted ...` + `ABORT`，车立即停 | ☐ |
| 15 | 里程计缺失保护 | 不启动感知栈时：等待约 5 s → `odometry not available ... aborting`，全程不动 | ☐ |
| 16 | 里程计中断保护 | 运行中停掉感知栈：0.5 s 内 `odometry stale ... stopping`，车停 | ☐ |
| 17 | 近端接管 | 远端丢失后日志 `switching to near servo`，车有横向修正 | ☐ |
| 18 | 触发打散 | 近端目标进框时日志 `near target in frame` → `scatter trigger confirmed` | ☐ |
| 19 | 降框中间态 | 触发后先出现 `command servo 2 -> 155.0 deg`，机构停在 155° | ☐ |
| 20 | 继续前冲 | `scatter push done` 的位移 ≈ `scatter_extra_distance`，框保持 155° | ☐ |
| 21 | 原地自转一周 | 触发路径和到点路径都要出现 `scatter spin done`，角度 ≈ 360°，方向与 `scatter_turn_dir` 一致 | ☐ |
| 22 | 打散后抬框 | 自转结束出现 `command servo 2 -> 135.0 deg`，随后进入流程二 | ☐ |
| 23 | 近端缺失 | 不启动 `near_align`：远端丢失后转 `yaw hold`，到点后仍执行 360° 自转 | ☐ |
| 24 | 到点路径 | 未触发近端条件时无前冲，但框保持 155° 并完成 360° 自转 | ☐ |
| 25 | 旧补打散已移除 | 正式树中不再出现 `frame slam to scatter` | ☐ |

第 13–16 项可以在架空轮子时做，不必真跑。

### 1.6 调参建议

- **走得太近/太远**：先调 `charge_distance`。起点到中心约 1.9 m，撞散物块一般要略过中心。
- **速度不合适**：调 `cruise_speed`，建议 0.2–0.4 m/s 区间试。
- **修正太慢/太猛**：调 `servo_gain`（大→修正快但可能过冲）和 `servo_max_wz`（上限）。
  架空调参时可直接用 `rostopic echo /decision/cmd_vel` 观察 `angular.z`。
- **一直朝一侧偏**：检查 `servo_yaw_offset_deg` 的符号和数值（按 1.2 的相机偏角标定重新确认）。
- **减速带影响**：出发区前方有减速带，过低速度可能被卡住；上不去时先提高 `cruise_speed` 试。

### 1.7 已知行为与坑

- **完成后切回 HOST 不会重跑**：`RunOnce` 已锁存，需重启 `decision_node` 才会再次执行流程一。
- **套取不经过 90°**：正式树在近距校准确认后直接从 135° 落到 160°；
  `lift_frame.xml` 只用于机构自检，见 1.8。
- **舵机指令只发一条**：串口桥收到 `/decision/cmd_servo` 后转发一次，没有重发。若机构没动，检查串口桥日志 `CMD_SERVO` 与 `/vehicle/ack` 的 `result`。
- **中途 ABORT 后重新 HOST**：流程未完成，`RunOnce` 不锁存，会从**当前位置**重新计 `charge_distance`，即再多走一整段。调试时注意。
- **远端丢失后的接管顺序**：远端检测不到目标 → 近端反馈有效则 `near servo`；近端也无效则 `yaw hold`；
  两者都没有就按距离保底。日志会显示当前处于哪一层。
- **灵活触发优先于距离**：近端目标进框会立即进入“前冲 + 自转”，不再等距离保底；
  距离保底只在没有触发时生效，触发后同样会自转打散。
- **近端节点必须运行**：不启动 `near_align` 时流程一仍能跑，但只有远端伺服 + 航向保持 + 距离保底，
  没有近端接管和打散触发。
- **触发区比 ready 区宽**：`near_align.launch` 的 `trigger_u_tol` / `trigger_v_tol` 专门给流程一用，
  比流程二的 `u_tol` / `v_tol` 宽，避免高速通过时来不及触发。
- **里程计失联**：流程失败后树进入 `Idle`，不会自动重试；修好感知栈后需重启节点。
- **检测失联不会停车**：只会退化为直行，仍按里程距离停。
- **命令行不要写 `$(find rescue_control)`**：那是 roslaunch 文件内语法，bash 会先执行 `find rescue_control` 并得到空串。命令行用 `$(rospack find rescue_control)` 或绝对路径。
- **`CMD_VEL` 由串口桥按 50 Hz 重发**：节点本身的 tick 是 20 Hz，两者叠加属正常。

### 1.8 可选：单独验证抬框流程

抬框基础设施保留，独立于正式比赛树。单独加载：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/lift_frame.xml lift_angle_deg:=90.0 lift_settle:=1.0
```

判据：

| # | 检查项 | 判据 | 结果 |
|---|---|---|---|
| L1 | 指令正确 | `rostopic echo -n1 /decision/cmd_servo` 为 `id=2`、`angle≈90` | ☐ |
| L2 | 机构动作 | 方框实际抬到 90° 位，无干涉、无异响 | ☐ |
| L3 | 时序 | `settle done` 之后才出现 `[lift] frame raised` | ☐ |

机构标定值：**常态 135°、抬起 90°、放下框住 160°**，不要下发范围外角度。

### 1.9 验收记录

| 日期 | 流程 | 结果 | 备注（实测距离/速度/现象） |
|---|---|---|---|
|  | 流程零 |  |  |
|  | 流程一 |  |  |
|  | 流程二 |  |  |

---

## 1A. 流程零：越障出发（前置）

### 1A.1 行为定义

- **目的**：三轮全向过减速带时常常单轮先上，底盘会偏航；这一阶段用里程计航向闭环把车直着送过坎，再交给流程一。
- **速度**：`departure_speed`，当前 0.25 m/s，独立于流程一的巡航速度（板卡 0.7 m/s）。
- **航向基准**：进入流程零时的 `odom_aligned` yaw，用 PD 保持。
- **修正策略**：
  - 小偏差：边走边修；
  - 偏差超过 `departure_stop_threshold_deg`（当前 8°）：先停车，让三轮落地，再原地转正，停稳后继续；
  - 到达 `departure_distance` 后：停止平移，做最终对准，`|err| ≤ departure_exit_tol_deg`（当前 3°）才返回成功。
- **视觉不参与**：过坎期间底盘俯仰会污染 `blocks_camera` 的 bearing/range，所以这一段完全不看视觉。
- **里程分摊**：`charge_distance` 是“出发点 → 中心”的总里程，流程零走过的 `departure_distance`
  会从里面扣除，流程一实际执行 `charge_distance - departure_distance`。
- **只执行一次**：流程子树内置 `RunOnce`。

树结构（`bt/main.xml` 的 Sequence 内）：

```
SubTree Departure (RunOnce)
└── Sequence
    ├── LogMessage   [flow0] cross obstacle departure
    ├── DriveStraightYawHold   speed={departure_speed} distance={departure_distance}
    │                          + yaw_kp / yaw_kd / stop_threshold / exit_tol ...
    └── LogMessage   [flow0] departure finished
→ SubTree ChargeCenter → SubTree CaptureBlocks → Idle
```

### 1A.2 前提检查

1. 里程计正常：

   ```bash
   rostopic hz /block_perception/odom_aligned
   ```

   预期约 10 Hz。流程零只依赖里程计，不依赖 `blocks_camera` 或 `camera2`。

2. **确认 yaw 能反映真实偏航**（第一次上实车做一次）：把车放在出发区，手动推过减速带，
   同时观察：

   ```bash
   rostopic echo /block_perception/odom_aligned/pose/pose/orientation
   ```

   或看 RViz 里的车头方向。yaw 应该跟着车实际转动。如果 yaw 几乎不跟随，说明这段闭环不可信，
   需要先解决定位/IMU，不要靠调参数硬修。

3. 串口桥已启动，实车能收到速度指令（同流程一）。

4. 确认出发区到“过完最后一条减速带”的距离，当前按 0.7 m 设计；如果实际更长，调大 `departure_distance`。

### 1A.3 启动

正式比赛树（流程零 → 流程一 → 流程二）：

```bash
roslaunch rescue_control decision.launch
```

只跑流程零（单独调试）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/departure.xml
```

参数在 `decision.launch` 的 `flow0` 分组里改，改完重启 decision_node。

### 1A.4 预期日志

```
[flow0_start] [flow0] cross obstacle departure
[DriveStraightYawHold:departure] params: speed=0.250 m/s distance=0.70 m ...
[DriveStraightYawHold:departure] start: yaw0=... deg pos=(...)
[DriveStraightYawHold:departure] traveled=0.06 / 0.70 m, err=0.0 deg, ...
[DriveStraightYawHold:departure] yaw disturbance: err=-12.0 deg rate=... at ... m, stopping to rotate
[DriveStraightYawHold:departure] rotate in place: err=-12.0 deg
[DriveStraightYawHold:departure] rotation done: err=-0.8 deg
[DriveStraightYawHold:departure] resume straight at ... m, err=-0.8 deg
...
[DriveStraightYawHold:departure] distance reached: 0.71 / 0.70 m, ...; final alignment
[DriveStraightYawHold:departure] departure done: 0.71 m in x.xx s, final yaw error -0.3 deg
[flow0_done] [flow0] departure finished
[flow1_start] [flow1] charge toward center
```

### 1A.5 验收检查表

| # | 检查项 | 判据 | 结果 |
|---|---|---|---|
| 0-1 | 里程计频率 | `/block_perception/odom_aligned` ≈ 10 Hz | ☐ |
| 0-2 | yaw 可信 | 手动推车过坎时 yaw 跟随实际转动 | ☐ |
| 0-3 | 起步日志 | `start: yaw0=...` 与实车朝向一致 | ☐ |
| 0-4 | 直行 | 未受扰动时车走直线，不持续偏航 | ☐ |
| 0-5 | 扰动识别 | 过坎出现偏航时日志 `yaw disturbance` | ☐ |
| 0-6 | 停车转正 | 大偏差时先停车，再原地转正，然后继续 | ☐ |
| 0-7 | 转正收敛 | 转正后误差 ≤ 1° 左右再恢复直行 | ☐ |
| 0-8 | 最终对准 | `departure done` 时 `|yaw error| ≤ 3°` | ☐ |
| 0-9 | 距离正确 | `departure done` 的位移 ≈ `departure_distance` | ☐ |
| 0-10 | 里程分摊 | decision 日志 `charge_remaining=1.30 m`（2.0 − 0.7） | ☐ |
| 0-11 | 流程接力 | `flow0_done` 后紧接 `flow1_start` | ☐ |
| 0-12 | 里程计中断 | 中途停掉感知栈：立即停车并失败 | ☐ |
| 0-13 | 中途中止 | 切回遥控（`source=0`）：`ABORT`，车停 | ☐ |

第 0-12、0-13 项可以架空轮子做。

### 1A.6 调参建议

- **车还是偏**：先确认 yaw 符号和可信度；然后把 `departure_yaw_kp` 从 2.0 加到 2.5–3.0，
  角速度上限 `departure_max_wz` 从 0.5 加到 0.6–0.8。
- **转正时左右摆**：减小 `departure_yaw_kp`，增大 `departure_yaw_kd`（0.1→0.2）。
- **频繁停车转正**：把 `departure_stop_threshold_deg` 从 8° 放宽到 10–12°，
  小扰动交给边走边修。
- **转正很慢/转不动**：增大 `departure_rotate_max_wz`（0.4→0.5），或检查单轮悬空时是否能转。
- **过坎后还歪**：增大 `departure_distance`（0.7→0.9），确保最后一条减速带已经过完。
- **车在坎上停住起不来**：适当增大 `departure_speed`（0.25→0.3），或减小停车转正的触发频率。
- **最终对准超时**：放宽 `departure_exit_tol_deg`（3→5），或增大 `departure_align_timeout`。
- **流程一冲得太远/太近**：`charge_distance` 是总里程，调 `departure_distance` 后
  会自动改变流程一的剩余里程；看日志 `charge_remaining` 确认。

### 1A.7 已知行为与坑

- **流程零完全不看视觉**：即使过坎时物块已经可见，也会忽略，等流程一再接管。这是刻意的。
- **依赖 `odom_aligned` 的 yaw**：如果 FAST-LIO 在坎上掉帧或 yaw 不可信，本阶段会停车失败；
  不要用放宽 `odom_timeout` 来掩盖。
- **停车转正是有意的**：单轮悬空时边走边修容易打滑；停车让三轮落地再转更稳，但整体会慢一点。
- **`departure_distance` 变动会影响流程一里程**：`charge_distance` 保持总里程不变，
  流程一实际走 `charge_distance − departure_distance`。
- **板卡 launch 为准**：以上默认值来自当前主机与板卡同步后的 launch；实机以板卡实际值为准。

---

## 2. 流程二：套取物块（宏观框架）

> 本节示例日志里的数值来自早期主机默认；实机以板卡 `decision.launch` / `near_align.launch` 的实际值为准。

### 2.1 行为定义

- **舵机全程 135° 常态**：后退、选块、粗靠近、近距校准都不动舵机；135° 的框可以自然推动物块。
- **接力流程一**：流程一停车后，流程二从当前位置开始。
- **后退到观测位**：先把车头原地转回流程一自转前的航向（`backoff_unwind_wz`），
  再直线倒车到能稳定看到目标块的距离（默认 0.7–1.2 m）。
- **选目标并锁定**：远端 `blocks_camera` + 里程计换成地图点，按“孤立优先 → 距离近 → 置信度高”选。
- **粗靠近**：追地图点，停在 `approach_standoff`（当前板卡 0.2 m）并对准车头 +x。
- **近距校准**：独立节点 `near_align_node.py` 用 `camera2` 原始 YOLO 框做图像空间微调；
  决策层只消费 `FineAlignFeedback`，做限幅、超时和停车兜底。
- **确认框内单块**：只有 `require_single=true` 且框内恰好一个目标块、没有危险目标时，
  才置 `ready_to_enclose`。
- **套取**：135° 常态直接落到 160° 框住物块，不再先抬 90°。
- **只执行一次**：流程子树内置 `RunOnce`；整体失败按 `max_attempts` 重试。

树结构：

```
MainTree (ReactiveSequence)
├── VehicleOnline / HostControlActive / NotEmergedStop / FieldStatusKnown
└── Sequence
    ├── SubTree ChargeCenter (RunOnce)
    ├── SubTree CaptureBlocks (RunOnce)
    │   └── Sequence
    │       ├── LogMessage   [flow2] capture blocks
    │       ├── ServoSet flow2_hold  框恢复 135° 常态
    │       ├── RetryUntilSuccessful(num_attempts={max_attempts})
    │       │   └── Sequence
    │       │       ├── BackOffToView     后退到观测位（舵机 135°）
    │       │       ├── SelectTarget      选目标并写地图点
    │       │       ├── ApproachBlock     粗靠近 + 对准
    │       │       ├── AdaptiveCaptureSearch 框口判定 + 自适应搜索
    │       │       ├── FineAlign         消费近距校准反馈，ready 后停车
    │       │       └── FrameGateGuard    抬框前复核：框口始终只有 1 个目标
    │       ├── ServoSet  2 号 -> 160° 落下框住（从 135° 直接落下）
    │       └── LogMessage   [flow2] block enclosed
    └── Idle
```

### 2.2 前提检查

1. 感知栈正常，远端检测与近端检测都在发布：

   ```bash
   rostopic hz /block_perception/odom_aligned
   ```

   ```bash
   rostopic hz /block_perception/blocks_camera
   ```

   ```bash
   rostopic hz /camera2/detections
   ```

   预期分别约 10 Hz、38 Hz、38 Hz。`camera2` 是近处俯视相机，未做坐标转换，只发布原始图像和 YOLO 原始框。

2. 近距校准节点已启动，反馈在发布：

   ```bash
   roslaunch rescue_control near_align.launch
   ```

   ```bash
   rostopic hz /decision/fine_align_feedback
   ```

   预期约 20 Hz。节点启动后如果还没有收到任何 `camera2/detections`，不会发布反馈；
   决策层等待 `fine_wait_timeout`（默认 3 s）后会失败重试。

3. 串口桥已启动，实车能收到速度指令（同流程一）。

4. 近距目标区域已标定（第一次上实车做一次，见 2.7）。

5. **倒车确认**：流程二第一步用负 `linear.x` 倒车。如果实车下位机不支持倒车，
   现象是车不动或报错，需要把 `BackOffToView` 改成“原地掉头再前进”的结构；先在这里记录现象。

### 2.3 启动

正式比赛树（流程一 + 流程二）：

```bash
roslaunch rescue_control decision.launch
```

只跑流程二（单独调试用，树外看门狗仍生效）：

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/flows/capture_blocks.xml
```

近距校准节点单独启动（和 decision.launch 分开跑，方便替换/重启）：

```bash
roslaunch rescue_control near_align.launch
```

流程二参数都在 `decision.launch` 里改，不用重新编译；近距校准参数在 `near_align.launch` 里改。
完整参数表见 `src/rescue_control/README.md` 的“流程二”一节。

### 2.4 预期日志

流程一结束后依次出现（`[BackOffToView:backoff]`、`[SelectTarget:select]`、
`[ApproachBlock:approach]`、`[FineAlign:fine_align]`、`[ServoSet:*]` 前缀）：

```
[flow2_start] [flow2] capture blocks
[ServoSet:flow2_hold] command servo 2 -> 135.0 deg, settle 0.50 s
[BackOffToView:backoff] params: speed=0.500 m/s ... stable=0.30 s segment=0.10 m settle=0.30 s window=0.60 s hits>=2 ... timeout=... s
[BackOffToView:backoff] start: unwind_to_yaw=... deg (relative ... deg) at 0.50 rad/s, segments of 0.10 m at -0.500 m/s from (...)
[BackOffToView:backoff] unwinding in place: remaining ... deg, cmd wz=-0.500
[BackOffToView:backoff] unwind done: rotated ... deg (target ... deg)
[BackOffToView:backoff] segment #1: reverse 0.100 m (backed 0.00 / 0.50 m)
[BackOffToView:backoff] segment #1 done: backed 0.11 / 0.50 m; settle 0.30 s before observing
[BackOffToView:backoff] segment #1 observing for 0.60 s (backed 0.11 / 0.50 m)
[BackOffToView:backoff] segment #1 no view (hits=0); next segment
[BackOffToView:backoff] segment #2: reverse 0.100 m (backed 0.12 / 0.50 m)
[BackOffToView:backoff] segment #2 view hit 1/2: count=1 nearest=0.95 m at 0.21 m backed
[BackOffToView:backoff] segment #2 view hit 2/2: count=1 nearest=0.97 m at 0.22 m backed
[BackOffToView:backoff] view accepted: 2 hits in 0.60 s, count=1 nearest=0.97 m, backed 0.22 m
[SelectTarget:select] robot=(...) total=2 valid=2 in_range_corridor=2
[SelectTarget:select] candidate #0 ... neighbors=0 score=...
[SelectTarget:select] selected #0 ... -> map=(...)
[ApproachBlock:approach] start: target class=0 map=(...), robot=(...)
[ApproachBlock:approach] target locked: detection range=0.86 m ...
[ApproachBlock:approach] range=0.80 m bearing=4.4 deg ... cmd vx=0.120 wz=0.076
...
[ApproachBlock:approach] inside standoff and aligned: range=0.55 m bearing=0.7 deg, dwell 0.20 s
[ApproachBlock:approach] approach done: range=0.55 m bearing=0.7 deg after 2.85 s
[FineAlign:fine_align] params: ...
[FineAlign:fine_align] feedback received: state=centering valid=1 ready=0 confidence=0.95
[FineAlign:fine_align] state=centering conf=0.95 raw=(0.060, ...) cmd=(0.060, ...)
...
[FineAlign:fine_align] ready_to_enclose: state=ready confidence=0.95; zero velocity, settling 0.20 s
[FineAlign:fine_align] stopped and ready after x.xx s
[FrameGateGuard:gate_guard] suitable hit 1/2 (inside=0 partial=1)
[FrameGateGuard:gate_guard] suitable hit 2/2 (inside=0 partial=1)
[FrameGateGuard:gate_guard] confirmed single target: 2/2 suitable hits in 0.50 s
[ServoSet:lift] command servo 2 -> 90.0 deg, settle 1.00 s
[ServoSet:lift] settle done after 1.05 s
[ServoSet:enclose] command servo 2 -> 160.0 deg, settle 1.00 s
[ServoSet:enclose] settle done after 1.05 s
[flow2_done] [flow2] block enclosed
[decision] tree status -> SUCCESS
```

### 2.5 验收检查表

| # | 检查项 | 判据 | 结果 |
|---|---|---|---|
| 1 | 远端检测频率 | `/block_perception/blocks_camera` ≈ 38 Hz | ☐ |
| 2 | 近端检测频率 | `/camera2/detections` ≈ 38 Hz | ☐ |
| 3 | 校准反馈频率 | `/decision/fine_align_feedback` ≈ 20 Hz | ☐ |
| 4 | 流程接力 | 流程一 `flow1_done` 后出现 `flow2_start` | ☐ |
| 5 | 后退方向 | 车向远离物块方向倒车；日志 `start:` | ☐ |
| 6 | 观测位停止 | 在能稳定看到目标时停；日志 `view ready` | ☐ |
| 7 | 选块合理 | 日志 `selected` 的类别/距离/孤立度符合现场 | ☐ |
| 8 | 粗靠近方向 | 车朝目标靠近，bearing 收敛到 0 附近 | ☐ |
| 9 | 粗靠近停车 | `approach done` 时距离 ≈ `approach_standoff` | ☐ |
| 10 | 近距微调 | 日志 `centering` 期间车有小的前后/横移，方向正确 | ☐ |
| 11 | 单块门控 | 框内多块时日志 `multi(N)`，不会 ready | ☐ |
| 12 | 危险目标门控 | 框内出现 danger 时日志 `forbidden`，不会 ready | ☐ |
| 13 | 套取时序 | ready 后 `ServoSet:enclose` 直接从 135° 落到 160°（无 90° 抬框） | ☐ |
| 14 | 套取时不走 | 舵机指令期间车速为零 | ☐ |
| 15 | 校准节点掉线 | 中途停掉 `near_align`：0.3 s 内停车并失败 | ☐ |
| 16 | 无反馈保护 | 不启动 `near_align`：等 3 s → 重试 → 树 FAILURE，舵机不动 | ☐ |
| 17 | 中途中止 | 运行中切回遥控（`source=0`）：`ABORT`，车立即停 | ☐ |
| 18 | 重试次数 | 改 `max_attempts:=1/2`，日志中的后退次数与配置一致 | ☐ |
| 19 | 自转后朝向 | 流程一整圈自转结束后的朝向与开始时一致 | ☐ |
| 20 | 无需回正 | 流程二 `start` 日志 `spin_yaw_deg=999`，直接开始分段倒车 | ☐ |
| 21 | 倒车轨迹 | 倒车段为直线，无多余旋转 | ☐ |

第 15–18 项可以在架空轮子时做，不必真跑。

### 2.6 调参建议

- **后退不够/过多**：调 `backoff_view_range_min/_max` 和 `backoff_max_distance`。
- **选块不理想**：调 `target_corridor_deg`、`isolation_radius`、`target_min_conf`；
  需要套 core/casualty 时改 `target_class_mask`（注意规则和 danger 过滤）。
- **靠近太慢/太快**：调 `approach_speed`；停车距离调 `approach_standoff`。
- **靠近画龙**：调 `approach_gain`、`approach_max_wz`；目标点刷新太跳可以调 `ema_alpha`。
- **近距微调太慢/太猛**：调 `near_align.launch` 的 `k_vx_v`、`k_vy_u`（必要时填非对角项）
  和 `vx_max`/`vy_max`；决策层的 `fine_vx_max` 等是最终安全限幅。
- **ready 太早/太晚**：调 `u_tol`、`v_tol`、`ready_dwell`；框内单块要求由 `require_single` 控制。
- **套取位置不准**：优先调近距目标区域中心 `u_center`/`v_center`，再考虑 `approach_standoff`。

### 2.7 近距校准区域标定（第一次上实车）

1. 启动相机和检测：

   ```bash
   roslaunch rescue_control yolo11_detector.launch camera2_publish_debug_image:=true
   ```

   ```bash
   rosrun image_view image_view image:=/camera2/debug_image _image_transport:=compressed
   ```

2. 把一块 material 物块摆到**框内期望的最终位置**（框中心略靠前），读 debug 图上框的中心；
   换算成归一化坐标 `(u, v) = (像素 x / 宽, 像素 y / 高)`。
3. 把 `u_center` / `v_center` 填进 `near_align.launch`；`u_tol` / `v_tol` 先取 0.05–0.08。
4. **方向标定**：把物块放在区域中心**左侧**，看车是否向左横移；放在**远处**，
   看车是否前进。方向反了就把 `k_vy_u` / `k_vx_v` 的符号反过来。
5. 标定完成后，日志里 `anchor` 应能在几秒内收敛到 `(u_center, v_center)` 附近，
   且 `count=1`、`state=ready`。

### 2.8 已知行为与坑

- **流程二假定进入时舵机处于 135° 常态**（上电默认）。如果上一次运行已经把框落到 160°，
  重启节点不会自动回 135°；请重新上电或先手动发一条 135° 指令再开始。
- **倒车未验证**：当前按 `vx=-backoff_speed` 实现；下位机不支持负 `linear.x` 时需要改后退策略。
- **回正/扫描**：流程一结束时把自转前的绝对航向写入黑板，流程二先按 `backoff_unwind_wz`
  原地转回该航向，转正后再直线倒车；倒车期间继续按观测窗口扫描。转正期间不判定观测位，
  也不叠加后退速度，保证轨迹是“原地转正 + 直线倒车”而不是弧线。
- **近端相机未标定**：本节点不做像素到米的换算，只用归一化图像坐标；目标区域必须实机标一次。
- **近距校准节点必须运行**：不启动或话题名不对，流程在 3 s 后失败并重试，不会盲走。
- **反馈中断即停车**：反馈超过 `fine_feedback_timeout`（0.3 s）没更新，`FineAlign` 立即停车并失败。
  若反馈仍新鲜但 `state=no_target`，连续 **1.5 s** 后也会失败，交给外层重新搜索，
  不会在原地空等满 15 s。
- **框内多块不会 ready**：日志 `multi(N)`，校准超时后整体重试；本阶段按“单块”处理。
- **危险目标门控**：框内出现 danger 时日志 `forbidden`，不会 ready；不要为了省事关掉。
- **ready 后不再复核**：`ready_to_enclose` 后立即零速并执行抬/落框；如果物块在抬框过程中移位，
  不会二次确认。需要更稳时增大 `ready_dwell` 或让校准节点在 ready 前多停一会儿。
- **近距校准节点会继续发 ready**：流程结束后它不会自动退出，日志可能继续刷 `state=ready`，属正常。
- **ABORT 后重新 HOST**：流程未完成会从当前位置重新开始；`RunOnce` 不锁存，注意重复动作。
- **舵机指令只发一条**：串口桥转发一次，没有重发；机构没动时检查串口桥日志与 `/vehicle/ack`。

### 2.9 固定后退搜索、框口分支与打散

**目标**：流程二不再分段倒车找视野。每轮先停稳检查近端：近端稳定出现就直接用
`FineAlign` 图像伺服靠近；近端没有才固定后退、停稳观察远端，没目标就按固定角度原地扫描，
累计 360° 仍无目标则整棵树失败。远端找到目标后靠近到 standoff、近距校准到中心邻域，
再按框口状态三选一：

- 单块可套 → 短确认后落 160°，流程结束；
- 两块有缝 → 沿框口方向偏移最多 n 步再确认；不行打散；
- 其他 → 打散。

打散后回到“每轮开始”重新搜索，捕获失败无限重试。

#### 2.9.1 参与节点

| 节点 | 作用 |
|---|---|
| `frame_gate_node.py` | 底部开放框口判定，发布 `FrameGateFeedback`（suitable / separable / 数量 / 方向） |
| `SearchForTarget` | 近端优先 + 固定后退 + 停稳观察 + 定角自转扫描；输出 `target_source=near/far`；远端写 `target_*`；360° 无目标置 `hard_fail` |
| `TargetSourceIs` | 根据 `target_source` 选择 near/far 分支 |
| `ApproachBlock` | 远端目标：追地图点，停 standoff，对准车头 +x |
| `FineAlign` | 近端目标直接用它做图像伺服；远端目标在 ApproachBlock 之后用它；`centered` 即完成 |
| `GateSuitable` / `GateSeparable` | 读最新框口反馈，决定走单块还是偏移分支 |
| `FrameGateGuard` | 落框前短确认（`confirm_single` / `confirm_after_offset`） |
| `OffsetCapture` | 按 `adjust_vx/vy` 偏移，最多 `capture_micro_max_steps` 步 |
| `ScatterAction` | 后退 → 155° → 前推 → 自转一周 → 回 135° |
| `RetryUnlessHardFail` | 普通失败重试；`hard_fail=true` 时整棵树失败 |
| `PostEncloseTurn` | 落框后看近端视野；有其他物块就朝其质心反方向定角微转 |
| `ServoSet` | 每轮 `flow2_hold` 135°；成功后 `enclose` 160° |

#### 2.9.2 先去标定框口（必须先做）

1. 舵机 135° 常态、框内空着，启动相机和 YOLO 调试图；
2. 打开 `/camera2/debug_image`，读套取框**开口四角**的像素坐标；
3. 分别除以 `image_width` / `image_height`，按顺时针顺序填入
   `frame_gate.launch` 的 `frame_u1..frame_v4`；
4. 放一个 material 在套取位，读它的 bbox 归一化宽度，填 `single_w`；
5. 把 `frame_calibrated` 置 `true`，重启 `frame_gate_node`。

> 注意：节点只在收到 servo 2 的 135° 命令后才开始判定；单独调试框口时先发一次：
>
> ```bash
> rostopic pub -1 /decision/cmd_servo rescue_control/ServoCommand "{id: 2, angle_deg: 135.0}"
> ```

节点按**底部开放**处理：只判上边/左边/右边，取 bbox 以底边中点为锚缩放后的
上边两个角；框口底边就是图像底边，不再要求 bbox 离底边有余量。
旧 `inside_margin` 已弃用，改用下面三个参数：

| 参数 | 起点 | 作用 |
|---|---|---|
| `bbox_scale` | 0.80 | bbox 收缩比例；框太大/判定太严就调小 |
| `safe_margin` | 0.0 | keeper 判定向内收的余量；越大越严 |
| `risk_extra` | 0.01 | 第二块风险区向外扩的余量；越大越容易把第二块算进来 |

手调顺序：

1. 单块放框口正中：应 `single_ok`；若仍是 `partial`，把 `bbox_scale` 往 0.7 调；
2. 单块放左/右压边：仍应 `single_ok`；若 `no_target`，说明 `bbox_scale` 太大（框没缩够）或 `risk_extra` 太小；
3. 单块放远边：能套住时应 `single_ok`；否则优先调小 `bbox_scale`；
4. 第二块放在框口左/右/远边外侧：应出现 `partial` 或 `inside_other`；
   该被一起套住却仍 `single_ok` → 增大 `risk_extra`；只是路过也被算风险 → 减小 `risk_extra`；
5. 两块：一稳一压边 → `pair_separated`；两块都稳 → `pair_tight`；两块都压边 → `partial`；
6. 每次只改一个参数，重启节点后用 `rostopic echo /decision/frame_gate_feedback` 和
   `/camera2/debug_image` 复核。

#### 2.9.3 框口状态与新流程的响应

| `state` | 含义 | 新流程响应 |
|---|---|---|
| `single_ok` | 风险区内目标恰好 1 个（135° 下半框住即可），无其他类别物块进入风险区 | `GateSuitable` → `confirm_single` → 落框 |
| `pair_separated` | 稳稳在框内 2 个且间隙 ≥ `min_gap_ratio × single_w`；或稳稳在框内 1 个、另有目标在风险区（压边） | `GateSeparable` → `OffsetCapture`（最多 n 步）→ 再确认 |
| `pair_tight` | 稳稳在框内 2 个但贴得太近 | 打散 |
| `partial` | 没有稳稳在框内的目标，但有目标在风险区 | 打散 |
| `multi` | 稳稳在框内超过 2 个目标 | 打散 |
| `other_block` | 非目标物块进入风险区 | 打散 |
| `uncalibrated` | 框口未标定 | 分支条件失败 → 打散（先做 2.9.2） |
| `not_135` / `servo_settling` / `servo_unknown` | 舵机不在 135°/未到位/未收到命令，gate 不判定（`valid=false`） | 条件失败 → 打散；下一轮 `flow2_hold` 会先回 135° |

说明：当前简化流程把 `forbidden_blocked`（危险块压框）也归入“其他 → 打散”。
如果比赛要求“不要推动危险块”，需要在 Fallback 最前面再加一个
`GateForbidden → ForceFailure`（只重试搜索、不打散）；当前版本没有这一分支。

#### 2.9.4 搜索与分支状态机

```
每轮：
  ServoSet flow2_hold 135°（capture_hold_settle）
    ↓
  SearchForTarget：
    先停稳检查近端 near_align
      ├─ 近端连续有效 near_confirm_dwell → target_source=near
      │       → FineAlign（图像伺服）→ 框口分支
      └─ 近端没有 → 固定后退 backoff_max_distance @ backoff_speed
           → 停稳 backoff_segment_settle
           → 观察/定角扫描；扫描和停稳期间持续看近端
              ├─ 近端稳定 → target_source=near → FineAlign → 框口分支
              ├─ 远端命中 → target_source=far
              │       → ApproachBlock → FineAlign → 框口分支
              └─ 累计 360° 无命中 → hard_fail=true，整棵树失败
    ↓
  Fallback（框口分支）：
    ├─ GateSuitable → FrameGateGuard confirm_single → 本轮成功 → 落 160°
    ├─ GateSeparable → OffsetCapture（≤ capture_micro_max_steps 步）
    │                    → FrameGateGuard confirm_after_offset → 成功/打散
    └─ 其他 → ScatterAction → ForceFailure → 回到本轮开头
  ↓
  PostEncloseTurn（落框后）：
    看 /camera2/detections
      ├─ 视野里有其他物块 → 朝其质心反方向定角微转
      └─ 视野干净/检测超时/里程计不可用 → 跳过
  ↓
  flow2_done
```

关键点：

- **近端优先**：起始、后退停稳、远端观察、自转和转后停稳都会看 `near_align`；
  `valid=true` 且 `confidence ≥ near_search_min_conf` 连续 `near_confirm_dwell`
  就切近端，直接 `FineAlign`，不再走地图点/ApproachBlock。
- 近端不需要 camera2 的距离标定，只用图像误差的速度建议。
- 后退不再分段、不再做视野窗口判定；只按里程计退固定距离。
- 观察窗口按**检测帧序号**计数，同一帧不会重复计数；远端检测静止时命中率也不高，
  所以默认要 0.6 s 内至少 2 帧命中。
- 自转步长默认 `search_turn_step_deg=0`，节点自动取 `target_corridor_deg/2`
  （35° → 17.5°）；配置值大于走廊时会被限制到走廊。
- `SearchForTarget` 的 360° 无目标是唯一的硬失败；其他失败（里程计中断、
  单步超时、扫描超时）都会重新开始下一轮搜索。
- `flow2_hold` 在循环内部，每轮都回 135°；打散中途失败停在 155° 也能恢复。
- 偏移方向来自框口反馈的 `adjust_vx/vy`；偏移过程中一旦 `suitable` 就停车复查。
- 打散动作与旧版一致：后退 0.1 m → 155° → 前推 0.1 m → 自转 360° → 回 135°。

#### 2.9.5 启动方式

完整流程：

```bash
roslaunch rescue_control dual_usb_cam.launch
```

```bash
roslaunch rescue_control yolo11_detector.launch camera2_publish_debug_image:=true
```

```bash
roslaunch rescue_control near_align.launch
```

`near_align.launch` 默认 `enable_frame_gate:=true`，会一起拉起 `frame_gate_node`。

```bash
roslaunch rescue_control serial_bridge.launch
```

```bash
roslaunch rescue_control decision.launch
```

只调试框口判定（车不动）：

```bash
roslaunch rescue_control frame_gate.launch frame_calibrated:=true
```

```bash
rostopic echo /decision/frame_gate_feedback
```

```bash
rqt_image_view /camera2/debug_image
```

只调试新搜索节点（**必须把轮子架空**）：

```bash
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/search_test.xml
```

```bash
rostopic echo /decision/cmd_vel
```

旧 `capture_search_test.xml` 仍然只能测试旧的 `AdaptiveCaptureSearch`，不要用它验证新流程。

#### 2.9.6 预期日志

搜索到目标：

```text
[SearchForTarget:search] retreat 0.600 m at 0.350 m/s
[SearchForTarget:search] retreat done: 0.602 / 0.600 m
[SearchForTarget:search] observe 0.60 s (need >=2 hits), swept 0.0/360 deg
[SearchForTarget:search] target found: class=0 range=0.75 m bearing=-18.9 deg conf=0.91 -> map=(1.71, -1.12), swept 0.0 deg
[ApproachBlock:approach] approach done: range=0.23 bearing=1.9 deg
[FineAlign:fine_align] centered: state=multi(2) centered=1 ready=0 confidence=0.95; zero velocity, settling 0.20 s
```

单块分支：

```text
[GateSuitable:gate_suitable] true: state=single_ok inside=1 partial=0 other=0 gap=+0.000
[FrameGateGuard:confirm_single] suitable hit 1/2 (inside=1 partial=0)
[FrameGateGuard:confirm_single] confirmed single target: 5/2 suitable hits in 0.50 s
```

两块有缝、偏移成功：

```text
[GateSeparable:gate_separable] true: state=pair_separated inside=1 partial=1 other=0 gap=+0.021
[OffsetCapture:offset] step #1/5: state=pair_separated inside=1 partial=1 other=0 gap=+0.021 dir=(0.42, -0.91)
[OffsetCapture:offset] step #1 done: 0.050 / 0.050 m
[OffsetCapture:offset] success: suitable after offset (1 steps)
[FrameGateGuard:confirm_after_offset] confirmed single target: ...
```

偏移失败转打散：

```text
[OffsetCapture:offset] failure: offset steps exhausted (5 steps)
[ScatterAction:scatter] backoff done: 0.100 / 0.100 m
[ScatterAction:scatter] command servo 2 -> 155.0 deg
[ScatterAction:scatter] frame lowered to 155.0 deg; push 0.100 m at 0.300 m/s
[ScatterAction:scatter] push done: 0.101 / 0.100 m
[ScatterAction:scatter] spin done: 360.0 deg in ... s; frame -> 135.0 deg
[RetryUnlessHardFail] child failed; retry #2
```

扫描硬失败：

```text
[SearchForTarget:search] no target at 360.0 deg: 0/2 hits in 0.60 s
[SearchForTarget:search] hard failure: full 360 deg scan without a target
[RetryUnlessHardFail] hard failure, stop retrying after N failed attempt(s)
[decision] tree status -> FAILURE
```

落框后微转（有其他物块）：

```text
[PostEncloseTurn:post_enclose_turn] camera2 detections ready; observe 0.50 s for other blocks
[PostEncloseTurn:post_enclose_turn] other block in view: n=1 mean_u=0.84 (captured at 0.50, 0.77)
[PostEncloseTurn:post_enclose_turn] other blocks: hits=4/2 mean_u=0.84 -> turn CCW(+) 6.0 deg
[PostEncloseTurn:post_enclose_turn] nudge done: 6.0 deg in 0.42 s
[PostEncloseTurn:post_enclose_turn] done after 0.64 s
```

落框后跳过：

```text
[PostEncloseTurn:post_enclose_turn] skip: no other block in view
[PostEncloseTurn:post_enclose_turn] skip: no fresh camera2 detections
[PostEncloseTurn:post_enclose_turn] skip: other blocks straddle the image center
```

#### 2.9.7 参数

**框口感知（`frame_gate.launch`）**：

| 参数 | 默认 | 说明 |
|---|---|---|
| `frame_calibrated` | `false` | 标定完成后必须置 true |
| `frame_u1..frame_v4` | 占位矩形 | 135° 框口四角归一化坐标，顺时针；底边开放 |
| `bbox_scale` | `0.80` | bbox 收缩比例；框太大/判定太严就调小 |
| `safe_margin` | `0.0` | keeper 判定向内收的余量；越大越严 |
| `risk_extra` | `0.01` | 第二块风险区向外扩的余量；越大越容易把第二块算进来 |
| `inside_margin` | `0.015` | 已弃用，节点不再使用 |
| `single_w` | `0.10`（板卡 `0.45`） | 单块归一化宽度，用于间隙门槛 |
| `min_gap_ratio` | `0.5` | 两块间隙 ≥ 该值×`single_w` 才走偏移 |
| `target_class_mask` / `danger_class_mask` | `1` / `2` | material / danger |
| `k_vx_u/k_vx_v/k_vy_u/k_vy_v` | `0/-0.75/-0.5/0` | 图像方向到车体偏移方向 |
| `servo_cmd_topic` / `servo_id` | `/decision/cmd_servo` / `2` | 舵机门控来源 |
| `valid_angle_deg` / `angle_tol_deg` | `135.0` / `4.0` | 只在该角度下判定 |
| `servo_valid_delay` | `0.2` | 角度变化后等待机构到位再判定 |

**搜索（`decision.launch`，复用 `backoff_*` / `target_*`）**：

| 参数 | 板卡当前/默认 | 说明 |
|---|---|---|
| `backoff_max_distance` | 0.6 | 每轮固定后退距离（m） |
| `backoff_speed` | 0.35 | 后退速度（m/s） |
| `backoff_segment_settle` | 0.30 | 后退/每步自转后的停稳时间（s） |
| `backoff_view_window` | 0.60 | 每次停稳后的观察窗口（s） |
| `backoff_view_hits` | 2 | 窗口内最少命中帧数 |
| `target_class_mask` / `target_min_conf` | 1 / 0.7 | 命中类别/置信度 |
| `target_range_min/max` / `target_corridor_deg` | 0.5 / 1.3 / 35 | 命中距离带与走廊 |
| `search_turn_step_deg` | 0.0 | 单步自转角；≤0 取走廊一半，且 ≤ 走廊 |
| `search_turn_wz` | 0.8 | 扫描角速度（rad/s） |
| `search_turn_dir` | +1 | +1 逆时针 / -1 顺时针 |
| `search_turn_timeout` | 3.0 | 单步自转超时（s） |
| `search_scan_timeout` | 45.0 | 整次 360° 扫描超时（s） |
| `search_wait_timeout` | 3.0 | 启动时等里程计（s） |
| `near_search_min_conf` | 0.4 | 近端优先：near_align 最低置信度 |
| `near_confirm_dwell` | 0.2 | 近端目标连续有效多久才切换（s） |

**偏移/确认/打散（`decision.launch`）**：

| 参数 | 板卡当前/默认 | 说明 |
|---|---|---|
| `capture_micro_speed` / `_step_distance` / `_max_steps` / `_settle` | 0.15 / 0.05 / 5 / 0.3 | 偏移速度、单步位移、最大步数 n、停稳 |
| `gate_wait_timeout` | 0.5 | 等一帧新鲜框口反馈（s） |
| `gate_guard_window` / `_min_suitable` / `_timeout` | 0.5 / 2 / 3.0 | 落框前短确认 |
| `capture_backoff_speed` / `_distance` / `_settle` | 0.15 / 0.10 / 0.2 | 打散开始的后退 |
| `capture_push_speed` / `_distance` / `_settle` | 0.30 / 0.10 / 0.2 | 155° 下的前推 |
| `scatter_mid_angle_deg` / `_settle` | 155.0 / 0.5 | 打散中间角与等待 |
| `scatter_turn_deg` / `_wz` / `_dir` / `_timeout` | 360.0 / 2.5 / -1 / 8.0 | 自转角度/角速度/方向/超时 |
| `scatter_rest_angle_deg` / `_settle` | 135.0 / 0.5 | 打散后回常态角 |
| `capture_timeout` | 30.0 | 偏移/打散子动作的总超时（s） |
| `fine_forbidden_dwell` | 0.3 | 危险块压中心区后交给框口的停稳时间（s） |

**落框后微转（`decision.launch`）**：

| 参数 | 默认 | 说明 |
|---|---|---|
| `near_detections_topic` | `/camera2/detections` | camera2 原始检测，decision_node 自己订阅 |
| `post_enclose_enable` | `true` | 关闭微转 |
| `post_enclose_wait_timeout` | 1.0 | 等一帧新鲜检测（s） |
| `post_enclose_window` | 0.5 | 落框后观察窗口（s） |
| `post_enclose_min_hits` | 2 | 有其它物块的最少帧数 |
| `post_enclose_min_score` | 0.5 | 其他物块最低置信度 |
| `post_enclose_class_mask` | 15 | 其他物块类别掩码，默认所有类别 |
| `post_enclose_center_u/v` | 0.5 / 0.77 | 已套物块图像锚点，与 `near_align` 的 `u_center/v_center` 一致 |
| `post_enclose_deadband` | 0.02 | 其他物块质心居中死区；太大会漏转，太小会在两块分居两侧时乱转 |
| `post_enclose_turn_deg` | 6.0 | 固定微转角（deg） |
| `post_enclose_turn_wz` | 0.25 | 微转角速度（rad/s） |
| `post_enclose_settle` | 0.2 | 微转后停稳（s） |
| `post_enclose_timeout` | 3.0 | 总超时（s）；超时只跳过，不会失败 |

旧参数 `max_attempts`、`backoff_view_range_*`、`backoff_view_lateral`、
`backoff_view_stable`、`backoff_segment_distance`、`backoff_unwind_*`、
`capture_suitable_dwell`、`capture_confirm_min_hits`、`capture_max_cycles`、
`capture_slam_*` 已从正式 `decision.launch` 清理；旧节点/旧测试树仍保留代码默认值，
但正式树不再读取这些 launch 项。

#### 2.9.8 验收检查表

| # | 检查项 | 通过标准 | □ |
|---|---|---|---|
| 1 | 框口标定 | `frame_calibrated=true` 后不再出现 `uncalibrated` | ☐ |
| 2 | 固定后退 | 每轮只出现一次 `retreat done`，没有分段/视野窗口日志 | ☐ |
| 3 | 扫描 | 无目标时按 `search_turn_step_deg` 步进，日志有 `rotate step #` | ☐ |
| 4 | 360° 硬失败 | 转满一周无目标出现 `hard failure: full 360 deg scan`，树 FAILURE | ☐ |
| 5 | 搜索命中 | 远端：`target found` 带 range/bearing/map，`target_source=far`，进入 ApproachBlock；近端：`near target detected`，`target_source=near`，直接 FineAlign | ☐ |
| 6 | 近端优先 | 近端先出现时不应再后退/扫描；`TargetSourceIs source=near`，ApproachBlock 不执行 | ☐ |
| 7 | centered 完成 | 两块在中心邻域时 `FineAlign centered` 能结束，不是 15 s 超时 | ☐ |
| 8 | 单块分支 | `GateSuitable true` → `confirm_single` → 落 160° | ☐ |
| 9 | 两块有缝 | `GateSeparable true` → `OffsetCapture step #`；变 single 后确认 | ☐ |
| 10 | 偏移上限 | `capture_micro_max_steps` 用完时 `offset steps exhausted` 后打散 | ☐ |
| 11 | 打散 | `ScatterAction` 完整执行：后退 → 155° → 前推 → 自转 → 135° | ☐ |
| 12 | 循环 | 打散后出现 `RetryUnlessHardFail child failed; retry #`，重新后退搜索 | ☐ |
| 12 | 155° 不判定 | 打散前推时 gate 为 `state=not_135`，没有误判 | ☐ |
| 13 | 回 135° | 下一轮 `flow2_hold` 后 gate 恢复 `single_ok`/`pair_separated` | ☐ |
| 14 | 只框一块 | 最终 135°→160° 前，确认窗口必须通过 | ☐ |
| 15 | 锚点 | `flow2_done` 日志打印 `anchor=(target_x, target_y)` | ☐ |
| 16 | 落框后微转 | 旁边有块时出现 `PostEncloseTurn ... turn CCW/CW`，车转约 `post_enclose_turn_deg` | ☐ |
| 17 | 微转方向 | 其他物块偏右 → 向左（CCW）转；偏左 → 向右（CW）转 | ☐ |
| 18 | 视野干净跳过 | 只有框内目标时出现 `skip: no other block in view`，车不动 | ☐ |

#### 2.9.9 故障排查

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 一直 `no target at ... deg` | 固定后退距离、目标距离带、扫描步长 | 退得不够/太远；`target_range_min/max` 太窄；步长大于走廊 | 调整 `backoff_max_distance`；放宽 `target_range_*`；减小 `search_turn_step_deg` |
| 每轮都 `hard failure` | 现场是否还有 material；`target_class_mask` | 没有目标或类别掩码不对 | 检查 `/block_perception/blocks_camera` 和掩码 |
| 扫描很慢 | `search_turn_wz`、`backoff_view_window`、步长 | 步长太小或观察窗口太长 | 增大步长（≤走廊）或减小观察窗口 |
| 一直 `uncalibrated` | `frame_calibrated` | 没标定或没传 true | 按 2.9.2 标定后置 true |
| 单块被判成 `partial`/`no_target` | `bbox_scale`、`safe_margin`、框口多边形 | 缩放不够；框口偏小；余量太大 | 先调小 `bbox_scale`，再减小 `safe_margin`，最后重标框口 |
| 第二块会被一起套住却仍 `single_ok` | `risk_extra`、`bbox_scale` | 风险区太小 | 增大 `risk_extra`；必要时减小 `bbox_scale` |
| `GateSuitable false` 但看起来只有一块 | `inside/partial/other`、`forbidden` | 框口状态不是 `single_ok`，或危险块在框内 | 看 `frame_gate` 日志；调框口参数 |
| 偏移方向反了 | `adjust_vx/vy` 与车实际移动 | K 增益符号 | 改 `k_vy_u`/`k_vx_v` 符号 |
| 偏移一直 `steps exhausted` | 步长/步数/间隙 | n 太小、单步太短、框口门槛太严 | 增大 `capture_micro_max_steps`/`_step_distance`，或调框口 |
| 偏移后仍压边 | `inside/partial` 变化 | 偏移量不够或方向不对 | 增大步数/步长；检查 K 增益 |
| 打散后仍不合格 | 打散距离/前推/自转 | 打散效果不够 | 增大 `capture_push_distance` 或检查 `scatter_turn_*` |
| 打散后车被顶起 | 155° 降框瞬间物块位置 | 物块在框正下方 | 调整打散起点/前推距离；检查框口标定 |
| `FineAlign` 15 s 超时 | `centered` 是否发布、`err_u/err_v` | 消息未重编译；区域标定不匹配；车被顶住 | 重编译 `FineAlignFeedback`；检查 `near_align` 的 `u_tol/v_tol` 和现场 |
| 一直循环但不硬失败 | 每轮是否都找到目标 | 搜索成功但分支总是打散 | 看 `Gate*` 状态和打散效果；先调框口/偏移 |
| 落框后微转方向反了 | `mean_u` 与车实际转向 | 图像 u 方向与车体左右不一致（相机装反/镜像） | 确认 `/camera2` 无镜像；确认 `k_vy_u` 的符号；必要时把 `post_enclose_turn_deg` 设 0 先关闭 |
| 落框后频繁误转 | `other block in view` 的 `n/mean_u` | 已套块被重复检测；`center_u/v` 与 near_align 不一致；`min_score` 太低 | 调 `post_enclose_min_score`；同步 `post_enclose_center_u/v`；必要时提高 `min_hits` |
| 落框后从不微转 | `skip` 原因 | 视野里看不到邻块（被框挡住）；检测话题没起；`class_mask` 不含邻块类别 | 确认 `/camera2/detections` 有数据；扩大 `post_enclose_class_mask`；必要时增大 `post_enclose_window` |
| 树 FAILURE 后立刻 Idle | `RetryUnlessHardFail` 日志 | 搜索硬失败或外层守卫中止 | 看 `hard failure` 或守卫原因，不是新的成功 |


### 2.10 验收记录

| 日期 | 流程 | 结果 | 备注（实测距离/速度/现象） |
|---|---|---|---|
|  | 流程一 |  |  |
|  | 流程二 |  |  |
|  | 流程三 |  |  |

### 2.11 流程三：运输到本方安全区

完整实现与参数说明见 [`flow3_implementation_notes.md`](flow3_implementation_notes.md)。实车测试只要确认下面几件事。

**前提**：

- `odom_aligned` 在 SLAM 启动位置是 `(0, 0, 0)`；**地图 `+x` = 上电相机/底盘朝向**，
  odom 报出的 yaw 是雷达 yaw（约 -45°），底盘 yaw = odom yaw + `chassis_yaw_offset_deg`；
- `field_status` 已收到，`spawn_id` / `safe_zone` 与实际一致；
- 流程二已经落框 160° 并做完防蹭微转。

**预期日志**：

```text
[flow3_start] / [flow3] transport to safe zone
[TransportToSafeZone:transport] pre-push 0.120 m at 0.080 m/s with frame at 160 deg
[TransportToSafeZone:transport] pre-push done: ...; frame -> 155 deg
[TransportToSafeZone:transport] plan: spawn=... zone=... class=... start_chassis_yaw_map=... rot=... -> stage=(...) yaw=... push_end=(...)
[TransportToSafeZone:transport] translate: err=(...) cmd=(...)
[TransportToSafeZone:transport] staging position reached: err=(...) m; start entry rotation
[TransportToSafeZone:transport] rotate to entry: yaw_err=... cmd wz=...
[TransportToSafeZone:transport] entry yaw reached: err=...; settle before push
[TransportToSafeZone:transport] frame -> 100.0 deg
[TransportToSafeZone:transport] push align: state=centering ... cmd=(...)
[TransportToSafeZone:transport] push alignment done: ...; start push
[TransportToSafeZone:transport] push ...; push done: ...
[TransportToSafeZone:transport] handoff backoff ...
[TransportToSafeZone:transport] transport done ...; handing back to flow2 search
[flow3] delivered; back to flow2 search
```

**验收检查表**：

| # | 检查项 | 通过标准 | □ |
|---|---|---|---|
| 1 | 160° 预推 | 先沿车头推 `flow3_pre_push_distance`，之后才出现 155° 命令 | ☐ |
| 2 | 155° 运输 | 运输全程舵机保持 155°，没有 gate 判定干扰 | ☐ |
| 3 | 对位顺序 | 先 `staging position reached`（err ≤ `flow3_pos_tol`），再 `entry yaw reached`（yaw_err ≤ `flow3_yaw_tol_deg`） | ☐ |
| 4 | 车头方向 | 对位后车头正对目标子区（蓝方物资侧/伤员侧） | ☐ |
| 5 | 100° 推入 | `frame -> 100` 后先出现 `push align` 对中，再 `start push` 直线前推 | ☐ |
| 6 | 推入完成 | `push done` 的里程计位移接近 `flow3_push_distance` | ☐ |
| 7 | 物块落点 | 物块进入正确半区，没有压在中央隔板/围栏上 | ☐ |
| 8 | 交接 | `transport done` 后出现下一轮 `flow2_start`，并回到 135° | ☐ |
| 9 | 不重复检测 | 下一轮搜索出现 `near target suppressed`，没有对着已放下的块 FineAlign | ☐ |

**手调顺序**：先确认 `chassis_yaw_offset_deg` 与实车雷达安装角一致（直行时 map 位移应沿车头方向），
再调 `flow3_stage_distance`（车头离坡道太近就加大），再调
`flow3_push_distance`（块没进区就加大），最后调 `flow3_push_speed` 和
`flow3_stall_*`。出现 `push stalled` 先停车看框/坡道接触，不要直接关掉检测。

---

## 3. 现象诊断与调参指南

这一节按“先定位、再确认、最后调参”的顺序写。流程一的调参见 1.6 / 1.7；本节以流程二为主，
但日志读法和调参原则对两个流程都适用。

### 3.0 先分层定位，不要先改参数

出现问题时按下面四步走：

1. **看树停在哪一步**：日志最后一条带前缀的记录是哪个节点。前缀对应：
   - `[DriveStraightYawHold:departure]`：越障出发（航向闭环）；
   - `[BackOffToView:backoff]`：后退阶段；
   - `[SelectTarget:select]`：选块；
   - `[ApproachBlock:approach]`：粗靠近；
   - `[FineAlign:fine_align]`：近距校准执行；
   - `[near_align]`：近距校准算法本身；
   - `[ServoSet:lift/enclose]`：抬框/落框；
   - `[decision] tree status -> ...`：整树状态。
2. **看这个节点依赖的数据**：
   - 后退/选块/靠近：`/block_perception/odom_aligned`、`/block_perception/blocks_camera`；
   - 近距校准：`/camera2/detections`、`/decision/fine_align_feedback`；
   - 执行：`/decision/cmd_vel`、`/decision/cmd_servo`、`/vehicle/ack`。
3. **确认数据是否“新鲜且合理”**：频率对不对、量程对不对、类别对不对、符号对不对。
   数据不对时改参数没有意义。
4. **最后才改参数**：一次只改一个，幅度 20–30%，记录改前值、改后值和现象变化。

### 3.1 关键日志字段怎么读

| 日志 | 字段含义 | 异常时重点看 |
|---|---|---|
| `[SearchForTarget:search] retreat done: M / D m` | 本轮固定后退完成 | 没有这一行：里程计/驱动问题；M 与 D 差很多：打滑或超时 |
| `[SearchForTarget:search] observe W s (need >=H hits), swept S/360` | 开始一次停稳观察，S 是已转过的角度 | 一直 0 命中：固定后退距离/距离带/走廊不合适 |
| `[SearchForTarget:search] rotate step #N: X deg (swept S/360)` | 按 `search_turn_step_deg` 步进自转 | 步长大于走廊会被节点限制；车不动看 `cmd_vel` |
| `[SearchForTarget:search] target found: class=... range=... bearing=... -> map=(...)` | 选中目标并写出地图锚点 | range/bearing 与车实际是否一致；map 是否跳到别的块 |
| `[GateSuitable:gate_suitable] true/false: state=S inside=I partial=P other=O gap=G` | 单块分支条件 | false 时看 `state`；`inside/partial/other` 是否与 debug 图一致 |
| `[GateSeparable:gate_separable] true/false: ...` | 两块有缝分支条件 | false 时看 `gap`、`state`；贴死/多块应打散 |
| `[FrameGateGuard:confirm_*] suitable hit N/M` / `confirmed single target` / `refuse to enclose` | 落框前短确认 | refuse：窗口内出现两块/其他块/危险块 |
| `[OffsetCapture:offset] step #N/M ... dir=(x, y)` | 第 N 步偏移及方向 | 方向与车实际移动是否一致；`steps exhausted` 说明 n 不够 |
| `[OffsetCapture:offset] success: suitable after offset (N steps)` | 偏移后变单块 | 随后应进入 `confirm_after_offset` |
| `[OffsetCapture:offset] failure: ...` | 偏移失败原因 | `direction unavailable` 查 K 增益；`steps exhausted` 增大 n |
| `[ScatterAction:scatter] backoff/frame lowered/push/spin done` | 打散周期各阶段 | 看是否完整执行；155° 后应无 gate 判定 |
| `[RetryUnlessHardFail] child failed; retry #N` / `hard failure, stop retrying` | 普通重试 / 硬失败终止 | hard failure 是搜索 360° 无目标；普通重试看上一轮失败原因 |
| `SelectTarget ...`（独立调试时） | 候选过滤数量与排序 | 新流程已并入 `SearchForTarget`，正式树不再出现 |
| `ApproachBlock ... range=R bearing=B lock_age=A` | 目标点当前距离、车体系方位、距上次关联的时间 | `bearing` 与车实际左右是否一致；`lock_age` 持续增长说明关联失败 |
| `ApproachBlock ... target locked ... gate error=E` | 首次关联误差 | E 接近 `lock_gate` 说明关联很勉强 |
| `FineAlign ... raw=(vx,vy,wz) cmd=(vx,vy,wz)` | 校准节点建议值 vs 决策层限幅后实际下发值 | raw 与 cmd 差异大：被 `fine_*_max` 限幅 |
| `FineAlign ... centered/ready: ...` | 微调完成方式 | 长期不出现：看 `[near_align]` 的 err/count/state |
| `[near_align] anchor=(u,v) err=(eu,ev) count=C centered=... state=S` | 归一化图像锚点、误差、框内目标数、几何居中标志、状态 | 误差是否收敛、`centered` 是否为 true、`state` 是什么 |
| `[decision] IDLE: waiting (reason)` | 树外看门狗认为不安全的原因 | offline / source / field / estop |
| `DriveStraightYawHold ... traveled=... err=... rate=... mode=...` | 越障阶段的位移、航向误差、角速度、模式 | `err` 是否收敛、`mode` 是否频繁停车转正、`rate` 是否异常大 |

### 3.2 参数在哪改、什么时候生效

| 参数组 | 文件 | 生效方式 |
|---|---|---|
| 流程零越障（速度/距离/航向闭环） | `launch/decision.launch` | decision_node 启动时读取一次；改完重启 decision_node |
| 流程一航向保持（`servo_hold_*`） | `launch/decision.launch` | 同上 |
| 流程一近端接管/打散（`near_*` / `scatter_*`） | `launch/decision.launch` | 同上 |
| 近端触发区（`trigger_*`） | `launch/near_align.launch` | near_align 启动时读取一次；改完重启 near_align |
| 流程二搜索/框口/偏移/靠近 | `launch/decision.launch` | decision_node 启动时读取一次；改完重启 decision_node |
| 近距校准执行（限幅/超时/停稳） | `launch/decision.launch` | 同上 |
| 舵机角度/等待 | `launch/decision.launch` | 同上 |
| 近距校准算法（区域/增益/死区） | `launch/near_align.launch` | near_align 启动时读取一次；改完重启 near_align |

运行中直接 `rosparam set` 不会影响已经启动的节点，也不会影响正在执行的流程；改 launch 后重启对应节点最稳。
参数通过黑板在流程开始时读取，**流程运行中改参数不会即时生效**。

### 3.3 固定后退与扫描阶段

新流程二不再分段倒车、不再用 `backoff_view_*` 判定“看得见”。每轮只做：
固定后退 `backoff_max_distance` → 停稳 `backoff_segment_settle` →
观察 `backoff_view_window`（至少 `backoff_view_hits` 帧命中）→
没有目标就按 `search_turn_step_deg` 步进自转 → 再观察；累计 360° 仍无目标则硬失败。

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 日志有 `retreat`，但车不动 | `rostopic echo /decision/cmd_vel` 是否有负 `linear.x`；串口桥/ACK | 下位机不支持负速度；桥没起；急停/控制源不对 | 先确认倒车链路；不支持负速度要改机构/动作，不要硬调参数 |
| 车向前而不是向后 | `cmd_vel.linear.x` 符号；车实际方向 | 下位机把负值当正；轴映射问题 | 先解决链路；节点固定 `vx=-retreat_speed` |
| 每轮都找不到目标（`no target at ... deg`） | `blocks_camera` 是否有目标；`target_range_*`、`target_corridor_deg`；`backoff_max_distance` | 固定后退距离不合适；目标不在距离带/走廊；类别掩码不对 | 先看 `observe` 的 hits 和 `blocks_camera`；调整后退距离/距离带/走廊 |
| 扫描很慢 | `search_turn_wz`、`search_turn_step_deg`、`backoff_view_window` | 步长太小、角速度太低、观察窗口太长 | 增大步长（≤走廊）或减小观察窗口；步长默认走廊一半 |
| 某一步始终不命中，下一角度才命中 | `search_turn_step_deg` 与走廊；`backoff_view_hits` | 步长接近/超过走廊；观察窗口太短；检测断续 | 减小步长；增大观察窗口；不要把 `backoff_view_hits` 设得太大 |
| 累计 360° 后 `hard failure` | 现场是否还有 material；`target_class_mask` | 没有目标或类别掩码错 | 检查 `/block_perception/blocks_camera` 和掩码；这是硬失败，不会继续退 |
| 扫描方向反了 | 车实际转向与 `search_turn_dir` | 符号填反 | 改 `search_turn_dir`（+1 逆时针 / -1 顺时针） |
| `odometry stale` | `rostopic hz /block_perception/odom_aligned` | 感知栈断流；`odom_timeout` 太短 | 修里程计；不要靠调大 `odom_timeout` 掩盖断流 |
| 后退时把物块拖走 | 框是否在 135°；后退路径 | 135° 框接触物块；路径不干净 | 机构/摆放问题；先人工确认高度和路径 |

### 3.4 选块阶段

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| `no selectable target`，日志 `total=0` | `rostopic hz /block_perception/blocks_camera`；话题名 | 检测没发布；检测超时；`blocks_timeout` 太小 | 修感知；必要时把 `blocks_timeout` 从 0.4 调到 0.6 |
| `total>0` 但 `valid=0` | `rostopic echo -n1` 的 `class_id`、`confidence` | `target_class_mask` 不含该类；`target_min_conf` 太高 | 把 `target_class_mask` 设为需要的位（material=1）；`target_min_conf` 先降到 0.3 确诊 |
| `valid>0` 但 `in_range_corridor=0` | `candidate` 的 `range`、`bearing` | `target_range_min/max` 太窄；`target_corridor_deg` 太小；目标在身后 | 放宽 `target_range` 到 `[0.4, 1.4]`、`corridor` 到 45° 确诊；再逐步收紧 |
| 选中旁边的块，不选正前方 | 候选日志的 `range/neighbors/score` | `isolation_radius` 太小；`target_range_max` 太大；`corridor` 太宽 | 增大 `isolation_radius` 到 0.4–0.5；降低 `target_range_max`；收窄 `corridor` 到 20–30° |
| 选中了 danger | `candidate` 的 `class=1` | `target_class_mask` 包含 bit1 | 把 `target_class_mask` 改成 1（只要 material），不要靠下游兜底 |
| 选中块离实际位置差很多 | 车实际朝向与 `robot=(x,y,yaw)`；里程计是否被搬动/重启 | 里程计 yaw 漂移；SLAM 原点变化 | 重启感知/SLAM 后重试；检查车被搬动后全局坐标是否整体平移 |
| 多个候选分数很接近 | `neighbors` 和 `range` | 目标堆太密；孤立度区分不出来 | 增大 `isolation_radius`；提高 `target_min_conf`；必要时先让车后退/换角度 |

### 3.5 粗靠近阶段

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 原地转圈或转向反了 | `cmd_vel.angular.z` 符号与车实际转向 | 下位机角速度方向相反；bearing 符号 | 先解决链路方向；控制系约定是 `wz>0` 左转 |
| 目标点跳来跳去，锁定到别的块 | `target locked` 后的 `gate error`；`target map` 是否突变 | `lock_gate` 太大；`ema_alpha` 太大；多块相似 | `lock_gate` 从 0.15 降到 0.08–0.10；`ema_alpha` 从 0.3 降到 0.2；提高 `target_min_conf` |
| 靠近很慢 / `timeout` | `range` 是否在减小；`cmd vx` 是否被清零 | `approach_speed` 太小；`bearing>45°` 时一直转；目标点太远 | 提高 `approach_speed` 到 0.15；检查 bearing 是否收敛；必要时增大 `approach_timeout` |
| 冲过头/来回修正 | `range` 在 `standoff` 附近是否反复穿越 | `approach_speed` 太大；`gain` 太大；`align_dwell` 太短 | 降低 `approach_speed`；降低 `approach_gain`；增大 `align_dwell` 到 0.3–0.5 |
| 停在 standoff 但车头没对准 | `bearing` 是否在 `align_tol` 内；`cmd wz` 是否还在动 | `align_tol` 太严；`gain` 太小；目标点在侧面 | 放宽 `align_tol_deg` 到 8–10°；提高 `approach_gain`；注意近距校准可以横移，不必追求完全对准 |
| `target lost for ...` | `lock_age` 增长过程；检测是否还有该点 | 目标出了远端相机范围；`lock_gate` 太小；目标被遮挡 | 提高 `standoff`（不要低于 0.45 m）；增大 `lock_gate` 到 0.2；检查检测频率 |
| `odometry stale` | 里程计频率/话题 | 感知栈断流 | 修里程计；不要靠调大 `odom_timeout` 掩盖 |

### 3.6 近距校准阶段（重点）

先分清是“校准节点没数据”“数据有了但控制不对”“控制对了但判定不对”三类。

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| `no FineAlignFeedback after 3.0 s` | `rosnode list` 是否有 `near_align_node`；`rostopic hz /decision/fine_align_feedback`；`rostopic hz /camera2/detections` | 校准节点没起；话题名不一致；camera2 没出检测；工作空间没 source 导致消息类加载失败 | 启动 `near_align.launch`；核对 `fine_align_topic` 与 `feedback_topic`；检查 `camera2_enabled`；`source devel/setup.bash` |
| `feedback stale` 中途出现 | `near_align` 进程是否还在；`rostopic hz /camera2/detections` | 校准节点崩溃/被杀；相机掉线；检测停发；CPU 卡死 | 修好链路后重跑；决策层已经按 0.3 s 停车，属于保护行为 |
| `state=no_target` 一直不变 | `/camera2/debug_image` 有没有框；`rostopic echo -n1 /camera2/detections` | 近端相机没看到物块；`target_class_mask` 不对；`min_score` 太高；类别误判 | 调整物块位置/光照；`min_score` 从 0.4 降到 0.3；核对类别；确认 camera2 是近端那一路 |
| `state=centering`，误差长期不收敛 | `[near_align]` 的 `err`；`[FineAlign]` 的 `raw/cmd` | K 增益太小；死区太大；决策层限幅把速度压太小 | 提高 `k_vx_v`/`k_vy_u` 到 0.3–0.5；减小 `deadband`；提高 `fine_vx_max/fine_vy_max` 到 0.10 |
| 有速度指令但车不动 | `/decision/cmd_vel` 是否有 `linear.y`；车是否支持横移 | 底盘不支持横移；串口桥/下位机丢指令；限幅后速度太小 | 先确认横移能力；必要时把横移改成原地转+前进；检查限幅 |
| 方向反了（越调越远） | `err` 符号与车实际移动方向 | `k_vy_u` 或 `k_vx_v` 符号反了；相机装斜 | 按 2.7 重新标符号；斜装时填非对角项 |
| 在中心附近来回晃 | `err` 是否反复穿越 0；`cmd` 是否正负交替 | 增益太大；死区太小；`ready_dwell` 太短 | 降低 K 增益；增大 `deadband` 到 0.015；增大 `ready_dwell` 到 0.6–0.8 |
| `state=multi(N)` | debug 图上框内是否真的多块 | 确实多块；重复框/误检；`u_tol/v_tol` 覆盖到了相邻块 | 先增大选块的 `isolation_radius`、收窄 `corridor`；再收紧 `u_tol/v_tol`；误检则提高 `min_score` |
| `state=forbidden` | debug 图上是否有 danger | 框内出现危险目标；类别误判 | 不要关掉门控；换目标/挪车；核对浅蓝 danger 是否被误判 |
| `ready` 太早，物块没真正进框 | debug 图上框中心与区域中心；机构框实际位置 | `u_center/v_center` 标定偏；`u_tol/v_tol` 太宽；锚点选错（center vs bottom） | 按 2.7 重标区域；收紧 `u_tol/v_tol`；切换 `use_bottom_center` 对比 |
| `ready` 太晚或一直不 ready | `err` 最小值能到多少；`count` 是否始终 1 | 区域太严；`ready_dwell` 太长；增益/限幅太小 | 放宽 `u_tol/v_tol` 到 0.08–0.10；减小 `ready_dwell`；提高增益/限幅 |
| `timeout after 15.0 s` | 日志最后的 `state` 和 `err` | 起点太远；增益太小；多块/无目标；限幅太小 | 看 state：`no_target` 修感知；`multi` 修选块/区域；`centering` 修增益/限幅/standoff |
| `raw` 与 `cmd` 差异很大 | 两值对比 | 决策层限幅太保守 | 提高 `fine_vx_max/fine_vy_max/fine_wz_max`，但要确认安全 |
| ready 后抬框把物块带偏 | ready 时物块在图像中的位置；框内间隙 | ready 区域偏前/偏后；物块不在框中心；抬框动作扰动 | 让 ready 中心更靠框中心；收紧 `u_tol/v_tol`；增大 `fine_stop_settle`；增大 `ready_dwell` |

### 3.7 舵机与套取

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 没有 `/decision/cmd_servo` | 流程是否走到 `ready_to_enclose`；日志最后一步 | 前面失败/超时；树在重试；RunOnce 已执行 | 先解决前面阶段；需要重跑时重启 decision_node |
| 收到指令但机构不动 | 串口桥日志；`/vehicle/ack` 的 `result`；供电 | 串口桥没起；舵机 ID 不对；角度超范围；供电/堵转 | 检查 `servo_id=2`、角度 90/160；看 ACK；舵机指令只发一条，没有重发 |
| 角度方向不对或机械干涉 | 机构标定值 | 135/90/160 标定有误；下发角度超范围 | 只使用标定过的角度；超范围会造成干涉/损坏 |
| 抬框时把物块带出 | ready 时的图像位置和框内余量 | 物块太靠框边；抬框动作扰动 | 收紧 ready 区域、让物块更靠中心；增大 `fine_stop_settle`；必要时增大 `ready_dwell` |
| FineAlign ready 后直接下落，框住了两个物块 | ready 前后几秒的 `[frame_gate]`；有没有 `[FrameGateGuard]` 日志 | 搜索成功时只判了一帧；FineAlign 移动/检测跳变后相邻物块进入框口 | 已在 `FineAlign` 后加 `FrameGateGuard`：观察窗口内出现 `inside+partial>=2` 立即失败，由外层重试；不要跳过该节点 |
| 落框没框住物块 | ready 时物块是否真的在框内；落框后现象 | ready 判定偏；物块被抬框带偏；机构间隙 | 回到 2.7 重标区域；放慢/分步抬落；机构问题需机械调整 |
| 套取只执行一次，之后不重跑 | `RunOnce` 状态 | 流程已完成 | 重启 decision_node；这是预期行为 |

### 3.8 整树与重试

新流程二使用 `RetryUnlessHardFail`：普通失败无限重试；只有
`SearchForTarget` 累计 360° 无目标（`hard_fail=true`）才终止整棵树。
`max_attempts` 参数仍在 launch 中，但新树不再使用。

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 树立刻 `FAILURE` | 最后一条 ERROR；`tree status` 前的节点 | 搜索硬失败；里程计缺失；外层守卫中止 | 按对应阶段处理；看 `hard failure` 或 `IDLE` reason |
| 重试次数/循环 | `RetryUnlessHardFail ... retry #N`；`hard failure` | 普通失败会一直重试；`max_attempts` 不再生效 | 不需要改 `max_attempts`；看每次失败原因 |
| 树不动 / `SKIPPED` | `RunOnce` 是否执行过 | 流程已执行完；重新 HOST 不会重跑 | 重启 decision_node |
| 频繁 `ABORT` | `[decision] IDLE: waiting (reason)` | 车辆离线；控制源不是 HOST；急停锁存；FIELD_STATUS 丢失 | 按 reason 修；急停锁存需重启节点 |
| 树 `RUNNING` 但车不动 | 最后一条动作日志；`cmd_vel` | 在等反馈/等里程计；反馈 invalid；速度为 0 | 看 `SearchForTarget`/`FineAlign`/`OffsetCapture` 日志 |
| 树 `RUNNING` 且没有新日志 | CPU/回调是否阻塞 | 大量日志/图像；回调卡住；时钟跳变 | 降日志/关 debug 图；重启节点 |
| 时间戳/超时异常 | `date`、ROS 时间 | 系统时钟跳变 | 重启节点；同步时间 |

### 3.9 调参顺序与幅度

推荐顺序（每一步通过后再进入下一步）：

| 步骤 | 目标 | 主要参数 | 观察 |
|---|---|---|---|
| 1 | 链路正常 | 不调参 | odom/blocks/camera2/feedback/cmd_vel/ack 频率与数值 |
| 2 | 能搜到目标 | `backoff_max_distance`、`backoff_speed`、`backoff_segment_settle`、`backoff_view_window`、`backoff_view_hits`、`target_range_*`、`target_corridor_deg`、`search_turn_*` | `SearchForTarget` 的 `retreat done`、`observe hits`、`no target/hard failure` |
| 3 | 选块合理 | `target_class_mask`、`target_min_conf`、`target_range_*`、`target_corridor_deg`、`isolation_radius` | `target found` 的 range/bearing/map；候选 neighbors/score |
| 4 | 粗靠近稳 | `approach_speed`、`approach_gain`、`approach_max_wz`、`approach_standoff`、`align_tol_deg`、`align_dwell`、`lock_gate` | `range/bearing/lock_age` |
| 5 | 中心邻域完成 | `u_center/v_center`、`u_tol/v_tol`、`ready_dwell`、`k_vx_v`、`k_vy_u`、`deadband_*`、`fine_*_max` | `[near_align]` err/count/state；`FineAlign centered` |
| 6 | 框口分支 | `bbox_scale`、`safe_margin`、`risk_extra`、`min_gap_ratio`、`capture_micro_*`、`gate_guard_*` | `GateSuitable/GateSeparable`、`OffsetCapture`、`confirm_*` |
| 7 | 打散 | `capture_backoff_*`、`capture_push_*`、`scatter_*` | `ScatterAction` 完整周期是否执行 |
| 8 | 落框 | `enclose_angle_deg`、`enclose_settle` | 135°→160° 动作与物块位置 |

原则：

- **一次只改一个参数**，幅度 20–30%；改前记录原值，改后记录现象。
- 先解决“数据不对”，再解决“控制不对”，最后才调“判定阈值”。
- 参数分敏感度：K 增益、舵机角度、速度限幅最敏感；距离/角度阈值中等；超时类不敏感。
- 阈值类参数不要为了“让它过”而无限放宽；先确认为什么没满足。
- 任何情况下不要把 `forbid_class_mask`（danger）关掉来绕过门控。

### 3.10 参数增减效果速查

> 旧版 `backoff_view_*` / `backoff_segment_distance` / `max_attempts` 相关行已不适用；
> 新流程参数见 2.9.7 与 4.4/4.9。

| 参数 | 增大后 | 减小后 | 建议范围 |
|---|---|---|---|
| `backoff_speed` | 退得快，容易冲过观测位 | 退得慢，耗时增加 | 0.10–0.20 m/s |
| `backoff_max_distance` | 给更多找目标的空间，可能撞后方 | 更早失败 | 0.8–1.5 m |
| `backoff_view_range_min/max` | 窗口更宽/更窄，影响候选数量 | 同左 | 0.6–1.3 m |
| `backoff_view_lateral` | 接受更偏的块，容易选到侧前方 | 只接受正前方 | 0.4–0.8 m |
| `backoff_view_stable` | 停得更稳、更慢 | 停得快、易被单帧触发 | 0.2–0.8 s |
| `backoff_segment_distance` | 每段退得更远、停车观察次数少 | 分段更细、总耗时增加 | 0.05–0.20 m |
| `backoff_segment_settle` | 停车后等车稳住的时间更长 | 车未稳就开始观察 | 0.2–0.5 s |
| `backoff_view_window` | 每段观察更久，断续检测更容易累计命中 | 观察更短、更容易漏掉 | 0.4–1.0 s |
| `backoff_view_hits` | 放行更严格，需要更多次命中 | 更容易放行，可能被偶发检测触发 | 2–4 |
| `target_min_conf` | 误检少，可能漏检 | 检出多，噪声多 | 0.3–0.7 |
| `target_range_min/max` | 选块距离范围变化 | 同左 | 0.4–1.4 m |
| `target_corridor_deg` | 允许侧面目标 | 只允许车头方向 | 20–45° |
| `isolation_radius` | 更偏好孤立块 | 忽略邻居数 | 0.25–0.5 m |
| `approach_speed` | 快，易冲过/超时少 | 慢，稳，耗时长 | 0.08–0.18 m/s |
| `approach_gain` | 修正强，易振荡 | 修正弱，收敛慢 | 0.6–1.5 |
| `approach_max_wz` | 转向快，易过冲 | 转向慢 | 0.3–0.8 rad/s |
| `approach_standoff` | 停得远，远端检测稳，近端视野可能不够 | 停得近，近端视野好，远端可能先丢失 | 0.45–0.65 m |
| `align_tol_deg` | 更容易判定对准，实际偏差更大 | 更严格，可能一直不满足 | 3–10° |
| `align_dwell` | 停得更稳、更慢 | 停得快，可能没停稳就走 | 0.1–0.5 s |
| `lock_gate` | 关联容易，可能跳到别的块 | 关联严格，易丢失 | 0.08–0.20 m |
| `lock_timeout` | 容忍更久丢失，可能带偏 | 更早失败 | 1.0–2.5 s |
| `fine_feedback_timeout` | 容忍反馈中断，风险变大 | 更早停车 | 0.2–0.5 s |
| `fine_wait_timeout` | 等校准节点更久 | 更早失败 | 2–5 s |
| `fine_timeout` | 给校准更多时间 | 更早失败 | 10–25 s |
| `fine_vx_max/fine_vy_max` | 微调更快，风险大 | 更稳，可能不收敛 | 0.05–0.10 m/s |
| `fine_wz_max` | 允许更快自转 | 更稳 | 0.3–0.6 rad/s |
| `fine_stop_settle` | ready 后停更久再抬框 | 更快抬框，可能没停稳 | 0.1–0.5 s |
| `fine_min_confidence` | 只接受高置信 ready | 接受更多低置信 ready | 0.0–0.5 |
| `k_vx_v` / `k_vy_u` | 修正更强，易振荡 | 修正更弱，收敛慢 | 0.15–0.5 |
| `deadband_u/v` | 中心附近更不敏感，少抖 | 更敏感，可能抖 | 0.005–0.02 |
| `u_tol/v_tol` | ready 区域更大，容易 ready，精度低 | 更严格，精度高，难 ready | 0.04–0.10 |
| `ready_dwell` | 更稳、更慢 | 更快、风险大 | 0.3–1.0 s |
| `min_score` | 检测更少，噪声少 | 检测更多，误检多 | 0.3–0.7 |
| `assoc_gate` | 跟踪更宽容，易跳 | 更严格，易丢 | 0.08–0.20 |
| `lost_timeout` | 容忍更久丢失 | 更快报丢 | 0.5–1.0 s |
| `lift_settle/enclose_settle` | 等机构更久 | 更快，可能没到位 | 0.8–1.5 s |
| `max_attempts` | 更多重试，耗时增加 | 更早失败 | 1–3 |

### 3.11 诊断命令速查

```bash
rostopic hz /block_perception/odom_aligned /block_perception/blocks_camera /camera2/detections /decision/fine_align_feedback
```

```bash
rostopic echo -n1 /block_perception/blocks_camera
```

```bash
rostopic echo -n1 /camera2/detections
```

```bash
rostopic echo /decision/cmd_vel
```

```bash
rostopic echo /vehicle/ack
```

```bash
rosnode info /decision_node
```

```bash
rqt_graph
```

```bash
rosrun image_view image_view image:=/camera2/debug_image _image_transport:=compressed
```

复现问题时建议先录一段 bag，重点录：`/block_perception/odom_aligned`、`/block_perception/blocks_camera`、
`/camera2/detections`、`/decision/fine_align_feedback`、`/decision/cmd_vel`、`/decision/cmd_servo`、`/vehicle/ack`。

```bash
rosbag record -O flow2_debug.bag /block_perception/odom_aligned /block_perception/blocks_camera /camera2/detections /decision/fine_align_feedback /decision/cmd_vel /decision/cmd_servo /vehicle/ack
```

### 3.12 越障出发阶段

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 一直等里程计 / 直接失败 | `rostopic hz /block_perception/odom_aligned`；话题名 | 感知栈没起；`odom_topic` 不对；里程计中断 | 修里程计；不要靠调大 `odom_timeout` 掩盖 |
| 车走直线但整体方向就是歪的 | `start: yaw0=...` 与实车朝向；里程计起点 | 起步摆放就歪；odom yaw 有偏置 | 重新摆车；确认 `odom_aligned` 原点；流程一视觉会修正一部分 |
| 过坎后车越来越偏，没有修正 | 日志 `err` 是否增长；`cmd wz` 是否给对方向 | yaw 符号反；odom yaw 不跟随实际；`yaw_kp` 太小 | 先确认 yaw 可信；检查 `wz>0` 是否左转；提高 `departure_yaw_kp` |
| 频繁停车→转正→再停 | `yaw disturbance` 出现频率；`rate` 噪声 | `stop_threshold` 太小；kp 太大导致振荡；odom yaw 抖动 | 阈值 8→10–12°；降低 `departure_yaw_kp`；增大 `departure_yaw_kd` |
| 原地转正转不动/超时 | `cmd wz` 是否到 `rotate_max_wz`；轮子是否悬空 | 单轮悬空；`rotate_max_wz` 太小；kp 太小 | 增大 `departure_rotate_max_wz`；确保停车后三轮落地；检查底盘 |
| 最终对准超时 | `final align` 的 `err` 是否收敛 | `exit_tol` 太严；yaw 噪声；转正上限太小 | 放宽 `departure_exit_tol_deg` 到 5°；增大 `departure_align_timeout`；提高转正上限 |
| 流程一冲得太远/太近 | decision 日志 `charge_remaining`；实际停车点 | `departure_distance` 与总 `charge_distance` 不匹配 | 调整 `departure_distance`；保持 `charge_distance` 为总里程 |
| 流程一仍然明显偏航 | 日志 `yaw hold active`；`servo_hold_gain` | 航向保持被设为 0；无里程计；视觉目标短暂有效又把车拉偏 | 确认 `servo_hold_gain>0`；检查 `/block_perception/odom_aligned`；看视觉 bearing 是否异常 |
| 过坎后还压在减速带上 | 实际停车位置 | `departure_distance` 太短 | 增大到 0.8–0.9 m，确保过完最后一条 |
| 车在坎上停住起不来 | 电机电流/轮子打滑；`departure_speed` | 速度太低；停车转正时机不好 | 适当提高 `departure_speed`；减少停车触发 |

### 3.13 流程一：近端接管与打散触发

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 远端丢失后没有 `near servo` | `/decision/fine_align_feedback` 是否有、`near_align` 是否在跑；`/camera2/detections` 是否有目标 | 校准节点没启动；近端没看到目标；反馈过期 | 启动 `near_align`；检查 `camera2` 视野/遮挡；确认触发区参数 |
| 近端接管后横向修正方向反了 | `err_u` 与车实际横移方向 | `near_lateral_gain` 符号反了 | 把 `near_lateral_gain` 改成负值（或检查相机安装方向） |
| 近端接管但车明显画龙 | `err_u` 是否在 0 附近抖动；`near_max_vy` | 增益太大；检测框抖动；死区太小 | 降低 `near_lateral_gain`、`near_max_vy`；增大 `near_vy_deadband` |
| `near target in frame` 一直不出现 | 近端日志 `in_frame`；目标在图像中的位置 | 触发区太窄（`trigger_u_tol` / `trigger_v_tol`）；目标偏出区域；近端横向修正不够快 | 放宽触发区；提高 `near_lateral_gain`/`near_max_vy`；必要时放慢 `cruise_speed` |
| 触发太早/太晚 | `in_frame` 出现的时刻与目标实际位置 | 触发区前后范围不合适；`near_trigger_dwell` 太短/太长 | 调 `trigger_u_tol` / `trigger_v_tol`；调 `near_trigger_dwell` |
| 触发后前冲压得太深/不够 | `scatter push done` 的位移；物块实际位置 | `scatter_extra_distance` 不合适；`scatter_speed` 太高 | 调 `scatter_extra_distance`（0.1–0.3 m）；降低 `scatter_speed` |
| 自转方向反了/角度不对 | 最终 yaw 变化（整圈后应回到原朝向） | `scatter_turn_dir` 符号；`scatter_turn_deg` | 改 `scatter_turn_dir`；调角度 |
| 自转超时 | `scatter spin` 的进度 | `scatter_turn_wz` 太小；角度太大；轮子打滑 | 提高 `scatter_turn_wz`；减小角度；检查底盘 |
| 降框后没等机构到位就前冲 | 日志 155° 指令与前冲的时间差 | `scatter_mid_settle` 太小 | 增大 `scatter_mid_settle` |
| 始终走距离保底、不触发 | 近端反馈是否有效；触发区；横向误差 | 近端没看到/偏出触发区；`charge_distance` 太短，还没进触发区就停了 | 先修近端视野；必要时增大 `charge_distance`/调整 `departure_distance`；放宽触发区 |
| 触发后近端目标丢失 | 近端日志 `no_target`；框是否离开视野 | 前冲后目标出了近端视野，属正常 | 触发已锁存，前冲和自转仍会完成；无需处理 |

### 3.14 流程二：搜索与框口分支

新流程没有回正（unwind）；流程一自转整圈，`spin_yaw_deg=999`。

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| `SearchForTarget` 一直 `no target` | `backoff_max_distance`、`target_range_*`、`target_corridor_deg`、`search_turn_step_deg` | 固定后退距离不合适；距离带/走廊太窄；步长过大 | 调整后退距离；放宽距离带/走廊；减小步长 |
| `hard failure: full 360 deg scan` | 现场目标、掩码 | 没有目标/类别掩码错 | 检查 blocks_camera；确认掩码 |
| 扫描慢 | `search_turn_wz`/`backoff_view_window`/`search_turn_step_deg` | 角速度低、窗口长、步长小 | 增大 `search_turn_wz`；减小观察窗口；步长≤走廊 |
| `GateSuitable false` | `frame_gate` 的 state/inside/partial/other | 框口不是 `single_ok`；危险/其他块压框 | 按 2.9.2 调框口；看 `state` |
| `GateSeparable false` | `state`、`gap` | 两块贴死/压边/多块 | 调 `risk_extra`/`min_gap_ratio`；否则打散 |
| `OffsetCapture direction unavailable` | gate 的 `adjust_vx/vy`；`frame_gate.launch` 的 K | K 全 0 或符号/数值异常 | 检查 `k_vx_*`/`k_vy_*` |
| `offset steps exhausted` | `capture_micro_max_steps`、步长 | n 太小/单步太短 | 增大 n 或 `capture_micro_step_distance` |
| `confirm_single` 不通过 | `inside/partial` 是否抖动 | 两块时隐时现；框口太松/太紧 | 调 `risk_extra`；必要时增大确认窗口 |
| 打散后仍不合格 | 打散距离/前推/自转 | 打散效果不够 | 调 `capture_push_distance`/`scatter_turn_*` |
| `RetryUnlessHardFail` 一直重试 | 每轮失败原因 | 搜索成功但分支总打散 | 先解决框口/偏移/打散，不要试图限制重试次数 |

### 3.15 流程一触发后的打散动作

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 触发后没有降框 | `/decision/cmd_servo` 是否出现 155°；日志 `command servo 2 -> 155.0 deg` | 串口桥没起；跑的是旧版本 | 检查串口桥和 ACK；重新编译部署 |
| 降框后机构没到位就前冲 | 155° 指令与 `scatter push start` 的时间差 | `scatter_mid_settle` 太小 | 增大 `scatter_mid_settle` |
| 前冲距离不对 | `scatter push done` 的位移 | `scatter_extra_distance` 不合适 | 调 `scatter_extra_distance`（0.1–0.3 m） |
| 自转不是整圈 | `scatter spin done` 的角度 | `scatter_turn_deg` 不是 360；`scatter_turn_timeout` 截断 | 确认 360°；提高超时或角速度 |
| 自转时车走弧线 | 自转期间 `cmd_vel` 的 vx/vy | 不是纯自转（旧版本或参数异常） | 正确行为是只发 `wz` |
| 自转方向反了 | 车实际转向与 `scatter_turn_dir` | 符号填反 | 改 `scatter_turn_dir` |
| 打散后没抬回 135° | 自转结束后的 `command servo 2 -> 135.0 deg` | 串口桥/供电；`scatter_rest_settle` 太短 | 检查 ACK；适当增大等待 |
| 打散后物块没有更分散 | 155° 高度、自转半径、物块位置 | 框侧梁没有扫到物块；自转中心偏离 | 调整起点/前冲距离；确认 155° 高度 |

---

## 4. 配置参数详解（按组）

本节覆盖决策层 `decision.launch` 与近距校准 `near_align.launch` 的全部参数。参数流向统一是：
`launch arg → decision_node 私有参数 → 根黑板 → XML 端口 → 节点`，因此**改 launch 后重启节点**即可生效，
不需要重新编译。少数参数名在黑板/端口上不同（例如 `servo_range_min` 在黑板叫 `range_min`，
`target_range_min` 在 `SelectTarget` 端口叫 `range_min`），XML 里的映射见 `bt/main.xml` 与
`bt/flows/capture_blocks.xml`。

### 4.1 运行框架（`tree_file` / `tick_rate` / `zero_on_abort`）

**思路**：这一组决定“跑哪棵树、多久 tick 一次、出事时怎么收尾”。它们不参与策略判断，
但决定了所有节点的时间节奏；tick 太慢会让动作节点发指令的间隔变大，tick 太快只会浪费 CPU。
所有速度节点都是“每个 tick 重发一次指令”，最终由串口桥按 50 Hz 再重发兜底。

| 参数 | 默认 | 解析 |
|---|---|---|
| `tree_file` | `$(find rescue_control)/bt/main.xml` | 启动时加载的行为树文件；正式比赛用 `main.xml`，单流程调试指向 `bt/flows/*.xml`。`rosrun` 直接起节点时必须用 `_tree_file:=...` 传入，否则节点拒绝启动 |
| `tick_rate` | `20.0` Hz | 行为树 tick 频率。动作节点每个 tick 重发一次 `cmd_vel`；与串口桥的 50 Hz 重发是两个独立节奏。调大只会增加 CPU 与日志量，一般不动 |
| `zero_on_abort` | `true` | 树外看门狗中止（离线/非 HOST/急停/无 FIELD_STATUS）时是否补发一帧零速。动作节点在 `onHalted` 里也会补零速，这一项是额外兜底；除非有特殊理由，保持 `true` |

### 4.2 数据源与新鲜度（`odom_topic` / `odom_timeout` / `blocks_topic` / `blocks_timeout`）

**思路**：所有依赖感知的动作节点都遵循“数据新鲜才动、断了就停”。里程计决定“走了多远、目标在哪”，
检测决定“看到什么”；两者分别用最大允许中断时长来判活。里程计断流时动作节点立即零速失败，
检测断流时流程一退化为直行、流程二按各自逻辑失败或继续推算——这是刻意的取舍：
宁可停，不盲走；但视觉丢失时车仍可按里程计继续，因为停下反而会卡在场中。

| 参数 | 默认 | 解析 |
|---|---|---|
| `odom_topic` | `/block_perception/odom_aligned` | 里程计话题，坐标系与 `blocks_camera` 一致（`+x` 前、`+y` 左）。留空则流程一、流程二都会因无里程计失败 |
| `odom_timeout` | `0.5` s | 里程计最大允许中断时长。超过后正在执行的动作节点立即零速并失败；流程启动时若一直没有里程计，后退/靠近节点等待 5 s（固定值）后失败，`FineAlign` 直接判失败。不要为提高容忍度而调大，断流本身就是要停车的信号 |
| `blocks_topic` | `/block_perception/blocks_camera` | 远端相机检测话题（相机系相对量，`forward_m` / `left_m` / `range_m`）。留空则流程一退化为直行，流程二后退/选块/靠近都会失败 |
| `blocks_timeout` | `0.4` s | 检测最大允许中断时长。流程一超时按“无目标”直行；流程二选块直接失败，靠近阶段沿用上次目标点并靠里程计推算 |

### 4.3 流程一：巡航与航向伺服

**思路**：流程一的职责是“从发车点直冲中心区”。远端 `blocks_camera` 可见时用整堆质心方位修正航向；
远端丢失后，用近端 `camera2` 的横向误差继续修正，同时用里程计保持航向；近端也无效时退化为纯航向保持。
末端有两个条件：近端目标进入框内并持续一小段时间，就追加一段前冲 + 固定角度自转来打散；
如果始终没触发，才用里程计直线位移作为最后保底。相机光轴与车头有固定夹角，用一个偏角参数把方位转到车体系。

| 参数 | 默认 | 解析 |
|---|---|---|
| `cruise_speed` | `0.7` m/s | 流程一前进速度。板卡实车当前 0.7 m/s；按场地和减速带情况实测调整（太低可能上不去坎，太高冲击大） |
| `charge_distance` | `2.0` m | 出发点 → 中心的**总**直线位移。正式树里 decision_node 会扣掉 `departure_distance`，流程一实际走 `charge_distance_remaining`；单独跑流程一时走完整的 2.0 m |
| `servo_gain` | `1.5` | 方位误差（rad）到角速度（rad/s）的比例增益。大→修正快但易过冲；小→修正慢、可能一直偏 |
| `servo_max_wz` | `0.5` rad/s | 伺服角速度上限，防止大角度误差时转向过猛 |
| `servo_yaw_offset_deg` | `0.0` | 相机光轴相对车头 +x 的偏角，左正。按 1.2 的相机偏角标定填写；填错会一直朝一侧偏 |
| `servo_range_min` / `servo_range_max` | `0.4` / `1.5` m | 参与质心计算的检测距离带。超出范围的检测不参与，避免把远处/贴脸的噪声拉偏质心 |
| `servo_hold_gain` | `1.0` | 无目标时用 `odom_aligned` yaw 保持进入流程时航向的增益；设 0 关闭，退化为 `wz=0` |
| `servo_hold_max_wz` | `0.5` rad/s | 航向保持的角速度上限 |
| `near_lateral_gain` | `1.0` | 远端丢失后，近端图像 `err_u` → 横移速度的增益；方向反了改符号 |
| `near_max_vy` | `0.2` m/s | 近端横向修正的速度上限 |
| `near_vy_deadband` | `0.01` | 近端 `err_u` 死区，避免中心附近抖动 |
| `near_trigger_dwell` | `0.05` s | 近端目标在框内持续多久才确认触发打散 |
| `scatter_extra_distance` | `0.25` m | 触发后继续前冲的距离 |
| `scatter_speed` | `0.6` m/s | 继续前冲速度 |
| `scatter_push_timeout` | `3.0` s | 前冲超时 |
| `scatter_mid_angle_deg` / `scatter_mid_settle` | `155.0`° / `0.5` s | 打散中间角与降框后等待 |
| `scatter_turn_deg` | `360.0`° | 原地自转角度 |
| `scatter_turn_wz` / `scatter_turn_dir` / `scatter_turn_timeout` | `1.0` rad/s / `1` / `8.0` s | 自转角速度、方向、超时 |
| `scatter_rest_angle_deg` / `scatter_rest_settle` | `135.0`° / `0.5` s | 打散后抬回角度与等待 |

> 这 8 个 `scatter_*` 参数由流程一（`VisionServoCharge`）和流程二（`AdaptiveCaptureSearch`）共用。
> 板卡 `decision.launch` 目前没有这些行，节点使用代码默认值；要在板卡上直接调参，
> 需在板卡 launch 里**新增**同名 arg + param（只加行，不改现有行），或改 `decision_node.cpp`
> 的 `pnh_.param` 默认值后重新编译。

> 打散动作在 `VisionServoCharge` 内部完成：触发 → 降 155° → 前冲 → 自转一周 → 抬回 135°，
> 然后流程一结束，流程二直接开始后退。

### 4.4 流程二：固定后退与扫描（`backoff_*` + `search_*`）

**思路**：流程一结束时车在物块堆里，远端检测太近会看不见。新流程二每轮先沿车体 -x
**固定后退** `backoff_max_distance`，停稳后观察一个检测窗口；没有可选目标就按固定角度
原地自转，每步停稳再观察；累计 360° 仍无目标则硬失败。定角步长默认取
`target_corridor_deg/2`，保证每个方位都有机会落在选目标走廊内。

新流程复用旧的 `backoff_speed`、`backoff_segment_settle`、`backoff_view_window`、
`backoff_view_hits`，但不再使用 `backoff_view_range_*`、`backoff_view_lateral`、
`backoff_view_stable`、`backoff_segment_distance`、`backoff_unwind_*`。

| 参数 | 默认 | 解析 |
|---|---|---|
| `backoff_speed` | 0.35 m/s | 固定后退速度（`vx=-backoff_speed`） |
| `backoff_max_distance` | 0.6 m（板卡） | 每轮固定后退距离。板卡当前 0.6；上次实车第一次退 0.65 m 时目标约 0.67 m（低于目标距离下限），再退 0.32 m 才在 0.75 m 看到，说明可适当增大 |
| `backoff_segment_settle` | 0.30 s | 后退后、每步自转后的停稳时间 |
| `backoff_view_window` | 0.60 s | 每次停稳后的观察窗口 |
| `backoff_view_hits` | 2 | 窗口内至少命中的检测帧数（按帧序号计数） |
| `search_turn_step_deg` | 0.0 | 单步自转角；≤0 自动取 `target_corridor_deg/2`，且限制不超过走廊 |
| `search_turn_wz` | 0.8 rad/s | 扫描自转角速度 |
| `search_turn_dir` | +1 | +1 逆时针 / -1 顺时针 |
| `search_turn_timeout` | 3.0 s | 单步自转超时 |
| `search_scan_timeout` | 45.0 s | 整次 360° 扫描超时 |
| `search_wait_timeout` | 3.0 s | 启动时等里程计超时 |

> 旧参数 `backoff_view_range_*`、`backoff_view_lateral`、`backoff_view_stable`、
> `backoff_segment_distance`、`backoff_unwind_*`、`spin_yaw_deg` 仍留在 launch 中，
> 但新流程不再使用。

### 4.5 流程二：选目标（`target_*` / `isolation_radius`）

**思路**：撞散后多块相似、又都没有 id，所以选块分三级过滤（类别/置信度 → 距离 → 车头走廊），
再用“孤立优先”排序：邻居越少越优先，距离越近越优先，置信度只做轻微加权。
理由是框内的块越孤立，近距校准越容易只框住一个。选中的块会被换算成 `odom_aligned` 地图点写进黑板，
后续靠近只用这个点，不再依赖“最新一帧里排第几”。

| 参数 | 默认 | 解析 |
|---|---|---|
| `target_class_mask` | `1` | 目标类别位掩码：bit0 material、bit1 danger、bit2 core、bit3 casualty。默认只选 material；**永远不要把 bit1（danger）打开** |
| `target_min_conf` | `0.7` | 候选最低置信度。提高减少误检，但可能漏掉远处小目标 |
| `target_range_min` / `_max` | `0.5` / `1.3` m | 选块时允许的距离带。上限应略小于检测有效上限，给靠近过程留余量 |
| `target_corridor_deg` | `35.0`° | 候选必须落在车头前向走廊内（车体系方位）。太宽会选到侧面块，导致要先大角度转向 |
| `isolation_radius` | `0.3` m | 孤立度判定半径：统计该候选周围同类目标的数量。排序分数 `10×邻居数 + 距离 − 0.5×置信度`，分数越小越优先 |

### 4.6 流程二：粗靠近与锁定（`approach_*` / `lock_*`）

**思路**：粗靠近是“追地图点”的纯追踪：每个 tick 把目标点转到车体系，得到距离与方位，
方位误差用比例控制转成 `wz`，距离大于 standoff 就按固定速度前进，偏差大时先原地转。
目标点在靠近过程中会用“同类 + 位置门限”的检测做 EMA 刷新，短暂丢失靠里程计推算；
只有连续丢失超过 `lock_timeout` 才失败。停止条件同时要求“距离够近”和“方位够正”，并保持一小段时间。

| 参数 | 默认 | 解析 |
|---|---|---|
| `approach_speed` | `0.5` m/s | 粗靠近前进速度。靠近越慢，近距校准起点越稳；建议 0.08–0.18 |
| `approach_gain` | `2.2` | 方位误差（rad）到 `wz` 的比例增益。大→对准快、易画龙；小→对准慢 |
| `approach_max_wz` | `0.5` rad/s | 粗靠近角速度上限 |
| `approach_standoff` | `0.2` m | 交接近距校准时的目标距离。太大则近端相机看不到物块，太小则远端检测先丢失；与 `servo_range_min`、近端视野一起确定，0.45–0.65 m |
| `approach_align_tol_deg` | `3.0`° | 停止时允许的方位误差。近端相机可以横移，所以不必追求完全对准；3–10° |
| `approach_align_dwell` | `0.2` s | 距离与方位同时满足后需保持的时长，防止瞬时满足就停 |
| `lock_gate` | `0.15` m | 目标关联门限：只有距当前目标点不超过该值的同类检测才用于刷新目标点。太大可能跟到隔壁块，太小容易丢失 |
| `lock_timeout` | `1.5` s | 连续无匹配检测的最长时间；超过即失败。短暂遮挡靠里程计推算，所以不必设太小 |
| `approach_timeout` | `10.0` s | 粗靠近总超时，兜底防止卡死 |
| `ema_alpha` | `0.3`（未在 launch 暴露） | 目标点刷新系数：新观测权重。越小越平滑、越迟钝。需要改时在 `bt/flows/capture_blocks.xml` 的 `ApproachBlock` 端口加 `ema_alpha="..."` |

### 4.7 流程二：近距校准的执行层（`fine_*`）

**思路**：近距校准算法在独立节点里，决策层只做“执行 + 安全兜底”。这一组参数回答四个问题：
从哪拿反馈、多久没反馈算掉线、等多久算校准节点没起、把反馈速度限到多大。
决策层不判断“框里有没有块”，只信任 `ready_to_enclose` 或 `centered`；但它会校验 `confidence`，
并在反馈中断、里程计失效、超时时立即停车。这样替换校准算法时，这一组参数完全不用动。

| 参数 | 默认 | 解析 |
|---|---|---|
| `fine_align_topic` | `/decision/fine_align_feedback` | 订阅的反馈话题，类型 `rescue_control/FineAlignFeedback`。留空则 `FineAlign` 等不到反馈而失败 |
| `fine_feedback_timeout` | `0.3` s | 反馈最大允许中断。超过即零速失败；应与校准节点发布频率匹配（20 Hz → 50 ms 一帧） |
| `fine_wait_timeout` | `3.0` s | 从 `FineAlign` 开始到收到第一帧反馈的最长等待。校准节点没启动、话题名不对、近端无检测（节点在有检测前不发布）都会走到这里 |
| `fine_timeout` | `15.0` s | 整个近距校准的总超时。多块/无目标/增益太小时会触发，失败后进入重试 |
| `fine_vx_max` / `fine_vy_max` | `0.3` / `0.3` m/s | 对反馈中前后/横移速度的限幅。最终安全上限，即使校准节点给得更大也按此下发 |
| `fine_wz_max` | `0.3` rad/s | 对反馈角速度的限幅 |
| `fine_min_confidence` | `0.3` | `ready_to_enclose` 或 `centered` 生效所需的最低置信度。提高可过滤低质量完成，但可能永远不完成 |
| `fine_stop_settle` | `0.2` s | 完成（ready/centered）后先零速保持该时长，再返回成功进入框口分支，避免带着速度做判断 |
| `fine_forbidden_dwell` | `0.3` s | 危险块压住中心区、无法继续居中时，停稳该时长后返回成功，交给框口分支（通常会打散） |

### 4.7.1 套取前框口复核（`gate_guard_*`）

**思路**：`GateSuitable` / `OffsetCapture` 只代表当时那一帧合适；框口判定后仍要短确认。
新流程在单块分支和偏移分支后各用一次 `FrameGateGuard`：观察窗口内持续读框口反馈，
只要出现过“框内 + 压边 ≥ 2 个目标”，或出现其他类别物块/危险物块压框，立即失败，
落到打散分支，避免把两个相邻物块一起框住。

| 参数 | 默认 | 解析 |
|---|---|---|
| `gate_guard_window` | `0.5` s | 复查观察窗口；窗口内统计 suitable 命中 |
| `gate_guard_min_suitable` | `2` | 窗口内最少 suitable 采样数 |
| `gate_guard_timeout` | `3.0` s | 等框口反馈的总超时；期间没有反馈则失败 |

### 4.8 机构动作：舵机（`servo_id` / `lift_*` / `enclose_*`）

**思路**：套取只有一条动作——135° 常态直接落到 160° 框住，不再先抬 90°。
舵机没有角度反馈，节点只能“发一条指令 + 等待固定时间”当作到位。所有角度必须来自标定值，
超范围会造成机构干涉甚至损坏。

| 参数 | 默认 | 解析 |
|---|---|---|
| `servo_id` | `2` | 舵机编号。实机安装的是 2 号；节点只接受 1/2 |
| `lift_angle_deg` | `90.0`° | 仅 `lift_frame.xml` 机构自检使用，正式流程二不再使用 |
| `lift_settle` | `1.0` s | 自检抬框指令后的等待时间 |
| `enclose_angle_deg` | `160.0`° | 落下框住角度（标定值） |
| `enclose_settle` | `1.0` s | 落下指令后的等待时间 |

标定参考：**常态 135°、打散中间态 155°、抬起 90°（仅自检）、放下框住 160°**。
节点会把角度限制在协议范围 `[0, 270]`，但机制安全范围由标定值决定，不要下发未验证的角度。

### 4.9 失败重试与硬失败（`RetryUnlessHardFail`）

**思路**：新流程二把“搜索 → 靠近 → 校准 → 框口分支”整体放在
`RetryUnlessHardFail` 里。普通失败（搜索软失败、靠近失败、校准失败、偏移失败、
确认失败、打散完成）都会复位子节点并重新从 `flow2_hold` + 固定后退开始，
**不限次数**。唯一硬失败是 `SearchForTarget` 累计 360° 无目标：
它把 `search_hard_fail` 置 true，`RetryUnlessHardFail` 立即让整棵树 FAILURE。

- `flow2_hold` 在循环内部，每轮都先回 135°，修复旧版在重试外面的隐患。
- `max_attempts` 保留在 launch 中，但新树不使用；不要指望它限制循环次数。
- 外层 `ReactiveSequence` 的在线/上位机/急停/场地守卫仍然有效。
- 打散用 `ForceFailure` 包住 `ScatterAction`，保证打散后本轮一定失败并重新搜索。

| 情况 | 结果 |
|---|---|
| 搜索 360° 无目标 | 硬失败，树 FAILURE |
| 搜索软失败（里程计/单步超时/扫描超时） | 重试，重新后退搜索 |
| ApproachBlock / FineAlign 失败 | 重试，重新后退搜索 |
| GateSuitable / GateSeparable 条件不满足 | 落到打散分支 |
| OffsetCapture 失败/步数用完 | 打散 |
| confirm_single / confirm_after_offset 失败 | 打散 |
| ScatterAction 完成 | 本轮失败，重试 |

### 4.10 近距校准算法节点（`near_align.launch`）

**思路**：近端相机（camera2，俯视）没有外参换算，所以不做像素到米的投影，而是在**归一化图像坐标**里
定义一个“框内目标区域”，把选中目标框的锚点调到区域中心。误差经一个可配置的 2×2 增益矩阵
映射成车体速度建议：横移纠横向误差，前后纠纵向误差；相机装斜时填非对角项即可适配，不用改代码。
`ready_to_enclose` 不是“误差够小”一个条件，而是“锚点在区域内 + 框内恰好一个目标块 + 没有危险目标 + 持续一段时间”；
`centered` 只要求“锚点几何居中 + 持续一段时间”，不要求单块、不因危险块置 false，供流程二使用。

**A. 话题**

| 参数 | 默认 | 解析 |
|---|---|---|
| `detections_topic` | `/camera2/detections` | 近端相机原始 YOLO 框话题（`Detection2DArray`，含 `image_width/height` 与像素框） |
| `feedback_topic` | `/decision/fine_align_feedback` | 发布给决策层的话题，必须与 `decision.launch` 的 `fine_align_topic` 一致 |

**B. 类别与质量过滤**

| 参数 | 默认 | 解析 |
|---|---|---|
| `target_class_mask` | `1` | 可作为目标框的类别（bit 掩码）。默认只 material |
| `forbid_class_mask` | `2` | 出现在框内就禁止 ready 的类别。默认 danger；**不要关掉** |
| `min_score` | `0.4` | 参与计算的最低检测分数。低于此的框视为噪声 |

**C. 框内目标区域与判定**

| 参数 | 默认 | 解析 |
|---|---|---|
| `u_center` / `v_center` | `0.5` / `0.77` | 目标区域中心，归一化图像坐标（左上为 0,0）。必须按 2.7 实机标定一次 |
| `u_tol` / `v_tol` | `0.2` / `0.04` | 区域半宽/半高。越大越容易 ready、精度越低 |
| `trigger_u_tol` / `trigger_v_tol` | `0.5` / `0.25` | 流程一打散触发区，比中心邻域宽；目标锚点进入该区域并持续 `near_trigger_dwell` 就触发前冲 + 自转 |
| `ready_dwell` | `0.3` s | 锚点持续在中心邻域内多久才算 ready/centered。防抖 |
| `centered`（反馈字段） | — | 只看几何中心邻域，不要求单块、不因 forbidden 置 false；流程二用它结束 FineAlign |
| `require_single` | `true` | 是否要求区域内的目标框恰好 1 个。多块时状态报 `multi(N)`，不会 ready |
| `use_bottom_center` | `false` | 锚点取框中心（`false`）还是框底边中心（`true`）。物块贴地时底边中心更接近落点，可按实机对比 |

**D. 控制律与限幅**

| 参数 | 默认 | 解析 |
|---|---|---|
| `k_vx_u` / `k_vx_v` | `0.0` / `-0.25` | 归一化误差到前后速度的增益：`vx = k_vx_u·eu + k_vx_v·ev`。默认目标偏下（`ev<0`）时前进 |
| `k_vy_u` / `k_vy_v` | `-0.30` / `0.0` | 归一化误差到横移速度的增益：`vy = k_vy_u·eu + k_vy_v·ev`。默认目标偏右（`eu>0`）时右移（`vy<0`） |
| `vx_max` / `vy_max` | `0.06` / `0.06` m/s | 校准节点内部的建议速度上限；决策层还会再按 `fine_vx_max`/`fine_vy_max` 限一次 |
| `wz_max` | `0.3` rad/s | 预留的角速度上限。当前校准节点不输出自转（`wz=0`），保留字段以便后续算法使用 |
| `deadband_u` / `deadband_v` | `0.01` / `0.01` | 误差死区：小于该值按 0 处理，减少中心附近的抖动 |

**E. 目标跟踪与发布**

反馈消息里的 `target_in_frame`、`err_u`、`err_v` 主要给流程一用：`target_in_frame` 用触发区判定，
`err_u`/`err_v` 是目标锚点相对区域中心的归一化误差。流程二的 `FineAlign` 用
`ready_to_enclose` 或 `centered` 结束，并消费速度建议；`centered` 只要求几何居中，
所以两块同时在中心邻域时也能结束，交给框口分支判断。

| 参数 | 默认 | 解析 |
|---|---|---|
| `assoc_gate` | `0.12` | 跨帧关联门限（归一化图像距离）。上一帧锚点附近该范围内的框视为同一目标 |
| `lost_timeout` | `0.7` s | 跟踪目标消失多久后放弃、重新选目标；同时用于判断检测话题是否断流（超时发 `no_target`） |
| `publish_rate` | `20.0` Hz | 反馈发布频率。必须小于决策层 `fine_feedback_timeout` 的倒数（0.3 s → 3.3 Hz 以上即可） |

### 4.11 上游链路（串口桥，仅列与流程行为相关的）

**思路**：决策层每个 tick 只发一次指令，真正保证下位机持续收到的是串口桥的定时重发；
超时补零速也是桥在做。这一组不在 `decision.launch` 里，完整表见 `src/rescue_control/README.md`
的串口桥小节，这里只列会直接影响流程表现的两项。

| 参数 | 默认 | 解析 |
|---|---|---|
| `vel_rate` | `50.0` Hz | `cmd_vel` 重发频率。重发间隔越小，丢一帧的影响越小 |
| `cmd_vel_timeout` | `0.2` s | 超过该时长没收到新 `cmd_vel` 就补发零速并停发。动作节点异常退出时车靠这一项停下，是最后一道机械安全 |

### 4.12 参数之间的联动关系

单独调一个参数时，注意这几组是耦合的：

- `approach_standoff` ↔ `servo_range_min` ↔ 近端相机视野：standoff 必须让物块既在远端检测带内，
  又落在近端图像里。改 standoff 后要同时确认两侧。
- `fine_feedback_timeout` ↔ `publish_rate`：反馈超时必须明显大于反馈周期，否则正常发布也会被判超时。
- `fine_vx_max`/`fine_vy_max` ↔ `k_vx_v`/`k_vy_u` ↔ `vx_max`/`vy_max`：算法增益决定“想给多大速度”，
  两层限幅决定“实际给多大”。先调增益让方向正确，再调限幅让速度合适。
- `u_tol`/`v_tol` ↔ `u_center`/`v_center`：区域中心偏了，收紧容差只会让 ready 更难；
  先标定中心，再收紧容差。
- `backoff_max_distance` ↔ `target_range_min/max`：固定后退距离决定停车后目标距离；
  停下后目标低于下限或高于上限，搜索都会看不到。先保证搜索能稳定命中，再谈选块。
- `search_turn_step_deg` ↔ `target_corridor_deg`：步长必须不超过走廊；节点会限制，
  但配置时最好直接按“走廊一半”来设，避免某些方位被跳过。
- `capture_micro_max_steps` ↔ 框口 `risk_extra`：偏移 n 步仍不能变单块时，
  先确认是不是框口把第二块算得太宽/太窄，再决定加步数还是调框口。
- `target_range_max` ↔ `backoff_view_range_max` ↔ `approach_standoff`：选块距离上限应大于
  standoff 且不超过检测有效范围。
- `trigger_u_tol`/`trigger_v_tol` ↔ `near_trigger_dwell` ↔ `cruise_speed`：车速越快，目标穿过触发区的时间越短；
  触发区太窄会来不及触发，可放宽触发区或减小 `near_trigger_dwell`。
- `near_lateral_gain`/`near_max_vy` ↔ 近端相机视野：横向修正太弱时目标会偏出触发区；
  太强则容易画龙，先调方向再调幅度。
- `scatter_extra_distance`/`scatter_speed` ↔ `scatter_turn_deg`：前冲把车带到框住位置，自转负责打散；
  前冲太深会顶住物块，太浅则自转时够不到。
- `scatter_turn_deg` ↔ `scatter_turn_timeout`：自转时间 ≈ 角度 / 角速度；超时要留余量。
- 流程一自转为整圈，结束时朝向不变，`spin_yaw_deg=999`，流程二不需要回正；
  回正逻辑仍保留，供将来非整圈动作使用。
- `spin_yaw_deg` 是流程一写入黑板的绝对航向，不是 launch 参数。
- `max_attempts` ↔ 各阶段超时：每次重试都会重新消耗一遍各阶段超时，`max_attempts` 大时整体耗时会成倍增加。

### 4.13 流程零：越障出发（`departure_*`）

**思路**：流程零解决“三轮全向过坎时单轮先上、底盘偏航”的问题。它不参与视觉，只用
`odom_aligned` 的 yaw 做 PD 航向保持；小偏差边走边修，大偏差停车让三轮落地后再原地转正，
最后对准才交给流程一。越障速度独立于流程一的巡航速度，因为板卡巡航是 0.7 m/s，
直接过坎冲击太大。越障距离会从总 `charge_distance` 中扣除，避免流程一多冲一段。

| 参数 | 默认 | 解析 |
|---|---|---|
| `departure_speed` | `0.25` m/s | 越障速度。太快冲击大、偏航猛；太慢可能卡在坎上。建议 0.2–0.3 |
| `departure_distance` | `0.7` m | 从出发点到“过完最后一条减速带”的直线距离。会从 `charge_distance` 扣除 |
| `departure_timeout` | `20.0` s | 越障总超时，兜底防止卡死 |
| `departure_yaw_kp` | `2.0` | 航向误差（rad）到角速度的比例增益。大→修正快、易摆；小→修正慢 |
| `departure_yaw_kd` | `0.10` | 航向角速度阻尼。大→抑制过冲，但太大会迟钝 |
| `departure_yaw_rate_alpha` | `0.30` | yaw 角速度低通系数。越小越平滑、越滞后 |
| `departure_max_wz` | `0.5` rad/s | 边走边修的角速度上限 |
| `departure_deadband_deg` | `0.8`° | 航向误差死区，减少中心附近抖动 |
| `departure_stop_threshold_deg` | `8.0`° | 超过该误差就进入“停车→原地转正”；设 0 关闭该模式 |
| `departure_rotate_max_wz` | `0.4` rad/s | 原地转正的角速度上限 |
| `departure_stop_settle` | `0.15` s | 转正前后停稳时间，避免轮子还在动就继续走 |
| `departure_exit_tol_deg` | `3.0`° | 交给流程一前的最终航向容差 |
| `departure_align_timeout` | `5.0` s | 最终对准超时；超时即失败，不让车歪着进流程一 |
| `charge_distance_remaining` | 计算值 | 不是 launch 参数：`max(0, charge_distance − departure_distance)`，由 decision_node 计算后写入黑板 |

流程一的“无目标航向保持”参数在 4.3 节：`servo_hold_gain` / `servo_hold_max_wz`。
**注意**：`departure_distance` 改大时，流程一实际走的距离会自动变短；总里程仍由 `charge_distance` 控制。

---

## 5. 下一阶段

流程二验收通过后，再讨论带框转运（走向安全区）的边界与设计；新流程沿用同一结构：
`bt/flows/<name>.xml` + 独立验收检查表 + 参数从 launch 注入。
转运可以直接复用流程二里“地图点 + 里程计”的定位思路。
