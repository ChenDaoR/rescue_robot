# 行为树手调验证手册

**先看[新框标定与独立测试](frame_servo.md)**。2 号舵机安全区间为 110°～150°。使能后流程零先发初始化指令，等待完成再越障。

> 用途：行为树决策层每实现一个流程，都先在实机上按本文档验证通过，再进入下一阶段。
> 当前覆盖流程零越障出发、流程一视觉伺服、流程二套取和流程三运输交接。
> 相关代码：`src/rescue_control/bt/`、`src/rescue_control/src/decision_node.cpp`、`src/rescue_control/scripts/near_align_node.py`。

## 当前调试入口

项目负责人已完成单摄链路的实车调试和测试。本轮直接进入行为树适配调试。板端已有 `perception` 启动入口，统一拉起相机、YOLO、近距校准、框口判定和感知定位。使用该入口时复用现有节点。

- **同一摄像头的两条处理路径**：`/camera1/detections` 同时供远端定位和近端图像校准。远端以 `/block_perception/blocks_camera` 及里程计为输入，近端以 `/decision/fine_align_feedback` 和 `/decision/frame_gate_feedback` 为输入。
- **流程零**。先[单独验证初始化、越障和末端对准](#flow0)。
- **流程一**。再[验证单摄质心修正、到距自转和恢复](#flow1)，最后[只联跑零和一](#joint01)。
- **流程二**：单独验证 `SearchForTarget` 的近端优先路径与远端粗靠近路径、两条路径汇入 `FineAlign` 后的框口分支，以及落框后的邻块观察。当前树见 [capture_blocks.xml](../../src/rescue_control/bt/flows/capture_blocks.xml)。
- **流程三**：在流程二已成功套取的前提下，验证运输、推入前图像对中和对中超时的实际行为。当前树见 [transport_safe_zone.xml](../../src/rescue_control/bt/flows/transport_safe_zone.xml)。
- **记录**：以上是待做的行为树验收项。记录输入话题、状态迁移和机械动作。参数按板卡实车档读取，改动前按 [AGENTS.md](../../AGENTS.md) 核对板端基准。文中旧节点和日志保留作历史排查参考。

---

## 流程零和流程一共用的调试准备

**2026-12-14 板端工作区核对版。** 以下描述当前代码行为。单摄链路已由负责人测试，新框下的越障、到距位置和打散效果仍待实车验收。参数表列板端 launch 默认值，现场覆盖值另记。先读 [流程零](#flow0)，再读 [流程一](#flow1)，最后做 [两段联调](#joint01)。

| 本轮要验证 | 入口 | 成功后 | 可能发生的动作 |
|---|---|---|---|
| 仅检查框 | [独立舵机树](frame_servo.md) | 回常态 | 只动舵机 |
| 越障 | [departure.xml](../../src/rescue_control/bt/flows/departure.xml) | 保持 110° | 直行、纠偏、原地对准 |
| 巡航与打散 | [charge_center.xml](../../src/rescue_control/bt/flows/charge_center.xml) | 回 110° | 降框、直行、转向或横移、可能追加前冲、原地旋转 |
| 验证交接 | 本文临时两段树 | 回 110° 后结束 | 先零后一，不套取 |
| 正式比赛 | [main.xml](../../src/rescue_control/bt/main.xml) | 继续首轮绿色物资套取、运输和回场 | **不会在流程一结束时停场** |

### 启动前核对

以下板卡命令由负责人手动执行。命令行用 `$(rospack find rescue_control)`，launch 文件内才用 `$(find rescue_control)`。每个终端先加载环境。先保持遥控接管，确认急停可用、框的全周扫掠区域和前方余量足够。静态检查时架空底盘，位移、航向和物块效果要在清场后落地测。一次只运行一个决策入口，切换前先接管、确认停稳，再退出旧进程。

```bash
cd ~/ROS/rescue_robot
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rospack find rescue_control
rosnode list
```

复用板卡已有的 `perception` 入口。若感知或串口桥尚未启动，分别在独立终端执行对应命令。流程零也需要感知栈提供里程计。避免重复拉起同名节点。

```bash
perception
```

```bash
roslaunch rescue_control serial_bridge.launch
```

```bash
rostopic echo -n 1 /vehicle/online
rostopic echo -n 1 /vehicle/state
rostopic echo -n 1 /vehicle/field_status
rostopic hz /block_perception/odom_aligned
```

`hz` 和持续监听用 Ctrl+C 结束。低频状态话题可能需要等待下一帧。启动决策后先核对 `loaded tree` 路径、参数和发布者，再按现场规程切 HOST。**若已经满足使能条件，启动就可能动作。**

```bash
rosparam get /decision_node/tree_file
rostopic info /decision/cmd_vel
rostopic info /decision/cmd_servo
rostopic echo /decision/cmd_servo
```

另开终端看速度或提前录包。记录日志时同时保留实际动作视频，便于区分下发、机械到位和车体打滑。

```bash
rostopic echo /decision/cmd_vel
```

```bash
rosbag record -o /tmp/flow01 /rosout /vehicle/online /vehicle/state /vehicle/field_status \
  /block_perception/odom_aligned /block_perception/blocks_camera /camera1/detections \
  /decision/fine_align_feedback /decision/cmd_vel /decision/cmd_servo /vehicle/ack
```

### 如何判断等待、失败和结束

- [决策节点](../../src/rescue_control/src/decision_node.cpp) 默认 20 Hz。每次 tick 前检查在线、急停未锁存、控制源 HOST（1）、已收到场地状态。独立树也受此约束。`IDLE` 看括号内原因，`ARMED` 后执行。场地状态检查的是是否收到过。
- 运行中失去条件会 `ABORT`、中止树，默认补零速。普通条件恢复后可重新使能。急停锁存需先排除现场风险，再按现场规程复位并重启决策节点。
- 两棵子树都是 `RunOnce → RetryUnlessHardFail(false) → Sequence`。顺序节点依次等待前一项成功。**成功只跑一轮，失败没有次数上限**。[重试节点](../../src/rescue_control/src/bt_nodes/retry_unless_hard_fail.cpp) 在下个周期从本流程开头执行，重发舵机并重新取起点。看到 `child failed; retry` 应先接管，防止在当前位置又走一整段。根树 `FAILURE` 或 tick 异常则停止，排障后重启。
- 两段运动开始时最多等约 5 s 获取里程计。行驶中 `odom_timeout=0.5` s，失效停车并返回失败。舵机等待按时间完成，不能据此证明机构到位。两段的位移均按各自起点到当前点的平面直线距离计算，横移也计入。
- 临时覆盖用 `参数名:=值`，仅本次 launch 生效。重新试跑要退出并重新启动决策。只改运行中的参数服务器不会刷新树内黑板。每次只改一项，记录原值和结果。

<a id="flow0"></a>

## 0. 流程零 · 初始化与越障出发

**目标**是框保持抬起，车越过最后一条减速带，停稳且朝向接近本轮起步方向。控制器按位移判断越障完成，不检测减速带或场地中心。起步就摆歪时，即使最终航向误差为零，车仍可能偏离中心。

![流程零的初始化、直行、制动转正和末端对准](images/flow0_departure.svg)

### 0.1 按行为节点读执行过程

| 顺序 | 行为与判据 | 实车观察 |
|---|---|---|
| 1 | `LogMessage` 输出 `[flow0] cross obstacle departure`。[ServoSet](../../src/rescue_control/src/bt_nodes/servo_set.cpp) 的 `init_frame` 给 2 号发 110°，等待 1.0 s | 每次尝试先抬框，等待后才发前进指令。上电至使能前由固件决定姿态 |
| 2 | [DriveStraightYawHold](../../src/rescue_control/src/bt_nodes/departure.cpp) 获得新鲜里程计后记录 x₀、y₀、yaw₀，开始运动计时 | `start: yaw0` 对照车头方向，第一帧直行 |
| 3 | 直行时按起始航向修正。偏差超过 15° 时先发零速，再停 0.15 s | `yaw disturbance` 后应停止前进 |
| 4 | 原地转至误差绝对值 ≤ 3°，零速停 0.15 s 后继续直行 | `rotate in place → rotation done → resume straight`，起点不变。小偏差时跳过这一步 |
| 5 | 位移 ≥ 0.70 m 进入最终对准。停止平移，仍偏则原地转，进入 ±3° 连续 0.15 s 才成功。出界会重新计稳定时间 | `distance reached → aligned → departure done`，已满足角度时可直接停稳 |
| 6 | `LogMessage` 输出 `[flow0] departure finished` | 独立树至此完成，联跑才进入预降框 |

**纠偏怎么算。** 航向误差为 yaw₀ 减当前 yaw，折回 ±π。用相邻新里程计的航向变化除以接收间隔估算角速度，再以 0.30 的新值权重低通。角速度命令为 `kp × 误差 − kd × 滤波角速度`，按当前模式限幅。直行时只有误差 ≤ 3° **且**角速度绝对值 < 0.02 rad/s 才直接置零。大偏差原地转正的退出看死区，末端对准看独立的出口容差。总超时从获得起点起算，包含纠偏和末端对准。

### 0.2 单独运行

先按共用准备检查。若只想确认 110° 位置和等待，可单独加载抬框树。它使用 `lift_angle_deg`，初始化使用 `init_angle_deg`，两者当前同为 110°。退出后再启动越障树。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flows/lift_frame.xml"
```

第一次可在平地短距离验证方向和停车，再用实际距离过坎。以下两条二选一，短程示例不用于判断能否过坎。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flows/departure.xml" \
  departure_speed:=0.20 departure_distance:=0.30
```

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flows/departure.xml"
```

```bash
rosparam get /decision_node | grep -E 'departure_|init_angle_deg|servo_id|lift_settle|odom_timeout'
```

### 0.3 参数与调试顺序

<a id="params0"></a>

| decision.launch 参数 | 板端默认 | 怎么调 |
|---|---:|---|
| `servo_id` / `init_angle_deg` / `lift_settle` | 2 / 110° / 1.0 s | 先查举框和过坎净空，实测动作未完成再增加等待 |
| `departure_speed` / `departure_distance` | 0.50 m/s / 0.70 m | 先量到最后一轮落地的距离，再调速度。检查打滑导致的里程偏差 |
| `departure_timeout` / `departure_align_timeout` | 15 / 5 s | 前者覆盖整段运动，后者限制末端纠偏。先排除卡滞、里程计中断 |
| `departure_yaw_kp` / `departure_yaw_kd` | 5.0 / 0.10 | 偏差收敛慢先查是否限幅，再小步提高比例增益。反复过冲先降比例，再单独调阻尼 |
| `departure_yaw_rate_alpha` | 0.30 | 越小越平滑，响应也越迟。先观察里程计更新间隔 |
| `departure_max_wz` / `departure_rotate_max_wz` | 2 / 2 rad/s | 分别限制边走边修、原地及最终转正。先分清发生在哪段 |
| `departure_deadband_deg` / `departure_stop_threshold_deg` | 3° / 15° | 死区控制小幅抖动，大阈值决定何时制动。阈值设 0 会关闭中途停车转正 |
| `departure_stop_settle` / `departure_exit_tol_deg` | 0.15 s / 3° | 前者也用于出口稳定等待。车还在晃就交接时先检查等待和真实角速度 |

### 0.4 常见问题与验收

| 现象 | 先查什么 | 判读与处理 |
|---|---|---|
| 舵机反复初始化，底盘没走 | `waiting for odometry`、`retry` | 核对话题来源与间隔。恢复数据前先接管 |
| 直线很稳却偏向一侧 | 起点车头、地面基准线、yaw₀ | 重新摆位。此段无相机纠偏，也不修横向位置 |
| 过坎反复停车或越转越偏 | `err`、`rate`、`wz` 与真实转向 | 先核对 yaw 正负、跳变和轮胎接地，再调速度与增益 |
| 日志到距但后轮还在坎上 | 实测落地点与 odom 位移 | 区分空转和距离不足。修改距离后重新核算流程一剩余量 |
| 末端来回摆或超时 | `final align`、总耗时、进入容差后的稳定时间 | 分辨总超时和末端超时。先收敛振荡，再调整容差 |

- [ ] 平地验证先 110° 后移动，无视觉输入也可完成本段。
- [ ] 实际过坎无刮碰，记录峰值偏航、停车转正次数、全轮落地位置和末端误差。
- [ ] 独立树完成后无重复起步、无 145°。联跑时确认停稳后才降框。

<a id="flow1"></a>

## 1. 流程一 · 单摄质心伺服、到距自转

负责人确认的新方案为 **预降框 → 单摄质心修正航向并前进 → 里程计到距停车 → 原地自转 → 恢复搜索姿态 → 下一阶段**。流程一不再读取近端校准反馈，不横移、不判断图像到达、不追加前冲。

![流程一的判断顺序](images/flow1_priority.svg)

### 1.1 节点与执行顺序

| 顺序 | 行为节点 | 实际行为与日志 |
|---|---|---|
| 1 | LogMessage | 输出 `[flow1] charge toward center` |
| 2 | ServoSet:precharge_frame | 按 `scatter_mid_angle_deg` 发 145°，等待 `scatter_mid_settle` 0.2 s |
| 3 | VisionServoCharge 等待里程计 | 新鲜里程计到来后记录起点位置和起始 yaw。最多等约 5 s，超时停车失败 |
| 4 | 质心视觉伺服 | 单摄 `blocks_camera` 质心修正角速度，保持巡航速度，vy 恒为 0。日志 `target acquired` 和 `progress` |
| 5 | 到距 | 起点到当前位置的平面直线位移达到目标，先发零速，日志 `distance reached` |
| 6 | 原地自转 | vx、vy 为 0，按 `scatter_turn_*` 执行，日志 `scatter spin` |
| 7 | 恢复搜索角 | 停车，发 110°，等 0.2 s。日志 `scatter spin done`、`scatter done` |
| 8 | LogMessage | 输出 `[flow1] charge finished`。独立树成功结束，正式树进入首轮绿色物资套取与运输 |

[行为树](../../src/rescue_control/bt/flows/charge_center.xml)仍使用 RunOnce 和失败重试。失败会在当前位置重新取起点再执行本流程。发生异常先接管并排查，不等待反复冲行。决策使能、急停、里程计超时和运动超时仍然生效。

### 1.2 质心与方向怎样计算

[VisionServoCharge](../../src/rescue_control/src/bt_nodes/servo.cpp)只使用 `/block_perception/blocks_camera`。底层仍来自 camera1，与流程二共用单摄链路。

1. 检测帧年龄不超过 `blocks_timeout`。筛掉非有限的前向、左向、距离和置信度，以及距离带以外的检测。此处沿用整堆质心，不另按类别选单块。
2. 每个检测权重为 `max(0.05, confidence)`。分别加权求 `forward_m` 和 `left_m` 的均值，再计算 atan2(左向均值, 前向均值)。
3. 加 `servo_yaw_offset_deg` 后折回 ±π，乘 `servo_gain` 并按 `servo_max_wz` 限幅。车体系左为正，正角速度表示逆时针。
4. 方位误差绝对值超过 1.05 rad 时暂时停止前进，只转向。其余情况以 `cruise_speed` 前进。
5. 没有有效质心时继续前进，按本轮起始航向保持方向，日志 `target lost`、`yaw hold active`。保向增益设 0 则不主动纠偏。此行为沿用现有处理，需要在空场单独验收。

相机偏角可在静止时把一块放在车头正前约 0.8 m，读取 forward、left 算方位。若稳定为 +5°，补偿初值取 −5°，随后验证左右摆块的修正方向。先核对上游坐标是否已经转换，避免重复补偿。

### 1.3 距离与自转判据

| 项目 | 判据与边界 |
|---|---|
| 联跑距离 | `max(0, charge_distance − departure_distance)`，板端默认 2.00 − 0.70 = 1.30 m |
| 独立距离 | 单独加载流程一直接用 charge_distance，默认 2.00 m。从坎后复现联跑需显式设 1.30 m |
| 位移含义 | 从本段起点到当前位置的平面直线距离，不是累计轨迹长度。只扣配置中的越障距离，不补偿打滑 |
| 正常到达 | 唯一条件是位移达标。物块进入画面、ready、target_in_frame 均不能提前触发或延长行程 |
| 巡航超时 | 距离 / max(速度, 0.05) × 1.5 + 6 s。默认联跑约 8.79 s，独跑约 10.29 s |
| 旋转 | 累加相邻里程计 yaw 的折回增量，默认顺时针 360°，速度 2.5 rad/s，容差 2°，8 s 超时 |
| 恢复 | 110° 等 0.2 s，无舵机角反馈，实际到位由现场观察。spin_yaw_deg 仍输出 999 占位 |
| 异常 | 里程计超时、巡航或自转超时均停车失败。中止不保证恢复框角 |
| 剩余量为零 | 预降框仍执行，随后跳过运动和恢复，不用这种配置测试停车 |

![流程一的姿态与动作顺序](images/flow1_scatter.svg)

### 1.4 独立调试命令

按共用准备启动串口桥和已有 perception，保持遥控接管。流程一不需要 near_align 或 frame_gate 的反馈，流程二仍需要，原感知栈可继续运行。

```bash
rostopic hz /block_perception/odom_aligned
```

```bash
rostopic echo -n 1 /block_perception/blocks_camera
rosparam get /decision_node/tree_file
```

先在清空的短程场地验证。该命令完成 0.30 m 后仍会旋转一圈。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flows/charge_center.xml" \
  charge_distance:=0.30 cruise_speed:=0.20
```

从坎后标记点复现正式树的 1.30 m 巡航，退出旧决策后执行。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flows/charge_center.xml" \
  charge_distance:=1.30
```

```bash
rosparam get /decision_node | grep -E 'charge_distance|cruise_speed|servo_|scatter_turn|scatter_rest'
```

### 1.5 参数与调参建议

<a id="params1"></a>

以板卡 launch 为参数基准，运行参数可能有临时覆盖。按方向、距离、速度、自转效果逐项调整。旧 near_*、scatter_extra_distance、scatter_speed、scatter_push_timeout、scatter_spin_* 参数在配置中保留供兼容或其他节点使用，流程一不再传入这些端口。

| 参数 | 板端默认 | 调整方法 |
|---|---:|---|
| cruise_speed / charge_distance | 0.70 m/s / 2.00 m | 先量起点至目标区距离，分清单跑与联跑。实车确认打滑及停车偏差 |
| odom_timeout / blocks_timeout | 0.50 / 0.40 s | 先排查话题频率和延迟，里程计失效停车 |
| servo_range_min / servo_range_max | 0.20 / 1.70 m | 按相机可靠测距区间筛选，观察靠近后质心何时失效 |
| servo_yaw_offset_deg | 0° | 固定偏向先核坐标和相机偏角 |
| servo_gain / servo_max_wz | 1.5 / 1 rad/s | 左右摆先降低增益，再检查角速度限幅和检测抖动 |
| servo_hold_gain / servo_hold_max_wz | 1.0 / 0.7 rad/s | 无有效质心时保持起步航向，先检查 yaw 方向，增益 0 关闭 |
| scatter_mid_angle_deg / scatter_mid_settle | 145° / 0.2 s | 冲行前的打散角与等待。核对新框视野与实际机构动作 |
| scatter_turn_deg / scatter_turn_dir | 360° / −1 | 方向 +1 逆时针，−1 顺时针。角度 ≤ 0 或 > 720 会回退 360 |
| scatter_turn_wz / scatter_turn_timeout | 2.5 rad/s / 8 s | 比较真实扫开效果、累计角和打滑。角速度越低需重新核对超时 |
| scatter_rest_angle_deg / scatter_rest_settle | 110° / 0.2 s | 转完恢复搜索，观察停止及机构稳定时间 |

### 1.6 常见问题

| 现象 | 先查 | 处理 |
|---|---|---|
| 没目标还前进 | yaw hold 日志、目标距离带及数据年龄 | 当前保留丢目标保向，空场记录方向是否稳定 |
| 车头修正相反 | left_m、补偿后方位、实际角速度符号 | 静态左右摆块，再检查坐标转换与底盘方向 |
| 物块很近但还在走 | progress 位移和起点 | 图像不判到达。调整实际巡航距离前确认单跑与联跑参数 |
| 改触发区或追加前冲没效果 | 实际树文件 | 已移除这些分支，使用 charge_distance 和 scatter_turn_* |
| 到距后仍平移 | decision/cmd_vel 发布者、日志 | 此阶段 vx、vy 必须为 0，核查旧进程和底盘执行 |
| 自转一直转不完 | 累计角符号、里程计中断、车轮打滑 | 先对照实际运动，再调整角速度或超时 |
| 又从头冲行 | retry 前第一条错误 | 接管，检查里程计及超时，重新摆车后重启 |

### 1.7 独立验收清单

主机隔离 ROS 回环已验证质心左右转向、近端信号无效、无目标保向、到距后仅旋转、跨 ±π 累计一圈、145 → 110 恢复及一次完成。另验证了里程计中断、自转超时和切回遥控停车。测试使用模拟输入，以下实车项目仍为未验证。


- [ ] 未到距时，即使近端反馈 target_in_frame=true，也不提前自转、追加前冲或横移。
- [ ] 左右偏置物块能产生对应方向的质心修正。无目标时保向，所有阶段 vy=0。
- [ ] 到达设定位移后先零速，再原地旋转。实测实际停车位置和距离误差。
- [ ] 转角按累计 yaw 判断，跨 ±π 正常；vx、vy 始终为 0。
- [ ] 舵机仅按 145 → 110 执行，转完等待后独立树成功结束，不进入套取。
- [ ] 里程计中断、中途接管、自转超时能停车，异常重试行为符合预期。
- [ ] 完成单跑后按下一节只联跑零和一，观察交接和实际打散效果。

<a id="joint01"></a>

### 1.8 只联跑流程零和一

两段单独验收后再做。以下命令在当前终端生成临时 XML，直接复用正式树前两段的端口映射，保留外层决策使能检查。临时树不含正式树的采集装饰器、首轮套取或后续循环。生成文件不会启动车辆。确认输出路径和 XML 后再执行下一条。

```bash
FLOW01_DIR=$(mktemp -d)
python3 - "$(rospack find rescue_control)/bt" "$FLOW01_DIR/flow01.xml" <<'PY'
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
bt = Path(sys.argv[1]).resolve()
main = ET.parse(bt / "main.xml")
nodes = main.findall(".//BehaviorTree[@ID='MainTree']//ReactiveSequence/Sequence/SubTree")[:2]
if [node.get("ID") for node in nodes] != ["Departure", "ChargeCenter"]:
    raise SystemExit("Unexpected main tree layout")
root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="Flow01")
for name in ("departure", "charge_center"):
    ET.SubElement(root, "include", path=str(bt / "flows" / (name + ".xml")))
seq = ET.SubElement(ET.SubElement(root, "BehaviorTree", ID="Flow01"), "Sequence")
seq.extend(nodes)
ET.ElementTree(root).write(sys.argv[2], encoding="utf-8", xml_declaration=True)
print(sys.argv[2])
PY
cat "$FLOW01_DIR/flow01.xml"
```

在同一终端手动启动。若文件生成失败，先核对主树结构，切勿省略 `tree_file`。

```bash
test -s "$FLOW01_DIR/flow01.xml" && roslaunch rescue_control decision.launch \
  tree_file:="$FLOW01_DIR/flow01.xml"
```

- [ ] 日志中 `charge_remaining=1.30 m`，流程零从 110° 起步。核对 `departure finished` 先于 `precharge_frame`。
- [ ] 末轮平稳落地后才发 145°。记录实际降框位置、冲中心方向与到距位置。
- [ ] 转完回 110°，看到 `[flow1] charge finished`，底盘静止，未进入套取。
- [ ] 未覆盖的质心修正、丢目标保向或异常分支单独标记。不要用一次联跑代替独立验收。

### 1.9 反馈与复测记录

| 日期 / 轮次 | 树与临时覆盖参数 | 现场摆放 | 关键量 | 结果 / 下一次只改哪一项 |
|---|---|---|---|---|
| 待测 | 流程零 | 起点、减速带 | 实际距离、最大偏航、纠偏次数、出口误差 | |
| 待测 | 流程一 | 物块位置、框遮挡 | 质心偏角、到距位置、累计角 | |
| 待测 | 两段联跑 | 同一起点 | 降框位置、最终朝向、打散分布、日志文件 | |

每次反馈附上异常前后日志、运行参数和预期动作。下一轮先按负责人选定的行为修改代码，复核同一组场景，再更新流程图、参数与验收结果。

---


## 2. 流程二：套取物块（宏观框架）

> 本节示例日志里的数值来自早期主机默认；实机以板卡 `decision.launch` / `near_align.launch` 的实际值为准。

### 2.1 当前流程

1. 以 110° 常态开始。`SearchForTarget` 后退并扫描，优先使用稳定的近端反馈。有近端目标时直接进入 `FineAlign`。远端目标先由 `ApproachBlock` 粗靠近，再进入 `FineAlign`。
2. 近距校准后由框口反馈决定后续动作。单块经 `GateSuitable` 和 `FrameGateGuard` 确认，可分离时经 `GateSeparable` 和 `OffsetCapture` 微调后再确认，其余情况打散并重试本轮。
3. 单块确认通过后，从 110° 直接落到 145° 框住目标，再由 `PostEncloseTurn` 按近端检测观察邻块。

后续小节中的 `BackOffToView`、`SelectTarget`、`AdaptiveCaptureSearch`、`max_attempts` 和旧版先抬后落动作属于旧版流程。当前联调按上面的节点与顺序记录。

### 2.2 前提检查

1. 复用已验证的单摄感知栈。需要定位行为树输入问题时，查看以下话题的新鲜度与内容：

   ```bash
   rostopic hz /block_perception/odom_aligned
   ```

   ```bash
   rostopic hz /block_perception/blocks_camera
   ```

   ```bash
   rostopic hz /camera1/detections
   ```

   频率以当前板卡实测为准。确认有目标与无目标帧能正常流转，并检查行为树所用反馈是否新鲜。

2. 确认近距校准和框口判定反馈。仅在分开调试、且统一入口没有启动这些节点时，由负责人手动启动 `near_align.launch`：

   ```bash
   roslaunch rescue_control near_align.launch
   ```

   ```bash
   rostopic hz /decision/fine_align_feedback /decision/frame_gate_feedback
   ```

   预期约 20 Hz。节点启动后如果还没有收到任何 `camera1/detections`，不会发布反馈；
   决策层等待 `fine_wait_timeout`（默认 3 s）后会失败重试。

3. 串口桥已启动，实车能收到速度指令（同流程一）。

4. 使用板端现有近距与框口参数作为联调基准。出现对中或框口判定偏差时，再按 2.7 和 2.9.2 复核。

5. **倒车确认**：流程二第一步用负 `linear.x` 倒车。如果实车下位机不支持倒车，
   先记录下位机反馈和 `SearchForTarget` 的后退阶段日志，由负责人确认底盘能力后再调整流程。

### 2.3 启动

正式比赛树会依次运行流程零、流程一、首轮物资任务和后续循环。只调前两段时使用[临时两段树](#joint01)。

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

[BackOffToView:backoff] backing 0.10 / 0.70 m, visible=1 nearest=0.95 m, cmd vx=-0.500
[BackOffToView:backoff] view ready: count=2 nearest=0.95 m after 0.30 s, backed 0.20 m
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
[ServoSet:enclose] command servo 2 -> 145.0 deg, settle 1.00 s
[ServoSet:enclose] settle done after 1.05 s
[flow2_done] [flow2] block enclosed
[decision] tree status -> SUCCESS
```

### 2.5 验收检查表

| # | 检查项 | 判据 | 结果 |
|---|---|---|---|
| 1 | 远端定位反馈 | `/block_perception/blocks_camera` 持续发布，记录实测频率 | ☐ |
| 2 | 单摄检测反馈 | `/camera1/detections` 持续发布，记录实测频率 | ☐ |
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
| 13 | 套取时序 | 框口确认后直接 `ServoSet:enclose` 145° | ☐ |
| 14 | 套取时不走 | 两条舵机指令期间车速为零 | ☐ |
| 15 | 校准节点掉线 | 中途停掉 `near_align`：0.3 s 内停车并失败 | ☐ |
| 16 | 无反馈保护 | 不启动 `near_align`：等 3 s → 重试 → 树 FAILURE，舵机不动 | ☐ |
| 17 | 中途中止 | 运行中切回遥控（`source=0`）：`ABORT`，车立即停 | ☐ |
| 18 | 重试次数 | 改 `max_attempts:=1/2`，日志中的后退次数与配置一致 | ☐ |
| 19 | 交接姿态 | 正式树中流程一自转后恢复 110°，随后进入首轮物资任务 | ☐ |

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
   roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true
   ```

   ```bash
   rosrun image_view image_view image:=/camera1/debug_image _image_transport:=compressed
   ```

2. 把一块 material 物块摆到**框内期望的最终位置**（框中心略靠前），读 debug 图上框的中心；
   换算成归一化坐标 `(u, v) = (像素 x / 宽, 像素 y / 高)`。
3. 把 `u_center` / `v_center` 填进 `near_align.launch`；`u_tol` / `v_tol` 先取 0.05–0.08。
4. **方向标定**：把物块放在区域中心**左侧**，看车是否向左横移；放在**远处**，
   看车是否前进。方向反了就把 `k_vy_u` / `k_vx_v` 的符号反过来。
5. 标定完成后，日志里 `anchor` 应能在几秒内收敛到 `(u_center, v_center)` 附近，
   且 `count=1`、`state=ready`。

### 2.8 已知行为与坑

- **流程二入口**每轮由 `flow2_hold` 主动将套取框恢复到 110°。


- **倒车未验证**：当前按 `vx=-backoff_speed` 实现；下位机不支持负 `linear.x` 时需要改后退策略。
- **交接航向**。流程一输出占位值 999.0，不要求先反向旋转一圈。
- **近端相机未标定**：本节点不做像素到米的换算，只用归一化图像坐标；目标区域必须实机标一次。
- **近距校准节点必须运行**：不启动或话题名不对，流程在 3 s 后失败并重试，不会盲走。
- **反馈中断即停车**：反馈超过 `fine_feedback_timeout`（0.3 s）没更新，`FineAlign` 立即停车并失败。
- **框内多块不会 ready**：日志 `multi(N)`，校准超时后整体重试；本阶段按“单块”处理。
- **危险目标门控**：框内出现 danger 时日志 `forbidden`，不会 ready；不要为了省事关掉。
- **ready 后不再复核**：`ready_to_enclose` 后立即零速并执行抬/落框；如果物块在抬框过程中移位，
  不会二次确认。需要更稳时增大 `ready_dwell` 或让校准节点在 ready 前多停一会儿。
- **近距校准节点会继续发 ready**：流程结束后它不会自动退出，日志可能继续刷 `state=ready`，属正常。
- **ABORT 后重新 HOST**：流程未完成会从当前位置重新开始；`RunOnce` 不锁存，注意重复动作。
- **舵机指令只发一条**：串口桥转发一次，没有重发；机构没动时检查串口桥日志与 `/vehicle/ack`。

### 2.9 框口数量判定与自适应套取搜索

本节的 `AdaptiveCaptureSearch` 状态机、启动方式和日志是旧版记录。当前正式流程二的框口分支见 2.1。框口几何复核可参见 2.9.2。

**目标**：流程二靠近后，先用 110° 套取框在近端图像里的**真实开口**判断框内到底有几块；
只框住一块就直接套取；两块都在框内但有缝就微调；条件不合适就降框前推旋转 + 恢复常态 + 后退重找，
直到框内只剩一块。

#### 2.9.1 参与节点

| 节点 | 作用 |
|---|---|
| `frame_gate_node.py` | 用框口多边形 + 完整 bbox 判定框内目标数、是否可微调、微调方向，发布 `FrameGateFeedback` |
| `AdaptiveCaptureSearch` | 按反馈执行：微调一小步 / 降至 145°→前推旋转→回 110°→后退，循环直到 `suitable` |
| `FineAlign` | 搜索确认单块后，用近端反馈做最终对中 |
| `ServoSet` | 搜索成功后执行 110° 常态 → 145° 落下框住 |

#### 2.9.2 框口参数复核

板端已有框口四角且 `frame_calibrated=true`。以下是视角变动或框口判定偏差时的复核流程。

1. 舵机 110° 常态、框内空着，启动相机和 YOLO 调试图；
2. 打开 `/camera1/debug_image`，读套取框**开口四角**的像素坐标；
3. 分别除以 `image_width` / `image_height`，按顺时针顺序填入
   `frame_gate.launch` 的 `frame_u1..frame_v4`；
4. 放一个 material 在套取位，读它的 bbox 归一化宽度，填 `single_w`；
5. 把 `frame_calibrated` 置 `true`，重启 `frame_gate_node`。

节点用**完整 bbox 四角**判断是否在框口内，天然计入物块体积；`inside_margin` 是额外安全边距，
建议从 `0.015` 开始，太小会误判“压框”，太大会把能套的块判成不合适。

#### 2.9.3 判定状态

| `state` | 含义 | 搜索动作 |
|---|---|---|
| `single_ok` | 框内恰好 1 个目标、无部分压框、无其他物块 | 直接成功，进入 FineAlign |
| `pair_separated` | 框内 2 个目标且间隙 ≥ `min_gap_ratio × single_w`；或已微调成“一块在内、一块压边” | 沿“远离另一块”的方向微调一步 |
| `pair_tight` | 框内 2 个目标但贴得太近 | 前推 + 打散 + 后退 |
| `partial` | 有目标与框口相交但没完整落入 | 前推 + 打散 + 后退 |
| `multi` | 框内超过 2 个目标 | 前推 + 打散 + 后退 |
| `other_block` | 非目标物块压住/进入框口 | 前推 + 打散 + 后退（danger 直接失败） |
| `uncalibrated` | 框口未标定 | 直接失败，先做 2.9.2 |

`forbidden_blocked=true`（danger 压框）时 `AdaptiveCaptureSearch` 直接失败，不冒险推动危险目标。

#### 2.9.4 搜索状态机

```
发送 110° 常态，等待稳定
  ↓
读 FrameGateFeedback
  ├─ suitable → 成功
  ├─ separable 且微调步数未用尽 →
  │     沿 adjust_vx/adjust_vy 平移 micro_step_distance
  │     退开、等待 micro_settle，再读反馈
  └─ 其余情况，且打散轮数未用尽 →
        降框至 145°，等待后前推、旋转打散
        恢复 110°，等待稳定
        后退 backoff_distance
        等待 backoff_settle，再读反馈
  ↓
达到 max_cycles / micro_max_steps / timeout → 失败，交给外层重试
```

微调方向来自 `keeper - other`：保留块靠近框口中心，车朝保留块方向移动，
相机会让另一块在图像里往框外走；每次只走一小步，再重新判定。

#### 2.9.5 启动方式

完整流程：

```bash
roslaunch rescue_control dual_usb_cam.launch
```

```bash
roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true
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
rqt_image_view /camera1/debug_image
```

只调试搜索动作（先把轮子架空；需要框口节点已运行）：

```bash
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/capture_search_test.xml
```

```bash
rostopic echo /decision/cmd_vel
```

#### 2.9.6 预期日志

```text
[frame_gate] inside=1 partial=0 other=0 gap=+0.000 suitable=True separable=False forbidden=False adjust=(0.00, 0.00) state=single_ok
[CaptureSearch:capture_search] success: single block inside frame (micro=0 cycles=0)
```

两块有缝：

```text
[frame_gate] inside=2 partial=0 other=0 gap=+0.050 suitable=False separable=True ... state=pair_separated
[CaptureSearch:capture_search] micro step #1: state=pair_separated inside=2 ... dir=(-0.00, 1.00)
[CaptureSearch:capture_search] micro step done: 0.020 / 0.020 m
[CaptureSearch:capture_search] success: single block inside frame (micro=3 cycles=0)
```

独立搜索树遇到贴死目标时，核对 145° 降框、前推旋转、110° 恢复及后退顺序。正式树由 `ScatterAction` 执行打散。

#### 2.9.7 参数

**框口感知（`frame_gate.launch`）**：

| 参数 | 默认 | 说明 |
|---|---|---|
| `frame_calibrated` | `true` | 保留原框标记，新框四角待复核 |
| `frame_u1..frame_v4` | 板端原框坐标 | 110° 框口四角归一化坐标，顺时针 |
| `inside_margin` | `0.015` | 完整落入框口后还要离边多远 |
| `single_w` | `0.10` | 单块归一化宽度，用于间隙门槛 |
| `min_gap_ratio` | `0.5` | 两块间隙 ≥ 该值×`single_w` 才走微调 |
| `target_class_mask` / `danger_class_mask` | `1` / `2` | material / danger |
| `k_vx_u/k_vx_v/k_vy_u/k_vy_v` | `0/-0.75/-0.5/0` | 图像方向到车体微调方向 |

**搜索动作（`decision.launch`）**：

| 参数 | 默认 | 说明 |
|---|---|---|
| `capture_micro_speed` / `_step_distance` / `_max_steps` / `_settle` | `0.04` / `0.02` / `3` / `0.3` | 微调速度、单步位移、最大步数、稳定时间 |
| `capture_suitable_dwell` | `0.2` | 前推/微调过程中，`suitable` 连续保持多久才立即停车 |
| `capture_push_speed` / `_distance` / `_settle` | `0.12` / `0.06` / `0.2` | 打散前的前推 |
| `scatter_mid_angle_deg` / `scatter_mid_settle` | `145.0` / `0.2` | 打散降框 |
| `scatter_rest_angle_deg` / `scatter_rest_settle` | `110.0` / `0.2` | 恢复常态 |
| `capture_backoff_speed` / `_distance` / `_settle` | `0.10` / `0.10` / `0.2` | 打散后小后退重找 |
| `capture_max_cycles` / `capture_timeout` | `3` / `30.0` | 打散轮数与总超时 |

#### 2.9.8 验收检查表

| # | 检查项 | 通过标准 | □ |
|---|---|---|---|
| 1 | 框口标定 | `frame_calibrated=true` 后不再出现 `uncalibrated` | ☐ |
| 2 | 单块判定 | 框内只有一块时 `state=single_ok`，搜索立即成功 | ☐ |
| 3 | 两块有缝 | 出现 `pair_separated`，微调方向让其中一块离开框口 | ☐ |
| 4 | 微调收敛 | 微调后 `inside` 从 2 → 1，`state=single_ok` | ☐ |
| 5 | 贴死打散 | 出现 `pair_tight` → 降至 145° → 前推旋转 → 回 110° → 后退 | ☐ |
| 6 | 打散后重找 | 后退后重新判定，循环直到 `single_ok` 或达到 `max_cycles` | ☐ |
| 7 | 部分压框 | 块压在框边时 `state=partial`，不会误判为可套 | ☐ |
| 8 | 危险物块 | danger 压框时 `forbidden_blocked=1`，搜索直接失败 | ☐ |
| 9 | 搜索后对中 | 搜索成功后仍进入 `FineAlign`，不是直接下框 | ☐ |
| 10 | 只框一块 | 最终 110°→145° 前，框口反馈必须是 `single_ok` | ☐ |

#### 2.9.9 故障排查

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 一直 `uncalibrated` | `frame_calibrated` 参数 | 没标定或没传 true | 按 2.9.2 标定后置 true |
| 单块被判成 `partial` | 框口多边形、`inside_margin` | 多边形偏小；边距太大 | 重标框口；减小 `inside_margin` |
| 两块一直 `pair_tight` | `gap`、`single_w`、`min_gap_ratio` | 间隙刚好低于门槛；`single_w` 偏大 | 减小 `min_gap_ratio` 或重标 `single_w` |
| 微调方向反了 | `adjust_vx/vy` 与车实际移动 | K 增益符号 | 改 `k_vy_u`/`k_vx_v` 符号 |
| 微调后另一块仍压边 | `inside`/`partial` 变化 | 步长太小；`micro_max_steps` 不够 | 增大 `capture_micro_step_distance` 或 `_max_steps` |
| 打散后仍不合格 | 打散轮数、前推距离 | 前推太短、打散角度不够 | 增大 `capture_push_distance` / 轮数 |
| 打散后车被顶起 | 落平瞬间物块位置 | 145° 打散压到物块 | 减小前推距离；检查框口标定 |
| 搜索成功后 FineAlign 失败 | 近端反馈 | 搜索把块带到视野边缘 | 减小 `capture_backoff_distance`；检查 FineAlign 区域 |

### 2.10 验收记录

| 日期 | 流程 | 结果 | 备注（实测距离/速度/现象） |
|---|---|---|---|
|  | 流程一 |  |  |
|  | 流程二 |  |  |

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
   - 近距校准：`/camera1/detections`、`/decision/fine_align_feedback`；
   - 执行：`/decision/cmd_vel`、`/decision/cmd_servo`、`/vehicle/ack`。
3. **确认数据是否“新鲜且合理”**：频率对不对、量程对不对、类别对不对、符号对不对。
   数据不对时改参数没有意义。
4. **最后才改参数**：一次只改一个，幅度 20–30%，记录改前值、改后值和现象变化。

### 3.1 关键日志字段怎么读

| 日志 | 字段含义 | 异常时重点看 |
|---|---|---|
| `BackOffToView ... view candidate: count=N nearest=R` | 当前满足类别/距离/横向窗口的检测数和最近距离 | `count=0` 说明窗口或数据有问题；`nearest` 是否落在 `[range_min, range_max]` |
| `BackOffToView ... view ready: count=... nearest=... backed=X` | 连续 `stable_time` 看到目标后停车 | `backed` 很小就停：可能选到了侧前方/远处块 |
| `SelectTarget ... total=T valid=V in_range_corridor=C` | 三级过滤后的数量 | T=0 看话题；V=0 看类别/置信度；C=0 看距离带/走廊 |
| `SelectTarget ... candidate #i ... neighbors=N score=S` | 每个候选的孤立度和综合分 | 分数接近时看 `neighbors`，优先孤立块 |
| `ApproachBlock ... range=R bearing=B lock_age=A` | 目标点当前距离、车体系方位、距上次关联的时间 | `bearing` 与车实际左右是否一致；`lock_age` 持续增长说明关联失败 |
| `ApproachBlock ... target locked ... gate error=E` | 首次关联误差 | E 接近 `lock_gate` 说明关联很勉强 |
| `FineAlign ... raw=(vx,vy,wz) cmd=(vx,vy,wz)` | 校准节点建议值 vs 决策层限幅后实际下发值 | raw 与 cmd 差异大：被 `fine_*_max` 限幅 |
| `[near_align] anchor=(u,v) err=(eu,ev) count=C ... state=S` | 归一化图像锚点、误差、框内目标数、状态 | 误差是否收敛、`count` 是否等于 1、`state` 是什么 |
| `[decision] IDLE: waiting (reason)` | 树外看门狗认为不安全的原因 | offline / source / field / estop |
| `DriveStraightYawHold ... traveled=... err=... rate=... mode=...` | 越障阶段的位移、航向误差、角速度、模式 | `err` 是否收敛、`mode` 是否频繁停车转正、`rate` 是否异常大 |

### 3.2 参数在哪改、什么时候生效

| 参数组 | 文件 | 生效方式 |
|---|---|---|
| 流程零越障（速度/距离/航向闭环） | `launch/decision.launch` | decision_node 启动时读取一次；改完重启 decision_node |
| 流程一航向保持（`servo_hold_*`） | `launch/decision.launch` | 同上 |
| 流程一质心修正/自转（`servo_*` / `scatter_turn_*`） | `launch/decision.launch` | 同上 |
| 近端触发区（`trigger_*`） | `launch/near_align.launch` | near_align 启动时读取一次；改完重启 near_align |
| 流程二后退/选块/靠近 | `launch/decision.launch` | decision_node 启动时读取一次；改完重启 decision_node |
| 近距校准执行（限幅/超时/停稳） | `launch/decision.launch` | 同上 |
| 舵机角度/等待 | `launch/decision.launch` | 同上 |
| 近距校准算法（区域/增益/死区） | `launch/near_align.launch` | near_align 启动时读取一次；改完重启 near_align |

运行中直接 `rosparam set` 不会影响已经启动的节点，也不会影响正在执行的流程；改 launch 后重启对应节点最稳。
参数通过黑板在流程开始时读取，**流程运行中改参数不会即时生效**。

### 3.3 后退阶段

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 日志有 `start:`，但车不动 | `rostopic echo /decision/cmd_vel` 是否有负 `linear.x`；`/vehicle/ack`；串口桥是否启动 | 下位机不支持负速度；串口桥没收到；急停/控制源不对 | 先确认倒车能力；不支持则把 `BackOffToView` 改成掉头再前进的结构，不要靠改参数硬试 |
| 车向前而不是向后 | `cmd_vel` 的 `linear.x` 符号；车实际方向 | 下位机把负值当正；轴映射问题 | 先解决链路；代码当前固定 `vx=-backoff_speed` |
| 退到 `max reverse distance` 仍无 `view ready` | `rostopic hz /block_perception/blocks_camera`；`rostopic echo -n1` 的类别/距离/left | 检测超时；`target_class_mask` 不含目标类；距离带太窄；横向窗口太小；目标在身后 | 先把 `backoff_view_range_min/max` 放宽到 `[0.5, 1.4]`、`backoff_view_lateral:=0.8` 确诊；再调 `target_class_mask` |
| 只退一点点就 `view ready` | `view candidate` 的 `count/nearest`；检测到的是哪一块 | `stable_time` 太短；横向窗口太宽；距离带包含了旁边的块 | 增大 `backoff_view_stable` 到 0.5；收紧 `backoff_view_lateral`、`backoff_view_range_min` |
| 走走停停，`view lost before stable` 反复出现 | 检测频率；`nearest` 是否在距离带边界抖动 | `stable_time` 太短；距离带太窄；检测丢帧 | 增大 `stable_time`；把距离带向两侧各放宽 0.1 m；检查感知频率 |
| `odometry not available` / `odometry stale` | `rostopic hz /block_perception/odom_aligned`；话题名 | 感知栈没起；`odom_topic` 写错；回调阻塞 | 修好里程计再跑；不要把 `odom_timeout` 调大来掩盖断流 |
| 后退时把物块拖走 | 框是否在 110°；后退方向是否有块 | 110° 框接触物块；后退路径不干净 | 这是机构层面的现象；先人工确认 110° 高度和后退路径，严重时调整摆放/后退方向 |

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
| `no FineAlignFeedback after 3.0 s` | `rosnode list` 是否有 `near_align_node`；`rostopic hz /decision/fine_align_feedback`；`rostopic hz /camera1/detections` | 校准节点没起；话题名不一致；camera1 没出检测；工作空间没 source 导致消息类加载失败 | 启动 `near_align.launch`；核对 `fine_align_topic` 与 `feedback_topic`；检查 `camera1` 的采集和检测；`source devel/setup.bash` |
| `feedback stale` 中途出现 | `near_align` 进程是否还在；`rostopic hz /camera1/detections` | 校准节点崩溃/被杀；相机掉线；检测停发；CPU 卡死 | 修好链路后重跑；决策层已经按 0.3 s 停车，属于保护行为 |
| `state=no_target` 一直不变 | `/camera1/debug_image` 有没有框；`rostopic echo -n1 /camera1/detections` | 近端相机没看到物块；`target_class_mask` 不对；`min_score` 太高；类别误判 | 调整物块位置/光照；`min_score` 从 0.4 降到 0.3；核对类别；检查物块是否进入 camera1 的近端图像区域 |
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
| 收到指令但机构不动 | 串口桥日志；`/vehicle/ack` 的 `result`；供电 | 串口桥没起；舵机 ID 不对；角度超范围；供电/堵转 | 检查 `servo_id=2`、角度 110～150；看 ACK；舵机指令只发一条，没有重发 |
| 角度方向不对或机械干涉 | 机构标定值 | 110/145/135 标定有误；下发角度超范围 | 只使用标定过的角度；超范围会造成干涉/损坏 |
| 抬框时把物块带出 | ready 时的图像位置和框内余量 | 物块太靠框边；抬框动作扰动 | 收紧 ready 区域、让物块更靠中心；增大 `fine_stop_settle`；必要时增大 `ready_dwell` |
| 落框没框住物块 | ready 时物块是否真的在框内；落框后现象 | ready 判定偏；物块被抬框带偏；机构间隙 | 回到 2.7 重标区域；放慢/分步抬落；机构问题需机械调整 |
| 套取只执行一次，之后不重跑 | `RunOnce` 状态 | 流程已完成 | 重启 decision_node；这是预期行为 |

### 3.8 整树与重试

| 现象 | 先确认 | 可能原因 | 调整 |
|---|---|---|---|
| 树立刻 `FAILURE` | 最后一条 ERROR；`tree status` 前的节点 | 里程计缺失；无反馈；无目标；端口缺失 | 按对应阶段的表处理 |
| 重试次数不对 | `BackOffToView ... start:` 出现次数；`max_attempts` | launch 传参未生效；改的是别的参数 | 确认 `roslaunch ... max_attempts:=N`；重启节点 |
| 树不动 / `SKIPPED` | `RunOnce` 是否执行过 | 流程已执行完；重新 HOST 不会重跑 | 重启 decision_node |
| 频繁 `ABORT` | `[decision] IDLE: waiting (reason)` | 车辆离线；控制源不是 HOST；急停锁存；FIELD_STATUS 丢失 | 按 reason 修；急停锁存需要重启节点 |
| 树 `RUNNING` 但车不动 | 最后一条动作日志；`cmd_vel` | 在等反馈/等里程计；反馈 invalid；速度为 0 | 看 `FineAlign`/`ApproachBlock` 的日志；不要只看树状态 |
| 树 `RUNNING` 且没有新日志 | CPU/回调是否阻塞；`rosnode info` | 大量日志/图像；回调卡住；时钟跳变 | 降日志/关 debug 图；重启节点；检查时钟 |
| 时间戳/超时行为异常 | `date`、ROS 时间、节点运行时长 | 系统时钟跳变（WSL/板卡） | 重启相关节点；必要时同步时间 |

### 3.9 调参顺序与幅度

推荐顺序（每一步通过后再进入下一步）：

| 步骤 | 目标 | 主要参数 | 观察 |
|---|---|---|---|
| 1 | 链路正常 | 不调参 | odom/blocks/camera1/feedback/cmd_vel/ack 频率与数值 |
| 2 | 后退能停对位置 | `backoff_view_range_*`、`backoff_view_lateral`、`backoff_view_stable`、`backoff_max_distance` | `view candidate` 的 count/nearest；`backed` 距离 |
| 3 | 选块合理 | `target_class_mask`、`target_min_conf`、`target_range_*`、`target_corridor_deg`、`isolation_radius` | `total/valid/in_range_corridor`；候选 `neighbors/score` |
| 4 | 粗靠近稳 | `approach_speed`、`approach_gain`、`approach_max_wz`、`approach_standoff`、`align_tol_deg`、`align_dwell`、`lock_gate` | `range/bearing/lock_age` |
| 5 | 近距微调收敛 | `k_vx_v`、`k_vy_u`、`deadband_*`、`u_center/v_center`、`u_tol/v_tol`、`ready_dwell`、`fine_*_max` | `[near_align]` 的 err/count/state；`raw` vs `cmd` |
| 6 | 套取可靠 | `lift_angle_deg`、`enclose_angle_deg`、`lift_settle`、`enclose_settle`、`fine_stop_settle` | 抬框/落框动作与物块位置 |

原则：

- **一次只改一个参数**，幅度 20–30%；改前记录原值，改后记录现象。
- 先解决“数据不对”，再解决“控制不对”，最后才调“判定阈值”。
- 参数分敏感度：K 增益、舵机角度、速度限幅最敏感；距离/角度阈值中等；超时类不敏感。
- 阈值类参数不要为了“让它过”而无限放宽；先确认为什么没满足。
- 任何情况下不要把 `forbid_class_mask`（danger）关掉来绕过 ready 门控。

### 3.10 参数增减效果速查

| 参数 | 增大后 | 减小后 | 建议范围 |
|---|---|---|---|
| `backoff_speed` | 退得快，容易冲过观测位 | 退得慢，耗时增加 | 0.10–0.20 m/s |
| `backoff_max_distance` | 给更多找目标的空间，可能撞后方 | 更早失败 | 0.8–1.5 m |
| `backoff_view_range_min/max` | 窗口更宽/更窄，影响候选数量 | 同左 | 0.6–1.3 m |
| `backoff_view_lateral` | 接受更偏的块，容易选到侧前方 | 只接受正前方 | 0.4–0.8 m |
| `backoff_view_stable` | 停得更稳、更慢 | 停得快、易被单帧触发 | 0.2–0.8 s |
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
rostopic hz /block_perception/odom_aligned /block_perception/blocks_camera /camera1/detections /decision/fine_align_feedback
```

```bash
rostopic echo -n1 /block_perception/blocks_camera
```

```bash
rostopic echo -n1 /camera1/detections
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
rosrun image_view image_view image:=/camera1/debug_image _image_transport:=compressed
```

复现问题时建议先录一段 bag，重点录：`/block_perception/odom_aligned`、`/block_perception/blocks_camera`、
`/camera1/detections`、`/decision/fine_align_feedback`、`/decision/cmd_vel`、`/decision/cmd_servo`、`/vehicle/ack`。

```bash
rosbag record -O flow2_debug.bag /block_perception/odom_aligned /block_perception/blocks_camera /camera1/detections /decision/fine_align_feedback /decision/cmd_vel /decision/cmd_servo /vehicle/ack
```

### 3.12 越障出发阶段

见[流程零](#flow0)的 0.4 节，先核对是否重试和里程计起点，再排查纠偏与末端稳定。

### 3.13 流程一质心修正与到距自转

见[流程一](#flow1)的 1.7 节，先核对质心方向和到距位置，再调整巡航与自转参数。

### 3.14 流程二 · 与流程一交接

当前流程一完成全圈打散后回到 110°，不传递有效的回正角。验收以正式树进入首轮物资任务为准。


### 3.15 备用补打散

单独加载 `bt/flows/scatter_slam.xml` 检查抬框、打散、恢复，详见[新框独立验收](frame_servo.md)。

## 4. 配置参数详解（按组）

本节按组列出常用参数。近距校准节点单独读取私有参数。决策层参数通常经过以下路径。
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

里程计和检测分别判定新鲜度。流程零与流程一运动中失去里程计会停车失败，流程一远端检测失效时仍可按航向保持继续前进。

| 参数 | 默认 | 解析 |
|---|---|---|
| `odom_topic` | `/block_perception/odom_aligned` | 里程计话题，坐标系与 `blocks_camera` 一致（`+x` 前、`+y` 左）。留空则流程一、流程二都会因无里程计失败 |
| `odom_timeout` | `0.5` s | 里程计最大允许中断时长。超过后正在执行的动作节点立即零速并失败；流程启动时若一直没有里程计，后退/靠近节点等待 5 s（固定值）后失败，`FineAlign` 直接判失败。不要为提高容忍度而调大，断流本身就是要停车的信号 |
| `blocks_topic` | `/block_perception/blocks_camera` | 远端相机检测话题（相机系相对量，`forward_m` / `left_m` / `range_m`）。留空则流程一改用航向保持，流程二后退/选块/靠近都会失败 |
| `blocks_timeout` | `0.4` s | 检测最大允许中断时长。流程一远端超时改用航向保持；流程二选块直接失败，靠近阶段沿用上次目标点并靠里程计推算 |

### 4.3 流程一 · 巡航与打散

详见 [1.6 板端参数与调参建议](#params1) 和 [1.3 距离与自转判据](#flow1)。备用补打散仅用于独立调试，参数见[新框标定表](frame_servo.md)。

### 4.4 流程二：后退到观测位（`backoff_*`）

旧版后退节点按观测窗口工作。打散完成后，过近的物块可能落在远端有效距离之外。
所以流程二先倒车，直到“能稳定看到目标”为止。判定“看得见”用的是**窗口 + 持续时间**：
类别对、距离在带内、横向不太偏，且连续保持一小段时间，避免被单帧误检骗停。
倒车距离有上限，退到上限仍看不到就失败重试，而不是无限后退。
当前流程一结束后没有给后续节点提供有效回正角。下表回正参数仅供核对旧版节点。

| 参数 | 默认 | 解析 |
|---|---|---|
| `backoff_speed` | `0.5` m/s | 倒车速度大小，节点下发 `vx = -backoff_speed`。板卡当前 0.5；按实车调，太快容易冲过理想观测位 |
| `backoff_max_distance` | `1.0` m | 倒车位移上限（里程计起算）。达到仍无 `view ready` 即失败，交给重试。0.8–1.5 m |
| `backoff_view_range_min` / `_max` | `0.7` / `1.2` m | 判定“看得见”的距离带。必须落在远端检测有效范围（0.4–1.5）内；太窄容易反复 `view lost` |
| `backoff_view_lateral` | `0.6` m | 判定“看得见”的横向偏移上限（`|left_m|`）。放宽会更容易停，但可能停在侧前方 |
| `backoff_view_stable` | `0.3` s | 窗口内持续满足该时长才停车。越大越稳越慢；太小会被单帧触发 |
| `backoff_unwind_wz` | `0.5` rad/s | 原地回正流程一自转航向的角速度；越大回正越快，但停车冲击也越大 |
| `backoff_unwind_tol_deg` | `1.0`° | 回正角度容差；达到后结束原地转正，开始直线倒车 |

> 当前流程一输出 `spin_yaw_deg=999.0`，不提供自转前绝对航向。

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
决策层不判断“框里有没有块”，只信任 `ready_to_enclose`；但它会校验 `confidence`，
并在反馈中断、里程计失效、超时时立即停车。这样替换校准算法时，这一组参数完全不用动。

| 参数 | 默认 | 解析 |
|---|---|---|
| `fine_align_topic` | `/decision/fine_align_feedback` | 订阅的反馈话题，类型 `rescue_control/FineAlignFeedback`。留空则 `FineAlign` 等不到反馈而失败 |
| `fine_feedback_timeout` | `0.3` s | 反馈最大允许中断。超过即零速失败；应与校准节点发布频率匹配（20 Hz → 50 ms 一帧） |
| `fine_wait_timeout` | `3.0` s | 从 `FineAlign` 开始到收到第一帧反馈的最长等待。校准节点没启动、话题名不对、近端无检测（节点在有检测前不发布）都会走到这里 |
| `fine_timeout` | `15.0` s | 整个近距校准的总超时。多块/无目标/增益太小时会触发，失败后进入重试 |
| `fine_vx_max` / `fine_vy_max` | `0.3` / `0.3` m/s | 对反馈中前后/横移速度的限幅。最终安全上限，即使校准节点给得更大也按此下发 |
| `fine_wz_max` | `0.3` rad/s | 对反馈角速度的限幅 |
| `fine_min_confidence` | `0.3` | `ready_to_enclose` 生效所需的最低置信度。提高可过滤低质量 ready，但可能永远不 ready |
| `fine_stop_settle` | `0.2` s | ready 后先零速保持该时长，再返回成功去抬框，避免带着速度做机构动作 |

### 4.8 机构动作

角度、等待时间与手动验收命令见[套取框标定表](frame_servo.md)。舵机无角度反馈，节点按设定时间等待。流程二在框口确认后从搜索位直接落到套取位。

### 4.9 失败重试

当前套取流程由 `RetryUnlessHardFail` 控制重试，每轮从 110° 常态重新开始。

### 4.10 近距校准算法节点（`near_align.launch`）

**思路**：近端校准直接使用共用相机的检测，在**归一化图像坐标**里
定义一个“框内目标区域”，把选中目标框的锚点调到区域中心。误差经一个可配置的 2×2 增益矩阵
映射成车体速度建议：横移纠横向误差，前后纠纵向误差；相机装斜时填非对角项即可适配，不用改代码。
`ready_to_enclose` 不是“误差够小”一个条件，而是“锚点在区域内 + 框内恰好一个目标块 + 没有危险目标 + 持续一段时间”。

**A. 话题**

| 参数 | 默认 | 解析 |
|---|---|---|
| `detections_topic` | `/camera1/detections` | 近端相机原始 YOLO 框话题（`Detection2DArray`，含 `image_width/height` 与像素框） |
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
| `trigger_u_tol` / `trigger_v_tol` | `0.50` / `0.25` | 历史触发区参数，流程一已不使用 |
| `ready_dwell` | `0.3` s | 套取就绪判定使用，流程一不读取此判据 |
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

反馈消息保留 target_in_frame、err_u、err_v 供兼容与观察。流程一不读取这些字段。流程二校准继续使用自己的就绪判据和速度建议。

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
- `target_range_max` ↔ `backoff_view_range_max` ↔ `approach_standoff`：选块距离上限应大于
  standoff 且不超过检测有效范围。
- 流程一的 charge_distance 与 departure_distance 共同决定联跑巡航上限。scatter_turn_* 决定到距后的旋转。
- `max_attempts` ↔ 各阶段超时：每次重试都会重新消耗一遍各阶段超时，`max_attempts` 大时整体耗时会成倍增加。

### 4.13 流程零 · 越障出发

见 [0.3 板端参数与调试顺序](#params0)。变更越障距离后按 [1.1 距离预算](#flow1) 重算联跑巡航上限。

## 5. 下一阶段

流程二验收通过后，按现有 `TransportSafeZone` 子树验证流程三。重点记录运输到位、推入前近距对中和反馈异常时的状态迁移。两段分别通过后，再联调正式树中的首轮套取与后续套取运输循环。
