# 流程三实现笔记：运输到本方安全区

## 0. 目标流程

流程二落框 160°、做完防蹭微转后，进入流程三：

```
160° 沿当前车头推离块堆一小段
  → 舵机抬到 155°
  → 155° 先纯平移（不转）到安全区入口正前方的对位点
  → 到位后原地转到入口朝向，车头正对安全区入口
  → 舵机切 100°
  → 近端对中：复用 near_align 反馈，把物块对到框中心
  → 沿入口方向前推
  → 按里程计位置判定推入完成
  → 后退一小段
  → 回到流程二“固定后退 + 搜索”，继续运下一个
```

整车不驶入安全区；物块由框推入对应半区。安全区前缘坡道和中央隔板的具体通过性留给实车调整
`flow3_*` 参数。

## 1. 坐标系与场地假设

`/block_perception/odom_aligned` 以**SLAM 启动时刻**为基准：

- 原点 = SLAM 启动时的机器人位置；
- 地图 `+x` = 上电时相机光轴；实车相机与底盘同向，所以也是**上电底盘车头方向**；
- `odom_aligned` 报出的 yaw 是 **FAST-LIO body（雷达/IMU）的 yaw**，
  实车雷达斜装，**底盘 yaw = odom yaw + `chassis_yaw_offset_deg`（默认 45.5°）**。
- `initialYaw()`（≈-45°）是雷达 yaw，**不是车头朝向**；流程三用 `initialChassisYaw()`（≈0）。

出发点世界位姿（场地系 `+x` 东、`+y` 北、逆时针为正）：

| 出发点 | 位置 | 朝向 |
|---|---|---|
| 1 西北 | `(-1.30, 1.30)` | -45° |
| 2 东北 | `(1.30, 1.30)` | -135° |
| 3 西南 | `(-1.30, -1.30)` | +45° |
| 4 东南 | `(1.30, -1.30)` | +135° |

世界系 → 地图系：

```text
map_yaw_world = yaw_start_world - start_chassis_map_yaw - map_rotation
p_map = R(-map_yaw_world) · (p_world - p_start_world)
yaw_map = yaw_world - map_yaw_world
```

`start_chassis_map_yaw` 是 **SLAM 启动时底盘在 odom_aligned 里的 yaw**，正常≈0
（地图 `+x` 就是上电底盘朝向）。**不要传 `initialYaw()`**：那是雷达 yaw，会差 45.5°。
`map_rotation` 是 `flow3_map_rotation_deg`：整个场地/摆放相对“出发点朝向中心”的旋转，
它同时旋转位置和朝向；不能用它单独修航向。

安全区（世界系）：外廓 `x∈[-0.33, 0.33]`，前缘入口 `|y|=1.14`，后缘 `|y|=1.50`；
红方在北侧，蓝方在南侧。物资区/伤员区在中央隔板两侧，半区中心 `x=±0.15`：

- 红方：物资在西 `x=-0.15`，伤员在东 `x=+0.15`；
- 蓝方：物资在东 `x=+0.15`，伤员在西 `x=-0.15`。

`material`（0）和 `core`（2）走物资区，`casualty`（3）走伤员区，`danger`（1）不允许运输。

## 2. 1 号出发点 + 红方的固定路线

以当前实车测试的 1 号出发点、红方、物资块为例（标称值；实际以实时里程计为准）。
表中地图系按 `start_chassis_yaw_map≈+0.5°`、`flow3_map_rotation_deg=0°`、
半区外偏 `0.22 m` 计算，物理对位点始终是“世界系”那一列：

| 点 | 世界系（物理目标） | 地图系（规划输出） |
|---|---|---|
| 对位点 | `(-0.22, 0.76)` | 约 `(1.14, 0.39)` |
| 推入终点 | `(-0.22, 1.11)` | 约 `(0.89, 0.64)` |
| 入口朝向 | 世界 +90°（向北） | 底盘地图 yaw 约 `135.5°`（下发给 odom 约 `90°`） |

- 半区横向偏移由 `flow3_sub_area_offset` 控制（默认 **0.22 m**，范围 0~0.30），
  比原来的半区中心 0.15 m 更靠外侧，避免物块压中央隔板；
- 规划器内部用**底盘 yaw**；`TransportToSafeZone` 再减 `chassis_yaw_offset_deg` 得到 odom 目标；
- 物资（material/core）走红方西侧 `x=-0.22`；伤员走东侧 `x=+0.22`；
- 对位点到入口沿入口方向 0.38 m（`flow3_stage_distance`）；
- 对位点再前推 0.35 m（`flow3_push_distance`），车中心停在入口外约 0.03 m；
- 物块在框前方，最终落到入口内约 0.1~0.2 m。

红方或其他出发点由 `planSafeZoneRoute()` 用同一公式换算，不需要单独写死路线。
如果实车的场地/摆放方向不同，先调 `chassis_yaw_offset_deg`（实车安装角）或
`flow3_map_rotation_deg`（场地旋转），不要改 `field_layout.cpp` 里的公式。

## 3. 状态机

`bt/flows/transport_safe_zone.xml` → `TransportToSafeZone` 节点：

| 阶段 | 行为 |
|---|---|
| `kPrePush` | 保持 160°，沿当前车头低速前进 `flow3_pre_push_distance`，把块推离块堆 |
| `kLift155` | 舵机 155°，等待 `flow3_lift_settle` |
| `kPlan` | 读 `spawn_id` / `safe_zone` / `target_class`，用 `initialChassisYaw()` 计算对位点、推入终点、本方安全区地图矩形 |
| `kTranslate` | 先纯平移（`wz=0`）到对位点；用 `chassisYaw()` 把地图误差换到车体 |
| `kRotateToEntry` | 到位后原地转到入口朝向（目标为**底盘** yaw；用 `chassisYaw()` 闭环） |
| `kPoseSettle` | 停稳，舵机 100° |
| `kPushArm` | 等 `flow3_push_servo_settle`，然后进入近端对中 |
| `kFineAlign` | 用 `/decision/fine_align_feedback` 把物块对到框中心；完成后记录推进起点 |
| `kPush` | 沿入口方向低速前推，里程计位移达到 `flow3_push_distance` 即完成 |
| `kPushSettle` | 停稳 |
| `kHandoff` | 后退 `flow3_handoff_distance`，回到流程二 |

失败条件：里程计失效、场地信息未知、路线无效（未知 spawn/zone/class、danger）、
对位超时、推进超时、推进卡住。失败会让外层 `KeepRunningUntilFailure` 结束整场任务。

对位细节：

- **先平移、后旋转**：平移阶段 `wz=0`，到位并稳定 `flow3_align_dwell` 后才原地转到入口朝向；
- 平移和旋转**各自重新计时** `flow3_align_timeout`，不会互相吃掉时间；
- 平移末端保留 **0.05 m/s 最小速度**，避免 `slow_radius` 把速度压到三轮底盘死区以下、
  在离目标几厘米处停住；到 `flow3_pos_tol` 后停稳 `flow3_align_dwell` 再进入精修。
- **100° 推入前对中**：舵机切 100° 并稳定后，用 `/decision/fine_align_feedback` 做一次类似流程二的
  `FineAlign`（限速 0.08 m/s、0.30 rad/s）；`centered || ready` 或 4 s 超时后开始推进，
  完全没有反馈超过 2 s 则失败。推进起点在对中结束后才记录，`flow3_push_distance` 不受对中位移影响。

## 4. 多趟循环

主树结构：

```xml
<Sequence>
  <Departure/>
  <ChargeCenter/>
  <KeepRunningUntilFailure>
    <Sequence>
      <CaptureBlocks/>
      <TransportSafeZone/>
    </Sequence>
  </KeepRunningUntilFailure>
</Sequence>
```

- `CaptureBlocks` 外层的 `RunOnce` 已移除；每轮重新进入都会先 `flow2_hold` 回 135°，
  再重新搜索。
- 流程二搜索硬失败（360° 无目标）→ `KeepRunningUntilFailure` 结束整场任务。
- 流程三失败同样结束整场任务；后续如需“运输失败重试”，在流程三外再加一层重试。

## 5. 流程二/三之间的防重复检测

流程三推入完成后，机器人退到安全区前，流程二的下一次搜索可能再次看到已经运进安全区的块。
处理方式：

1. **地图矩形排除**：流程三把本方安全区在地图系的 AABB（外扩 `flow3_zone_margin`）
   写到黑板 `zone_valid/zone_x_min/zone_x_max/zone_y_min/zone_y_max`；
   `SearchForTarget` / `findBestTarget` 丢弃矩形内的远端候选。
2. **近端抑制**：机器人当前位置离本方安全区矩形小于 `near_zone_suppress_margin`
   时，`SearchForTarget` 暂停使用 camera2 近端目标，避免对着刚放下的块做 FineAlign。
3. 流程三结束时后退 `flow3_handoff_distance`，进一步把刚放下的块移出近端视野。

安全区矩形在第一次流程三成功规划后一直保留到本次任务结束，后续每轮搜索都生效。

## 6. 参数（`decision.launch`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `chassis_yaw_offset_deg` | 45.5 | 雷达/IMU 相对底盘车头（deg，左正）；底盘 yaw = odom yaw + 它。板卡未配置时用节点默认值 |
| `flow3_stage_distance` | 0.38 | 安全区入口到对位点（m） |
| `flow3_push_distance` | 0.35 | 对位点再前推距离（m） |
| `flow3_sub_area_offset` | 0.22 | 物资/伤员半区相对中心线的横向偏移（m，0~0.30） |
| `flow3_zone_margin` | 0.10 | 安全区矩形外扩（m） |
| `flow3_pre_push_distance` | 0.12 | 160° 预推距离（m） |
| `flow3_pre_push_speed` | 0.08 | 160° 预推速度（m/s） |
| `flow3_transport_speed` | 0.30 | 155° 运输限速（m/s） |
| `flow3_transport_pos_gain` | 1.5 | 位置误差→速度增益（1/s） |
| `flow3_transport_yaw_gain` | 2.0 | 角度误差→角速度增益（1/s） |
| `flow3_transport_max_wz` | 0.8 | 运输角速度限幅（rad/s） |
| `flow3_slow_radius` | 0.15 | 到点前减速半径（m） |
| `flow3_pos_tol` | 0.03 | 对位位置容差（m） |
| `flow3_yaw_tol_deg` | 3.0 | 对位角度容差（deg） |
| `flow3_map_rotation_deg` | 90.0 | 整个场地/摆放相对“出发点朝向中心”的旋转（deg）；同时旋转位置和朝向，不能单独修航向 |
| `flow3_align_timeout` | 12.0 | 每个对位子阶段（旋转/平移/精修）单独计时的超时（s） |
| `flow3_align_dwell` | 0.2 | 对位稳定时间（s） |
| `flow3_pose_settle` | 0.3 | 对位后停稳（s） |
| `flow3_lift_settle` | 0.5 | 抬 155° 后等待（s） |
| `flow3_push_angle_deg` | 100.0 | 推入时舵机角（deg） |
| `flow3_push_speed` | 0.12 | 推入速度（m/s） |
| `flow3_push_timeout` | 8.0 | 推入超时（s） |
| `flow3_push_servo_settle` | 0.5 | 切 100° 后等待（s） |
| `flow3_push_settle` | 0.2 | 推入后停稳（s） |
| `flow3_stall_window` | 1.0 | 卡住检测窗口（s） |
| `flow3_stall_min_progress` | 0.01 | 窗口内最小推进（m） |
| `flow3_handoff_distance` | 0.45 | 交接后退距离（m） |
| `flow3_handoff_speed` | 0.15 | 交接后退速度（m/s） |
| `flow3_handoff_settle` | 0.2 | 交接后退停稳（s） |
| `flow3_timeout` | 40.0 | 流程三总超时（s） |
| `near_zone_suppress_margin` | 0.8 | 近本区时抑制近端（m） |

## 7. 预期日志

```text
[flow3] transport to safe zone
[TransportToSafeZone:transport] pre-push 0.120 m at 0.080 m/s with frame at 160 deg
[TransportToSafeZone:transport] pre-push done: 0.121 / 0.120 m; frame -> 155 deg
[TransportToSafeZone:transport] command servo 2 -> 155.0 deg
[TransportToSafeZone:transport] plan: spawn=1 zone=1 class=0 start_chassis_yaw_map=0.5 deg rot=0.0 deg -> stage=(1.191, 0.442) yaw=135.5 deg push_end=(0.942, 0.687); zone rect map x[...] y[...]
[TransportToSafeZone:transport] translate: err=(...) m cmd=(...)
[TransportToSafeZone:transport] staging position reached: err=(+0.012, -0.008) m; start entry rotation
[TransportToSafeZone:transport] rotate to entry: yaw_err=... cmd wz=...
[TransportToSafeZone:transport] entry yaw reached: err=+1.2 deg; settle before push
[TransportToSafeZone:transport] command servo 2 -> 100.0 deg
[TransportToSafeZone:transport] push align: state=centering ... cmd=(...)
[TransportToSafeZone:transport] push alignment done: state=ready centered=1 ready=1 ...; start push
[TransportToSafeZone:transport] push 0.350 m at 0.120 m/s
[TransportToSafeZone:transport] push done: 0.352 / 0.350 m
[TransportToSafeZone:transport] handoff backoff 0.450 m at 0.150 m/s
[TransportToSafeZone:transport] transport done in 9.8 s; handing back to flow2 search
[flow3] delivered; back to flow2 search
```

搜索侧排除/抑制：

```text
[SearchForTarget:search] near target suppressed: robot is within 0.80 m of the own safe zone
```

## 8. 手调顺序

1. **先架空轮子测试**：用 `search_test.xml` 或单独树确认流程三的对位/推进方向；
2. **预推距离**：从 0.10~0.15 m 起调，确保物块离开块堆但不出框；
3. **对位点距离**：`flow3_stage_distance` 先 0.38 m；车头离坡道太近就加大；
4. **推进距离**：`flow3_push_distance` 先 0.30~0.35 m；块没进区就加大，顶坡/卡住就减小；
5. **推进速度**：0.10~0.15 m/s 起调；坡道前打滑就略加，物块翻倒就减；
6. **卡住检测**：如果正常推坡也会触发 `push stalled`，增大 `flow3_stall_window` 或减小
   `flow3_stall_min_progress`；
7. **对位精度**：先调 `flow3_pos_tol` / `flow3_yaw_tol_deg`，再调增益；
8. **安全区排除**：如果搜索仍盯着已运进去的块，先看 `zone rect` 日志是否覆盖它，
   再调 `flow3_zone_margin` / `near_zone_suppress_margin`。

## 9. 已知风险

- **155° 的块保持**：155° 运输时物块只是被框带着，横向大速度或大角度旋转可能甩块；
  当前把“转朝向”和“平移”拆成独立阶段，平移时 `wz=0`，仍建议低速试。
- **坡道通过性**：100 mm 高、60 mm 底边的前缘坡道，物块能否被框推上去需要实车验证；
  `push stalled` 是正常的保护，不要一上来就把它关掉。
- **100° 的机械含义**：100° 推入角度是操作手给定的角度，节点只负责下发和推进；
  如果实车 100° 接触点不对，改 `flow3_push_angle_deg`。
- **里程计累积误差**：对位点基于上电地图系，起步摆位误差会整体旋转路线；
  后续可在安全区前用雷达/视觉做一次横向修正。
- **上电地图系假设**：流程三按“SLAM 启动位置 0/0/0、地图 +x = 上电底盘朝向”计算。
  `odom_aligned` 的 yaw 是雷达 yaw（比底盘少约 45.5°），规划器已用 `initialChassisYaw()`
  修正；不要再把 `initialYaw()` 当车头朝向。若实车对位点仍整体偏一个固定角度，
  先调 `chassis_yaw_offset_deg`（安装角），再调 `flow3_map_rotation_deg`（场地/摆放旋转），
  不要在 `field_layout.cpp` 里盲加偏移。
- **近端类别**：近端命中时 `target_class` 目前固定写 0（material）；当前
  `target_class_mask=1` 只抓 material，因此不影响。若以后扩大到 core/casualty，
  需要让 `near_align` 同时输出类别。
