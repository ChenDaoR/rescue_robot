---
name: rescue-flow2-joint-debug
description: 本工作空间专用的板卡实车人机联调流程：按 perception viz → serial_bridge → near_align → decision 起栈，由用户发车，助手监听日志并分析流程二/三（框口判定、自适应套取搜索、安全区运输）异常，结束后 perception stop。用户要求在本项目里“起全部节点/我发车/你监听日志分析”时使用。
---

# 救援机器人流程二/三：板卡人机联调与日志分析

只适用于本工作空间（`/home/feng/ROS/rescue_robot`）的板卡实车联调。
板卡：`cat@10.178.197.112`，工作空间 `/home/cat/ROS/rescue_robot`。

## 边界与安全

- **用户明确要求时才启动节点**。决策节点会通过串口桥驱动车轮，启动前确认用户已准备好现场。
- 板卡上的 `launch` 参数是实车调好的唯一基准：不允许覆盖、删除或回退现有参数值。新增参数只允许**加行**；写回板卡前必须重新拉取板卡文件逐行比对。
- 助手只启动用户指定的节点（对齐节点 + 决策节点）；相机/感知/串口等由 `perception` 负责。
- 流程结束（树 SUCCESS/FAILURE 或进入 Idle）后，按用户约定执行 `perception stop` 停止全部节点。

## 启动顺序（在板卡上执行）

1. 感知 + SLAM + 相机 + YOLO + 可视化（脚本会逐步等待话题出数据）：

```bash
ssh cat@10.178.197.112 'perception viz'
```

2. 串口桥：

```bash
timeout 6 ssh cat@10.178.197.112 'bash -lc "source /home/cat/ROS/env.sh && setsid nohup roslaunch rescue_control serial_bridge.launch > /tmp/stack_serial.log 2>&1 < /dev/null & echo SERIAL_STARTED"'
```

3. 近端校准 + 框口判定（`near_align.launch` 默认 `enable_frame_gate:=true`，会带起 `frame_gate_node`）：

```bash
timeout 6 ssh cat@10.178.197.112 'bash -lc "source /home/cat/ROS/env.sh && setsid nohup roslaunch rescue_control near_align.launch > /tmp/stack_near_align.log 2>&1 < /dev/null & echo NEAR_STARTED"'
```

4. 决策节点：

```bash
timeout 6 ssh cat@10.178.197.112 'bash -lc "source /home/cat/ROS/env.sh && setsid nohup roslaunch rescue_control decision.launch > /tmp/stack_decision.log 2>&1 < /dev/null & echo DECISION_STARTED"'
```

说明：`timeout` 返回 124 是正常现象（SSH 会话被保留），`setsid nohup` 起的 `roslaunch` 仍在板卡上运行。不要用 `pkill` 宽匹配，按 PID 或 `perception stop` 管理。

## 就绪检查

```bash
ssh cat@10.178.197.112 'bash -lc "source /home/cat/ROS/env.sh && rosnode list | sort; rostopic list | grep -E \"frame_gate_feedback|fine_align_feedback|cmd_vel|odom_aligned\""'
```

应看到：`/block_perception`、`/dual_usb_cam`、`/yolo11_detector`、`/laserMapping`、`/serial_bridge`、`/near_align`、`/frame_gate_node`、`/decision_node`。
确认后再告诉用户可以发车。

## 监听方式

使用 `Monitor` 跟踪板卡 `rosout`，只过滤流程二关键事件：

```bash
ssh cat@10.178.197.112 'tail -F /home/cat/.ros/log/latest/rosout.log' | grep --line-buffered -E 'VisionServoCharge|SearchForTarget|TargetSourceIs|GateSuitable|GateSeparable|OffsetCapture|ScatterAction|PostEncloseTurn|TransportToSafeZone|RetryUnlessHardFail|FrameGateGuard|FineAlign:fine_align|ApproachBlock:approach\] (start:|target locked|inside standoff|approach done)|frame_gate.*(single_ok|pair_separated|pair_tight|multi|other_block|not_135|servo_settling|servo_unknown)|flow[0-9]_(start|done)|tree status|hard failure|ERROR'
```

坑：不要用裸 `suitable` 作为过滤词，它会匹配每一行 `suitable=False`，导致刷屏和被限流。
如果事件被限流或需要完整时间线，直接按时间窗口读板卡日志：

```bash
ssh cat@10.178.197.112 'grep -E "<起止时间前缀>.*(SearchForTarget|GateSuitable|GateSeparable|OffsetCapture|ScatterAction|PostEncloseTurn|TransportToSafeZone|FrameGateGuard|FineAlign:fine_align|frame_gate|ApproachBlock:approach\] approach done|tree status)" /home/cat/.ros/log/latest/rosout.log | sed -E "s/^[0-9.]+ //; s/\[topics:[^]]*\] //"'
```

## 分析流程（按顺序）

1. `flow0/flow1/flow2_start/done` 确认阶段切换。
2. `SearchForTarget`：
   - `pre-check near camera (valid=1)` / `near target detected`：近端优先命中，`target_source=near`；
   - `TargetSourceIs ... source=near`：随后应直接进入 `FineAlign`，不应出现 `ApproachBlock:approach start`；
   - `retreat done: M / D`：固定后退是否完成；没有这一行先看里程计/驱动；
   - `observe ... need >=H hits` 后是否出现 `target found`；
   - 没有目标时应出现 `rotate step #N`，按 `search_turn_step_deg` 步进；
   - `no target at ... deg: h/H hits` 表示该方位观察窗口结束仍不够；
   - `hard failure: full 360 deg scan without a target` 是硬失败，整棵树会 FAILURE；
   - `odometry stale`、`scan turn timeout`、`scan timeout` 是软失败，会重试。
3. `ApproachBlock`：`target locked`、`approach done: range/bearing`。
4. `FineAlign`：
   - `centered: state=... centered=1 ready=...`：目标几何居中，进入框口分支；
   - `ready_to_enclose`：单块且居中；
   - `danger block ... stop and let the frame gate decide`：危险块压中心区，交给框口分支；
   - 15 s 超时：看 `[near_align]` 的 err/count/centered。
5. 目标来源分支：
   - `source=near` → `FineAlign fine_align_near`；
   - `source=far` → `ApproachBlock` → `FineAlign fine_align_far`。
6. 框口分支：
   - `GateSuitable true` → `FrameGateGuard confirm_single` → `confirmed single target`；
   - `GateSeparable true` → `OffsetCapture step #N/M` → `success: suitable after offset`
     或 `failure: ...`；
   - `confirm_after_offset` 通过 / `refuse to enclose`；
   - 其他 → `ScatterAction` 的 backoff / frame 155 / push / spin / rest 日志。
7. `RetryUnlessHardFail`：
   - `child failed; retry #N`：普通失败，重新从 `flow2_hold` + 搜索开始；
   - `hard failure, stop retrying`：搜索硬失败，整棵树 FAILURE；
   - `ForceFailure` 包住 `ScatterAction`，打散完成后一定进入下一轮。
8. `PostEncloseTurn`（落 160° 之后）：
   - `other blocks: hits=... mean_u=... -> turn CCW/CW ... deg`：视野有邻块，反向微转；
   - 图像右侧的邻块应触发 CCW(+)，左侧触发 CW(-)；
   - `skip: no other block in view` / `no fresh camera2 detections` /
     `other blocks straddle the image center`：没有动作，属正常跳过；
   - 本节点任何异常都返回 SUCCESS，不会让流程二失败；不要把它当成套取失败。
9. `TransportToSafeZone`（流程三）：
   - `pre-push ... with frame at 160 deg` / `pre-push done` / `frame -> 155 deg`；
   - `plan: spawn=... zone=... class=... start_chassis_yaw_map=... rot=... -> stage=(...) yaw=... push_end=(...)`：
     先核对 spawn/safe_zone/class、`start_chassis_yaw_map`（应≈0）、`rot` 和坐标是否符合预期；
   - `translate: err=(...) cmd=(...)`：先纯平移，`wz=0`，不边转边走；
   - `staging position reached ...; start entry rotation`：位置到位，开始原地转朝向；
   - `rotate to entry: yaw_err=...`：原地转到入口朝向；
   - `entry yaw reached: ...; settle before push` → `frame -> 100 deg` →
     `push align: state=... cmd=(...)` → `push alignment done: ...; start push` → `push ...` → `push done`；
   - `push alignment timeout ...; start push anyway`：对中 4 s 未到 centered/ready，但仍有反馈，继续推；
   - `no near feedback during push alignment`：2 s 没有 near_align 反馈，流程三失败；
   - `push stalled`：框/车被坡道或物块顶住，先看实际位置和 `flow3_stall_*`；
   - `handoff backoff` → `transport done` → `flow3_done`；
   - 失败后 `KeepRunningUntilFailure` 会结束整场任务，不会自动重试。
10. 多趟循环：`flow3_done` 后应重新出现 `flow2_start` 和 `flow2_hold` 的 135° 命令；
    下一轮搜索若靠近本方安全区，应看到
    `SearchForTarget ... near target suppressed: robot is within ... of the own safe zone`。
11. 最后 `tree status -> ...`，以及是否进入 `Idle`。
12. `frame_gate` 状态（底部开放 + 缩放 bbox 上边两点）：
   - `single_ok`：风险区内总共只有 1 个目标（135° 下半框住也算）；
   - `partial`：没有稳稳在框内的目标，但有目标在风险区；
   - `pair_separated`：两块都在框内且有间隙，或一块稳一块压边；
   - `pair_tight`：两块都稳稳在框内且贴死；
   - `multi` / `other_block` / `forbidden_blocked`；
   - `not_135` / `servo_settling` / `servo_unknown`：gate 不判定（`valid=false`），
     新流程会在下一轮 `flow2_hold` 回 135°。

## 已知失败模式（本流程实际踩过）

| 日志现象 | 根因 | 修复/调整 |
|---|---|---|
| 近端明明有目标但不切换 | `near target detected` 不出现 | `near_align` 未运行/反馈 stale/`valid=false`/置信度低于 `near_search_min_conf`/停留不足 `near_confirm_dwell` | 检查 `/decision/fine_align_feedback`；调低 `near_search_min_conf` 或调大 dwell |
| 近端切换后 `FineAlign` 失败 | `TargetSourceIs source=near` 后 FineAlign timeout | 近端目标在图像边缘/被遮挡/误检；FineAlign 限幅太小 | 看 `[near_align]` 的 err/count/state；提高 `near_search_min_conf`；检查 `fine_vx_max/vy_max` |
| 近端频繁误触发、总在 FineAlign 失败 | `near target detected` 很频繁 | 近端误检/置信度阈值太低/dwell 太短 | 提高 `near_search_min_conf` 或 `near_confirm_dwell` |
| `SearchForTarget hard failure: full 360 deg scan without a target` | 固定后退后 360° 扫描没有可选目标 | 先看 `blocks_camera`；调整 `backoff_max_distance`、`target_range_*`、`target_corridor_deg`；确认 `target_class_mask` |
| 每轮都 `no target at ... deg` | 后退距离/距离带/走廊/步长不合适；目标确实不在 | 先确认 `blocks_camera` 有目标；再调后退距离/距离带；步长不超过走廊 |
| 扫描很慢 | `search_turn_wz` 太低、`backoff_view_window` 太长、步长太小 | 提高角速度；减小观察窗口；步长默认走廊一半 |
| `scan turn timeout` | `search_turn_wz` 太低/轮子被挡/`search_turn_timeout` 太短 | 提高角速度或超时；检查轮子 |
| `GateSuitable false` 但看起来只有一块 | 框口状态不是 `single_ok`，或危险/其他块在框内 | 看 `frame_gate` 的 `state/inside/partial/other/forbidden`；按 2.9.2 调框口 |
| `GateSeparable false` | 两块贴死/压边/多块 | 属于“其他 → 打散”；必要时调 `risk_extra`/`min_gap_ratio` |
| `OffsetCapture direction unavailable` | 框口 `adjust_vx/vy` 接近 0 | 检查 `frame_gate.launch` 的 `k_vx_*`/`k_vy_*`；确认 `adjust` 非零 |
| `OffsetCapture steps exhausted` | n 太小、单步太短、或两块确实分不开 | 增大 `capture_micro_max_steps`/`_step_distance`；否则让它打散 |
| `confirm_single` / `confirm_after_offset` refused | 窗口内出现两块/其他块/危险块 | 检查框口判定是否抖动；调 `risk_extra`/确认窗口 |
| `FineAlign timeout ... without centered/ready`，状态是 `multi(n)` | `centered` 没发布或消息没重编译；中心邻域太严 | 确认 `near_align_node.py` 已更新、`FineAlignFeedback.msg` 已重编译；检查 `u_tol/v_tol/ready_dwell` |
| `FineAlign` 一直 `feedback invalid (state=no_target), holding zero`，车原地不动 | 近端目标丢失；旧逻辑只在总超时 15 s 后失败，看起来像卡死 | 已改为**连续丢失 1.5 s 就失败**，外层 `RetryUnlessHardFail` 会重新后退搜索；若频繁丢失，检查目标是否被框/坡道遮挡、camera2 `u_center/v_center`、`near_search_min_conf` |
| `FineAlign` 出现 `danger block ... stop and let the frame gate decide` | 危险块压中心区 | 正常交接；框口分支会打散（注意：当前简化流程会推动危险块，必要时加 GateForbidden 分支） |
| `ScatterAction spin timeout` | `scatter_turn_wz` 太小/`scatter_turn_timeout` 太短/轮子打滑 | 提高角速度/超时；实车当前 2.5 rad/s |
| 155° 打散前推仍出现 gate 判定 | gate 没识别 155° | 正常应 `valid=false, state=not_135`；检查 `/decision/cmd_servo`、`servo_id`、`angle_tol_deg`、`servo_valid_delay` |
| 单块一直 `partial`/`no_target`，明明能套 | `bbox_scale` 太大、`safe_margin` 太大、框口标定偏小 | 先调小 `bbox_scale`（0.8→0.75→0.7），再减小 `safe_margin`；最后重标框口 |
| 第二块明明会被一起套住却仍 `single_ok` | `risk_extra` 太小 | 增大 `risk_extra`（0.01→0.02→0.03），必要时调小 `bbox_scale` |
| `RetryUnlessHardFail` 一直 `retry #N` | 搜索成功但框口分支总打散 | 看 `Gate*`/`OffsetCapture`/`ScatterAction`；先解决框口/偏移/打散，不要限制重试次数 |
| 落框后微转方向反了 | `mean_u` 与车实际转向相反 | 图像 u 轴与车体左右不一致（相机镜像/装反），或 `k_vy_u` 符号不对 | 确认 `/camera2` 无镜像；确认 `post_enclose_center_u/v` 与 `near_align` 一致；必要时先把 `post_enclose_enable` 设 false |
| 落框后频繁误转 | `other block in view` 频繁出现 | 已套块被重复检测；`post_enclose_min_score` 太低；`center_u/v` 与 near_align 不一致 | 提高 `min_score`/`min_hits`；同步 `center_u/v`；盒子重复框用 0.08 归一化距离过滤 |
| 落框后从不微转 | 只有 `skip` | 邻块被框体挡住/不在近端视野；`/camera2/detections` 没数据；`class_mask` 不含邻块类别 | 确认检测话题；扩大 `post_enclose_class_mask`；必要时增大观察窗口；这是尽力而为，不微转也可能正常 |
| `TransportToSafeZone staging timeout` | 对位误差一直不收敛，或末端几厘米爬不动 | `odom_aligned` 起点不是 0/0/0；起步摆位角度偏；增益/容差太小；路线点算错；底盘/雷达 yaw 混用；`slow_radius` 把末端速度压到底盘死区以下 | 先看 `plan` 的 `start_chassis_yaw_map` / `rot` / stage 坐标和 `translate/rotate` 日志；确认 `chassis_yaw_offset_deg` 与实车安装角一致；若 err 已到 3–5 cm 后超时，属于末端蠕动问题（节点已加 0.05 m/s 最小速度、各子阶段独立计时），仍失败就调大 `flow3_align_timeout` 或 `flow3_pos_tol`；最后才调 `flow3_map_rotation_deg` |
| `TransportToSafeZone push stalled` | 框/车被坡道或物块顶住 | 推入角 100° 接触点不对；推进速度太小；`flow3_push_distance` 太大；坡道太陡 | 先停车看框与坡道接触；调 `flow3_push_angle_deg`/`flow3_push_speed`/`flow3_push_distance`；不要把卡住检测直接关掉 |
| `TransportToSafeZone push timeout` | 推进里程计一直不到 | 速度太低、轮子打滑、物块卡住 | 提高 `flow3_push_speed` 或减小 `flow3_push_distance`；检查轮子/坡道 |
| 物块推进了错误半区 | 物资/伤员侧判断或 x 偏移不对 | `target_class` 不对（近端命中固定 class=0）；`flow3_stage_distance` 横向偏；起点朝向误差 | 核对 `target_class` 与物资/伤员侧；近端只抓 material 时不受影响；实车可加横向微调 |
| 运完后流程二又盯住已放下的块 | 安全区矩形/近端抑制没生效 | `zone_valid` 没写回黑板；`zone rect` 没覆盖块；`near_zone_suppress_margin` 太小 | 看 `plan ... zone rect` 与 `near target suppressed` 日志；调 `flow3_zone_margin` / `near_zone_suppress_margin` |
| 流程三失败后整场直接结束 | `KeepRunningUntilFailure` 语义 | 流程三失败没有重试 | 当前设计如此；需要重试就在流程三外再加一层，或先修失败原因 |
| 树 FAILURE 后立刻 Idle | 搜索硬失败或外层守卫中止 | 看 `hard failure` 或 `IDLE` reason；`max_attempts` 已不控制新循环 |

## 结束与收尾

用户约定“可以结束时”执行：

```bash
ssh cat@10.178.197.112 'perception stop'
```

`perception stop` 会 `rosnode kill -a` 并结束 `/tmp/stack_*.pid` 记录的进程；执行前先确认流程确实已结束（`tree status -> SUCCESS/FAILURE` 且进入 Idle），不要在车还在动作时停。

如果这一轮改了代码：
1. 主机 `catkin build rescue_control`；
2. 只把改动文件 `scp` 到板卡；
3. 板卡 `catkin build rescue_control`；
4. `launch` 文件遵循“板卡为准、只加行、写回前重新拉取比对”的规则。

## 参数提示（板卡实际值优先）

- `frame_gate.launch`：`frame_calibrated`、`frame_u1..v4`、`single_w`、`min_gap_ratio` 由实车标定，不要用主机默认值覆盖；`inside_margin` 已弃用，节点不再使用。
- 框口几何：`bbox_scale`（默认 0.80，越小越宽松）、`safe_margin`（默认 0，向内收）、`risk_extra`（默认 0.01，风险区向外扩）。手调顺序见 `doc/rescue/bt_manual_test.md` 2.9.2。
- 135° 门控：`servo_cmd_topic`（默认 `/decision/cmd_servo`）、`servo_id`（2）、`valid_angle_deg`（135）、`angle_tol_deg`（4）、`servo_valid_delay`（0.2 s）。155° 打散期间 gate 应为 `valid=false, state=not_135`。
- 固定后退/观察（复用旧 `backoff_*`）：`backoff_max_distance`（板卡 0.6 m）、`backoff_speed`（0.35 m/s）、`backoff_segment_settle`（0.30 s）、`backoff_view_window`（0.60 s）、`backoff_view_hits`（2）。
- 近端优先：`near_search_min_conf`（0.4）、`near_confirm_dwell`（0.2 s）；近端命中后 `target_source=near`，直接 `FineAlign`，不执行 ApproachBlock。
- 落框后微转：`near_detections_topic`（`/camera2/detections`，decision_node 自己订阅）、`post_enclose_enable`、`post_enclose_window`（0.5 s）、`post_enclose_min_hits`（2）、`post_enclose_min_score`（0.5）、`post_enclose_class_mask`（15）、`post_enclose_center_u/v`（0.5/0.77，必须与 `near_align` 的 `u_center/v_center` 一致）、`post_enclose_turn_deg`（6°）、`post_enclose_turn_wz`（0.25 rad/s）。没有邻块、检测/里程计不可用或超时都只跳过，不会失败。
- 流程三运输：`chassis_yaw_offset_deg`（45.5°，雷达/IMU 相对底盘，左正；底盘 yaw = odom yaw + 它）、`flow3_stage_distance`（0.38 m）、`flow3_push_distance`（0.35 m）、`flow3_map_rotation_deg`（场地/摆放相对“出发点朝向中心”的旋转，同时转位置和朝向）、`flow3_pre_push_distance`（0.12 m）、`flow3_transport_speed`（0.30 m/s）、`flow3_transport_pos_gain`（1.5）、`flow3_transport_yaw_gain`（2.0）、`flow3_transport_max_wz`（0.8）、`flow3_push_angle_deg`（100°）、`flow3_push_speed`（0.12 m/s）、`flow3_handoff_distance`（0.45 m）。对位顺序是“纯平移 → 原地转朝向 → 切 100° → near_align 对中 → 推进”；半区横向偏移 `flow3_sub_area_offset`（默认 0.22 m，范围 0~0.30）；对中限速 0.08 m/s、0.30 rad/s，4 s 超时后仍推进。规划器用 `initialChassisYaw()`（≈0），绝对朝向/换轴用 `chassisYaw()`，不要直接用 odom（雷达）yaw。
- 多趟循环：`CaptureBlocks` 已去掉 `RunOnce`，主树用 `KeepRunningUntilFailure` 循环“套取 → 运输”；每轮开头 `flow2_hold` 回 135°；流程二 360° 无目标或流程三失败结束整场。
- 流程三坐标：按“上电位置 0/0/0、车头 +x”计算；若对位整体偏约 45°，先核对 `odom_aligned` 上电 yaw 与 `blocks_camera` 安装角，不要先改 `field_layout.cpp`。
- 扫描参数：`search_turn_step_deg`（0=自动取 `target_corridor_deg/2`，且≤走廊）、`search_turn_wz`（0.8 rad/s）、`search_turn_dir`（+1）、`search_turn_timeout`（3 s）、`search_scan_timeout`（45 s）、`search_wait_timeout`（3 s）。
- 偏移：`capture_micro_speed`/`_step_distance`/`_max_steps`/`_settle`；`max_steps` 就是 n，0 表示禁用偏移。
- 确认：`gate_wait_timeout`（0.5 s，等新鲜框口）、`gate_guard_window`（0.5 s）、`gate_guard_min_suitable`（2）、`gate_guard_timeout`（3 s）。
- `FineAlign`：`fine_forbidden_dwell`（0.3 s）；完成条件为 `ready_to_enclose || centered`。`centered` 由 `near_align` 按中心邻域 + `ready_dwell` 计算，不要求单块，不要改板卡 `require_single` 来绕过。
- 打散：复用 `capture_backoff_*`、`capture_push_*`、`scatter_*`；实车 `scatter_turn_wz=2.5`、`dir=-1`。`ScatterAction` 完成后由 `ForceFailure` 触发下一轮。
- 重试：`RetryUnlessHardFail` 普通失败无限重试；`SearchForTarget` 360° 无目标置 `search_hard_fail=true` 并终止。`max_attempts` 保留但不再使用。
- 旧参数 `backoff_view_range_*`、`backoff_view_lateral`、`backoff_view_stable`、`backoff_segment_distance`、`backoff_unwind_*`、`spin_yaw_deg`、`capture_suitable_dwell`、`capture_confirm_min_hits`、`capture_max_cycles` 不再参与新流程。
- 套取仍为 `135°` 常态直接落 `160°`；`lift_angle_deg` 只留给 `lift_frame.xml` 自检。
