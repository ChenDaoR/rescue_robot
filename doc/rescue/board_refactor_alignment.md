# 板卡同伴重构对齐与调试手册

日期：2026-12-13　适用版本：`main@1f03df8`（= 板卡 `backup/board-colleague-20261213@20c9c40`）

这份文档面向「快速对齐 + 上实车调试」：先看 §1 和 §4 理解结构，再按 §7 起栈，
遇到问题查 §8。逐参数细节仍在 `src/rescue_control/launch/decision.launch`。

---

## 1. 一页速览：这次到底改了什么

| 维度 | 旧版（主机 `4199c71`） | 新版（板卡重构后） |
|---|---|---|
| 架构 | 行为树节点内部直接做图像/误差计算 | **感知节点独立进程**：`near_align_node.py`、`frame_gate_node.py`；决策层只消费反馈 |
| 流程二 | 后退 → 选块 → 靠近 → 校准 → 套取（单一链路） | 后退扫描 → **近端/远端分流** → 校准 → **框口三分支**（直接套 / 偏移 / 打散） |
| 流程失败 | `KeepRunningUntilFailure` 遇到失败即结束整场 | **`RetryUnlessHardFail`**：流程二/三失败只重启本轮，比赛不提前结束 |
| 首轮 | 与后续轮次相同 | 新增 `FirstCaptureBlocks`：**只套绿色物资**（满足规则前置条件），运完回中心 |
| 框口安全 | 无专门复核 | `FrameGateGuard` 抬框前窗口复核；危险块/第二块检测到即失败 |
| 流程零 | 无独立出发流程 | `DriveStraightYawHold`：过减速带航向闭环，停车落地再转正 |
| 近端检测话题 | `/camera2/detections`（错） | **`/camera1/detections`**（已修） |
| 文档 | `bt_manual_test.md` 1755 行 | 精简重写为 1483 行，新增流程零/首轮/诊断章节 |

---

## 2. 版本与分支状态

```
2873b59 ─┬─ 2a802c5 ─ 2616d56 ─ 20c9c40   board/flow2-refactor-20261205（板卡）
         │                            └── origin/backup/board-colleague-20261213（备份）
         └─ 4199c71 ─ 2104ead ─ 1f03df8   main（本地，已合并板卡版）
```

- 板卡上的工作区改动已提交为 `20c9c40`，**没有丢失**。
- 本地 `main` 合并时冲突统一取板卡版；主机独有的三份文档保留：
  `flow2_implementation_notes.md`、`flow3_implementation_notes.md`、`coordinate_frames.md`。
- 旧版 `bt_manual_test.md` 可在本地取回：`git show 4199c71:doc/rescue/bt_manual_test.md`。
- `main` 尚未推送 origin。

---

## 3. 系统分层与话题

```
感知层                       决策层                     执行层
─────────                    ─────────                  ─────────
dual_usb_cam_node            decision_node              serial_bridge_node
 yolo11_detector  ──/camera1/detections──┐               （唯一串口通道，
                                         ├─► BT 4.11 树  0.2 s 超时补零速、
near_align_node  ──/decision/fine_align_feedback──┘       动作中屏蔽 cmd_vel）
frame_gate_node  ──/decision/frame_gate_feedback──┘
block_localizer  ──/block_perception/blocks_camera──┘
                 ──/block_perception/odom_aligned──┘
```

### 3.1 决策节点订阅

| 话题 | 类型 | 用途 |
|---|---|---|
| `/vehicle/online` | `std_msgs/Bool` | 看门狗：串口桥在线 |
| `/vehicle/state` | `VehicleState` | 控制源（必须 host） |
| `/vehicle/field_status` | `FieldStatus` | 出发区编号、红蓝方（latched） |
| `/vehicle/event` | `VehicleEvent` | 急停事件 |
| `/block_perception/odom_aligned` | `nav_msgs/Odometry` | 地图系位姿（原点=发车点，+x=上电相机光轴） |
| `/block_perception/blocks_camera` | `BlockDetectionArray` | 相机系物块（流程一伺服） |
| `/decision/fine_align_feedback` | `FineAlignFeedback` | 近距校准反馈 |
| `/decision/frame_gate_feedback` | `FrameGateFeedback` | 框口判定反馈 |
| `/camera1/detections` | `Detection2DArray` | 落框后邻块观察 |

### 3.2 决策节点发布

| 话题 | 类型 | 说明 |
|---|---|---|
| `/decision/cmd_vel` | `geometry_msgs/Twist` | 车体系 m/s、rad/s，**每 tick 重发** |
| `/decision/cmd_servo` | `ServoCommand` | 2 号舵机，0~270° |

### 3.3 消息要点

- `BlockDetection`：相机系 `forward_m/left_m/range_m/bearing_deg`，类别 0=物资 1=危险 2=核心 3=伤员。
- `FineAlignFeedback`：`valid / ready_to_enclose / centered / target_in_frame / vx,vy,wz / err_u,err_v`。
- `FrameGateFeedback`：`suitable / separable / forbidden_blocked / inside_target_count / partial_target_count / pair_gap / adjust_vx,adjust_vy / state`。

---

## 4. 行为树结构

### 4.1 主树

```
ReactiveSequence
├── VehicleOnline            每 tick 复查，离线即 halt 整棵树
├── HostControlActive
├── NotEmergedStop
├── FieldStatusKnown
└── Sequence
    ├── Departure                 流程零（RunOnce 内部）
    ├── ChargeCenter              流程一（RunOnce 内部）
    ├── FirstCaptureBlocks        首轮：只套绿色物资，运完回中心
    └── KeepRunningUntilFailure
        └── RetryUnlessHardFail
            └── CaptureAndTransport
                ├── CaptureBlocks         (_skipIf="delivery_push_complete")
                └── TransportSafeZone
```

要点：

- **外层 ReactiveSequence** 只做守卫；任何守卫变假 → halt 当前动作（节点 `onHalted` 发零速）。
- **`RetryUnlessHardFail hard_fail="false"`**：子树返回 FAILURE 时改为立即重跑，永不向上传递失败。
  只有树外看门狗（急停、离线、失去控制权）能中止整场。
- `CaptureAndTransport` 用 `_autoremap`，同名参数自动沿黑板传递，主树里不再逐项搬参数。
- `_skipIf="delivery_push_complete"`：当前只在「带 return_to_center 的轮次」被置 true，
  主循环轮次该值恒为 false，属预留逻辑。

### 4.2 流程零：越障出发 `Departure`

- 节点：`DriveStraightYawHold`
- 低速直行（默认 0.5 m/s）+ `odom_aligned` yaw 的 PD 航向保持；
- 偏差超过 `departure_stop_threshold_deg`（15°）→ 停车让三轮落地 → 原地转正 → 继续；
- 走满 `departure_distance`（0.7 m）后做末次对准，误差小于 `departure_exit_tol_deg`（3°）才成功；
- 失败只重试本轮，不结束比赛。

### 4.3 流程一：冲向中心区 `ChargeCenter`

1. `ServoSet` 先把框降到打散中间角（155°）；
2. `VisionServoCharge`：用 `blocks_camera` 整堆质心方位修正航向，里程计走满 `charge_distance`（2.0 m）停车；
   `departure_distance` 会从 `charge_distance` 中扣除，总里程不变；
3. 近端目标进入触发区后：追加前冲 → 自转 360° → 框回 135°，把聚堆物块扫开；
4. 检测超时退化为纯航向保持；里程计中断立即停车。

### 4.4 首轮 `FirstCaptureBlocks`

```xml
<RunOnce>
  <RetryUnlessHardFail hard_fail="false">
    <SubTree ID="CaptureAndTransport" _autoremap="true"
             target_class_mask="1" required_capture_class="0"
             return_to_center="true"
             delivery_push_complete="{first_delivery_push_complete}"/>
  </RetryUnlessHardFail>
</RunOnce>
```

- `target_class_mask=1`：只看物资（bit0）；`required_capture_class=0`：只套绿色普通物资；
- 成功投送后回中心区附近（`return_to_center=true`）；
- 该轮会把 `first_delivery_push_complete` 置 true，之后主循环不再走这条分支。
- **规则依据**：至少先运 1 个普通物资，才能运核心物资和伤员，否则本轮结束。

### 4.5 流程二：套取 `CaptureBlocks`

```
Sequence
├── LogMessage [flow2] start
├── RetryUnlessHardFail (hard_fail=false)
│   └── Sequence
│       ├── ServoSet 135°（每轮复位常态）
│       ├── SearchForTarget
│       │   ├── 分段后退（0.35 m/s，最多 0.6 m），每段停稳后观察
│       │   ├── 无目标 → 定角自转扫描，转满 360° 仍无 → 本轮失败重来
│       │   ├── 近端命中 → target_source=near
│       │   └── 远端命中 → target_source=far，输出地图锚点 target_x/y
│       ├── Fallback
│       │   ├── near 分支：FineAlign（图像伺服居中）
│       │   └── far  分支：ApproachBlock（追地图点）→ FineAlign
│       └── Fallback（框口三分支）
│           ├── 单块：GateSuitable → FrameGateGuard 短窗口复核
│           ├── 两块有缝：GateSeparable → OffsetCapture（≤5 步微移）→ FrameGateGuard
│           └── 其他：ForceFailure(ScatterAction)   ← 打散后本轮失败，重来
├── ServoSet 160°（落框住物块）
├── PostEncloseTurn（近端还有邻块时反向微转，防框边蹭块）
└── LogMessage [flow2] done
```

关键语义：

- `FineAlign` 在 `ready_to_enclose` **或** `centered` 时结束。流程二用 `centered`
  （目标进中心邻域即可，旁边允许有第二块），再由框口判定决定套/偏/打散。
- `FrameGateGuard` 在一个窗口内多次采样，出现过「框内/压边目标 ≥2」立即失败；
  窗口内至少 `gate_guard_min_suitable` 次 `suitable` 才放行——这是**防一次框两块**的保险。
- 打散动作 `ScatterAction`：后退一小段 → 框降 155° → 前推 0.1 m → 原地自转 360° → 框回 135°。
- 框口节点只在舵机处于 **135°±4°** 时有效；155° 打散期间发 `valid=false`。

### 4.6 流程三：运输 `TransportSafeZone`

状态机（`TransportToSafeZone`）：

```
160° 预推（0.12 m，推离块堆）
   → 155° 抬框带块
   → 地图系开到安全区入口对位点（位置/角度双闭环，转正门限 20°）
   → 舵机 128°（参数 flow3_push_angle_deg）
   → 按入口朝向前推 flow3_push_distance（0.5 m），带卡死检测
   → 后退 handoff_distance（0.45 m）交接
   → 可选 return_to_center：回中心区本方一侧（0.35 m 处）
```

- 路线由 `field_layout` 根据 `spawn_id`/`safe_zone` 计算，全部在 odom_aligned 地图系；
  地图 +x = 上电相机光轴 = 上电底盘朝向（雷达斜装的 yaw 不能当车头朝向，已用 `chassis_yaw_offset_deg≈45.5` 处理）。
- 物资/伤员半区用 `flow3_sub_area_offset`（0.22 m）区分横向目标。
- 输出安全区 AABB（`zone_*`），供搜索时排除已经运进安全区的物块。
- 推入有卡死检测：`stall_window` 内推进小于 `stall_min_progress` 判为卡住。

---

## 5. 对齐时必须知道的机制

| 机制 | 说明 | 失败后果 |
|---|---|---|
| `RetryUnlessHardFail` | 把子树失败转成重跑 | 流程二/三永不结束整场 |
| `RunOnce`（流程内部） | 单个子树文件单独加载时也只跑一次 | 无 |
| `_autoremap` | 子树端口按名字自动映射黑板 | 参数名写错会在加载期报错 |
| `target_source` | `near` / `far` | Fallback 自动选分支 |
| `suitable/separable` | 框口判定结果 | 决定套 / 偏 / 打散 |
| `centered` vs `ready_to_enclose` | centered 允许旁边有第二块 | 框口判定再裁决 |
| 安全不变量 | tick 20 Hz；cmd_vel 0.2 s 超时补零；halt 零速 | 见 §8 |

---

## 6. 参数速查（关键项）

完整参数在 `src/rescue_control/launch/decision.launch`。下表只列调试最常动的。

| 组 | 参数 | launch 默认 | 作用 |
|---|---|---|---|
| 流程零 | `departure_speed` / `departure_distance` | 0.5 / 0.7 | 越障速度、越障里程 |
| | `departure_stop_threshold_deg` | 15 | 超过即停车转正 |
| | `departure_exit_tol_deg` | 3 | 交给流程一前的对准容差 |
| 流程一 | `cruise_speed` / `charge_distance` | 0.7 / 2.0 | 冲中心速度、总位移 |
| | `servo_gain` / `servo_max_wz` | 1.5 / 1.0 | 质心方位→角速度 |
| | `scatter_mid_angle_deg` / `scatter_turn_deg` | 155 / 360 | 打散中间角、自转角度 |
| 搜索 | `backoff_speed` / `backoff_max_distance` | 0.35 / 0.6 | 后退速度、最大后退 |
| | `search_turn_step_deg` | 0（=corridor/2） | 每步扫描角度 |
| | `search_scan_timeout` | 45 | 整圈扫描超时 |
| | `near_search_min_conf` / `near_confirm_dwell` | 0.4 / 0.2 | 近端优先判据 |
| 校准 | `fine_vx_max/vy_max/wz_max` | 0.35 / 0.35 / 0.8 | 反馈限幅 |
| | `fine_timeout` | 15 | 校准总超时 |
| 框口 | `gate_guard_window` / `min_suitable` | 0.5 / 2 | 抬框前复核 |
| | `capture_micro_step_distance` / `max_steps` | 0.05 / 5 | 偏移套取 |
| 落框 | `enclose_angle_deg` / `enclose_settle` | 160 / 1.0 | 落框角度、等待 |
| | `post_enclose_turn_deg` | **15**（节点默认 6） | 落框后微转角 |
| 流程三 | `flow3_pre_push_distance` | 0.12 | 160° 预推 |
| | `flow3_push_angle_deg` | **128**（注释写 100） | 推入舵机角 |
| | `flow3_push_distance` / `handoff_distance` | 0.5 / 0.45 | 推入、交接后退 |
| | `flow3_stall_window` / `min_progress` | 1.0 / 0.01 | 推入卡死判定 |
| 全局 | `tick_rate` / `odom_timeout` | 20 / 0.5 | 主循环、里程计中断门限 |

> ⚠️ **launch 值覆盖节点默认值**。`post_enclose_turn_deg`（15 vs 6）、
> `flow3_push_angle_deg`（128 vs 100，且 XML 注释写 100°）等处源码注释与 launch 不一致，
> 调试时一律以 **launch 实际传参** 为准，注释仅作参考。

---

## 7. 上实车前的启动与验证

> 板卡上由队员手动起栈；本文只给命令与判读方法。

### 7.1 起栈顺序（建议）

```bash
# 1) 相机 + 检测（camera1 主路）
roslaunch rescue_control dual_usb_cam.launch
roslaunch rescue_control yolo11_detector.launch camera1_publish_debug_image:=true

# 2) 近距校准（内含框口节点）
roslaunch rescue_control near_align.launch

# 3) 串口桥
roslaunch rescue_control serial_bridge.launch

# 4) 决策
roslaunch rescue_control decision.launch
```

### 7.2 分层验证命令

```bash
# 感知是否正常
rostopic hz /camera1/detections
rostopic echo -n1 /block_perception/blocks_camera
rostopic echo /decision/fine_align_feedback      # 关键：valid/centered/ready
rostopic echo /decision/frame_gate_feedback      # 关键：suitable/state/in*_count
rostopic echo /block_perception/odom_aligned

# 决策输出
rostopic echo /decision/cmd_vel /decision/cmd_servo

# 看框口判定叠加图（调试框口最有用的手段）
rosrun image_view image_view image:=/camera1/debug_image _image_transport:=compressed
```

### 7.3 单独跑某个子树（不跑整场）

```bash
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/flows/capture_blocks.xml
```

可用子树：`departure.xml`、`charge_center.xml`、`capture_blocks.xml`、
`transport_safe_zone.xml`；整场用默认 `bt/main.xml`。

### 7.4 日志判读

| 日志前缀 | 含义 | 出问题先看 |
|---|---|---|
| `[flow0]` | 出发流程开始/结束 | 是否重复进入（RunOnce 失效） |
| `[flow1]` `[flow2]` `[flow3]` | 各流程开始/结束 | 是否在同一流程反复重启 |
| `[TransportToSafeZone]` | 运输状态机推进/推入进度 | `push done: x / y m`、`stall` |
| `[SearchForTarget]` | 后退分段、扫描步、命中来源 | `target_source=near/far` |
| `[FrameGateGuard]` | 复核采样与失败原因 | `multi`/`partial` 过多说明框口标定或余量偏松 |

---

## 8. 现象 → 原因 → 处理（按层排查）

先定位层级：**感知（话题有没有）→ 决策（树走没走到）→ 执行（桥有没有转发）**，
不要一上来改参数。

| 现象 | 优先怀疑 | 处理 |
|---|---|---|
| 树不启动 / 立即失败 | `/vehicle/online`、`/vehicle/state.source`、`/vehicle/field_status` 缺失 | 发布测试消息或检查串口桥 |
| 流程二原地转圈找目标 | `blocks_camera` 距离/方位不新鲜，或 `search_scan_timeout` 太短 | `rostopic echo` 看检测；检查 YOLO 阈值 |
| `fine_align_feedback` 一直 `valid=false` | 近端区域参数不匹配（`u_center/v_center/u_tol/v_tol/near_min_v`） | 先用 `near_align.launch u_center:=0.5 v_center:=0.5 ...` 放宽 |
| `frame_gate` 永远 `uncalibrated` | `frame_calibrated=false` 或四角未实测 | 按 §7.5 标定 |
| 框口总是 `multi`，永远打散 | 框口四角/余量偏松，或 `target_class_mask` 含无关类别 | 收 `risk_extra`、调四角 |
| 落框时把两块一起套住 | `FrameGateGuard` 窗口/次数不足 | 增大 `gate_guard_window` 或 `min_suitable` |
| 流程二成功后流程三不动 | `zone_valid=false`（安全区规划失败） | 检查 `field_status` 的 `spawn_id/safe_zone` |
| 流程三对位反复转 | `flow3_yaw_gate_deg` 太小 / 地图旋转 `flow3_map_rotation_deg` 不对 | 先确认安全区在 map 系方位 |
| 推入卡死 | 坡道/角度问题 | 看 `stall` 日志，调 `flow3_push_angle_deg`（128） |
| 整场莫名结束 | 理论上只有看门狗会中止 | 查 `/vehicle/event`、离线、急停 |

### 8.1 常被踩的坑

1. **`odom_aligned` 的 yaw 是雷达 yaw**，不是车头；车头差 `chassis_yaw_offset_deg`（≈45.5°）。
2. **近端检测只发 `/camera1/detections`**（本次修复），已无 camera2 依赖；
   `dual_usb_cam.launch` 默认只开一路（`camera2/enabled=false`）。
3. **框口判定只在 135° 有效**；调试时若手动改过舵机角，gate 会持续 `valid=false`。
4. **决策节点每 tick 重发 `/decision/cmd_vel`**；如果自己写节点测试，记得 20 Hz 以上重发，
   否则串口桥 0.2 s 超时会补零速。
5. **`RunOnce` 在流程内部**：单独加载子树文件也不会反复重跑。

### 8.2 框口四角标定（首次上实车必做）

1. 舵机 135°、空框，打开 `/camera1/debug_image`；
2. 读出框口四个角的像素坐标，分别除以图像宽/高得到归一化 `frame_u*/frame_v*`；
3. 依次填入 `frame_gate.launch`，并把 `frame_calibrated:=true`；
4. 放一个物块在框内中心，确认 `suitable=true`、`inside_target_count=1`；
5. 放两个贴边物块，确认出现 `separable` 或 `multi`，且 `adjust_*` 方向指向可分离一侧。

> 当前 `frame_u1..v4` 默认值只是参考初值（`frame_calibrated` 默认已置 true），
> **必须按实车相机重新测量**，否则框口判定不可信。

---

## 9. 当前未决 / 值得确认的点

| 项 | 说明 |
|---|---|
| `post_enclose_turn_deg` | launch 15°、节点默认 6°，以 launch 为准；确认哪个是想要的 |
| `flow3_push_angle_deg` | launch 128°、注释与节点默认 100°，确认实车推入角 |
| `frame_gate` 四角 | 默认值未在实车相机下标定 |
| `near_align` 区域 | `v_center=0.77 / v_tol=0.04` 需按框内实际位置复核 |
| `gripper`/舵机反馈 | `ServoCommand` 仍无到位/堵转反馈，防烧靠 `settle` 开环等待 |
| `delivery_push_complete` | 主循环轮次恒 false，`_skipIf` 暂为死条件（无害） |
| `main` 推送 | 本地 `main@1f03df8` 未推 origin |

---

## 10. 验收清单（每轮实车后打勾）

- [ ] 流程零：直线过坎无跑偏，末次对准误差 < 3°
- [ ] 流程一：质心伺服航向稳定，停车位置在中心区边缘
- [ ] 打散：框降至 155° → 自转 360° → 回 135° 动作完整
- [ ] 首轮：只套绿色（class 0），投送后回到中心附近
- [ ] 搜索：近端命中优先；扫满一圈无目标只重启本轮，比赛继续
- [ ] 框口：`suitable` 稳定出现后才落框；`FrameGateGuard` 拦住双块
- [ ] 落框：160° 到位，物块在框内，`PostEncloseTurn` 不蹭邻块
- [ ] 运输：160° 推离 → 155° 运输 → 128° 推入 → 后退交接，全程不撞安全区围栏
- [ ] 整场：流程二/三失败后自动重试，除非急停/离线否则不结束
