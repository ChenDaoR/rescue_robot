# 流程二实现笔记：打散、自转、套取搜索与重试

> 适用版本：`btcpp-integration` 分支，流程一/流程二打散中间角已改为 **155°**。
> 本文按“树结构 → 每个节点的状态机 → 每步的判据 → 参数 → 日志”的顺序写，
> 面向阅读代码和手调参数，不替代 `bt_manual_test.md` 的实车操作步骤。
>
> 文中“launch 值”指板卡与主机当前一致的 `decision.launch` 实际值；
> “节点默认”指 C++ 源码里 `BT::InputPort` / `pnh_.param` 的兜底值。
> 实车运行时 launch 值优先。
>
> **2026-12-05 更新**：流程二已重构为“固定后退搜索 + 简化框口分支”。
> 当前行为以第 0 节为准；第 4~7、9、11、14~18 节描述旧的
> `BackOffToView + AdaptiveCaptureSearch` 实现，保留作历史参考。

---

## 目录

0. [当前实现：流程二重构版](#0-当前实现流程二重构版)
1. [总体结构与重试语义（历史）](#1-总体结构与重试语义)
2. [数据通道与职责边界](#2-数据通道与职责边界)
3. [流程一触发后的打散（VisionServoCharge）](#3-流程一触发后的打散visionservocharge)
4. [流程二一次 attempt 的六个步骤（历史）](#4-流程二一次-attempt-的六个步骤)
5. [BackOffToView：分段倒车找观测位（历史）](#5-backofftoview分段倒车找观测位)
6. [SelectTarget：选目标（历史）](#6-selecttarget选目标)
7. [ApproachBlock：粗靠近](#7-approachblock粗靠近)
8. [frame_gate_node：框口数量判定](#8-frame_gate_node框口数量判定)
9. [AdaptiveCaptureSearch：自适应套取搜索（历史）](#9-adaptivecapturesearch自适应套取搜索)
10. [FineAlign 与 near_align_node：近距校准](#10-finealign-与-near_align_node近距校准)
11. [FrameGateGuard：落框前复核](#11-framegateguard落框前复核)
12. [套取动作：135° → 160°](#12-套取动作135--160)
13. [自转判断的实现细节](#13-自转判断的实现细节)
14. [重试、超时与失败语义汇总（历史）](#14-重试超时与失败语义汇总)
15. [参数总表](#15-参数总表)
16. [日志速查](#16-日志速查)
17. [已知现象与排查建议](#17-已知现象与排查建议)
18. [代码索引](#18-代码索引)

---

## 0. 当前实现：流程二重构版

### 0.1 目标流程

```
每轮开始
  └─ 舵机 135°
     └─ 先停稳检查近端（near_align）
        ├─ 近端稳定出现 → target_source=near
        │                 → FineAlign（图像伺服）→ 框口三选一
        └─ 近端没有 → 固定后退 backoff_max_distance（不判定、不分段）
                      → 停稳 backoff_segment_settle
                      → 观察/定角自转扫描；扫描和停稳期间持续看近端，
                        近端一旦稳定就优先切换
                         ├─ 远端命中 → target_source=far
                         │            → ApproachBlock 到 standoff
                         │            → FineAlign 到 centered
                         │            → 框口三选一
                         └─ 累计 360° 无目标 → hard fail，整棵树失败
框口三选一：
  单块可套 → 短确认 → 落 160°
  两块有缝 → 偏移最多 n 步 → 再确认；不行打散
  其他     → 打散
打散后本轮失败，回到“每轮开始”
落 160° 后：
  近端视野有其他物块 → 朝其质心反方向定角微转
  视野干净/检测不可用 → 跳过
```

- **近端优先**：每个停稳观察点先看 `near_align`，连续有效
  `near_confirm_dwell` 后切到近端，直接 `FineAlign`，不再走地图点/ApproachBlock。
- 捕获失败/打散后无限重试，直到成功；搜索 360° 无目标作为硬失败终止。
- 外层 `ReactiveSequence` 的 `VehicleOnline` / `HostControlActive` / `NotEmergedStop`
  等守卫仍然有效，急停/失联会中止整棵树。
- 落框后没有传感器复核；“落框即结束流程”。远端锚点 `target_x/y/class` 保留在黑板里，
  `flow2_done` 日志会打印并带 `target_source`，后续可加入姿态角复核。
- 落框后新增 `PostEncloseTurn`：看 camera2 原始检测，若视野里还有其他物块，
  朝这些物块质心的相反方向定角自转一点，避免框边蹭到邻块把车撑起。
  这是尽力而为的修正：视野干净、检测/里程计不可用或超时都直接跳过，不会让流程二失败。

### 0.2 子树结构

`bt/flows/capture_blocks.xml`：

```xml
<Sequence>
  <LogMessage flow2_start/>
  <RetryUnlessHardFail hard_fail="{search_hard_fail}">
    <Sequence>
      <ServoSet flow2_hold 135°/>        <!-- 每轮开头，修复旧版在重试外的问题 -->
      <SearchForTarget search/>          <!-- 近端优先 + 固定后退 + 定角扫描 -->
      <Fallback target_source_branch>
        <Sequence near_source>           <!-- 近端：直接 FineAlign -->
          <TargetSourceIs expected="near"/>
          <FineAlign fine_align_near/>
        </Sequence>
        <Sequence far_source>            <!-- 远端：地图点 + ApproachBlock -->
          <TargetSourceIs expected="far"/>
          <ApproachBlock approach/>
          <FineAlign fine_align_far/>
        </Sequence>
      </Fallback>
      <Fallback gate_branch>
        <Sequence case_single>           <!-- 单块 -->
          <GateSuitable/>
          <FrameGateGuard confirm_single/>
        </Sequence>
        <Sequence case_separable>        <!-- 两块有缝 -->
          <GateSeparable/>
          <OffsetCapture offset/>
          <FrameGateGuard confirm_after_offset/>
        </Sequence>
        <ForceFailure scatter_then_retry> <!-- 其他：打散并让本轮失败 -->
          <ScatterAction scatter/>
        </ForceFailure>
      </Fallback>
    </Sequence>
  </RetryUnlessHardFail>
  <ServoSet enclose 160°/>
  <PostEncloseTurn post_enclose_turn/>  <!-- 有其他物块则反向微转 -->
  <LogMessage flow2_done source=... anchor=.../>
</Sequence>
```

- `CaptureBlocks` 已移除 `RunOnce`：正式树用
  `KeepRunningUntilFailure(Sequence(CaptureBlocks, TransportSafeZone))` 循环多趟运输；
  单独加载本子树仍只执行一次。
- `SearchForTarget` 增加 `zone_valid/zone_x_min/...` 输入：流程三写入本方安全区的
  地图矩形后，远端候选会丢弃矩形内的目标，近端在机器人靠近安全区时被抑制。

- `Flow2_hold` 每轮都发 135° + `capture_hold_settle`，覆盖打散中途失败停在 155° 的情况。
- `SearchForTarget` 输出 `target_source=near/far`，`TargetSourceIs` 选择 near/far 分支。
- `RetryUnlessHardFail`：子节点 SUCCESS 结束；FAILURE 时读 `search_hard_fail`，
  为 true 立即整棵树失败，否则复位子节点重试。
- `ForceFailure` 包住 `ScatterAction`：打散正常完成或失败，本分支都返回 FAILURE，
  从而触发下一轮搜索。

### 0.3 SearchForTarget

相关代码：`src/rescue_control/src/bt_nodes/search_for_target.cpp`。

阶段：

```
kPreCheck（先看近端）→ kWaitOdom → kRetreat → kRetreatSettle → kObserve
   ├─ 近端稳定出现 → finishSuccess("near")
   ├─ 远端命中 → finishSuccess("far")
   ├─ 未命中且未满 360° → kTurn → kTurnSettle → kObserve
   └─ 未命中且已满 360° → finishFailure(hard=true)
```

- **近端优先**：`kPreCheck`、`kRetreatSettle`、`kObserve`、`kTurn`、`kTurnSettle`
  每 tick 读取 `near_align` 反馈；`valid=true` 且 `confidence >= near_min_conf`
  连续 `near_confirm_dwell` 后，输出 `target_source=near`，树里直接走 `FineAlign`。
  近端判定不需要 camera2 的距离/标定，只用图像伺服。
- **固定后退**：近端没有目标时，沿车体 -x 直退 `retreat_distance`（XML 复用 `backoff_max_distance`），
  速度 `retreat_speed`（复用 `backoff_speed`），不做视野判定、不分段。
- **停车观察**：停稳 `settle`（复用 `backoff_segment_settle`）后，
  在 `detect_window`（复用 `backoff_view_window`）内按检测帧计数；
  至少有 `detect_hits`（复用 `backoff_view_hits`）帧命中可套目标才成功。
  按 `WorldModel::blocksSeq()` 计帧，同一个检测帧不会重复计数。
- **命中判据**：与 `SelectTarget` 共用 `findBestTarget()`：
  类别 `target_class_mask`、置信度 `target_min_conf`、
  距离 `[target_range_min, target_range_max]`、车头走廊 `±target_corridor_deg`；
  按“邻居少 → 距离近 → 置信度高”排序。
- **自转扫描**：每步转 `turn_step_deg`；`<= 0` 时自动取
  `target_corridor_deg / 2`，并限制不超过走廊值。默认 0 → 走廊 35° → 17.5°。
  每步停稳 `settle` 后再观察；自转过程中也持续看近端，近端稳定就停车切换。
- **360° 判定**：累计转过 `2π` 后仍无命中 → `hard_fail=true`，返回 FAILURE。
  其他失败（里程计中断、单步超时、总扫描超时）返回 FAILURE 但 `hard_fail=false`，
  外层会重新搜索。
- 成功时输出 `target_source`：远端同时写 `target_x/y/class/range/bearing_deg/conf`
  并清 `hard_fail=false`；近端把 target_* 置 0/0/0/0/0/conf，避免复用上一次的旧锚点。

### 0.4 ApproachBlock 与 FineAlign

`ApproachBlock` 只服务远端目标：追地图点、停 standoff、把目标对到车头 +x。
近端目标（`target_source=near`）跳过 ApproachBlock，直接进入 FineAlign 的图像伺服。

`FineAlign` 的完成条件改为 `ready_to_enclose || centered`：

- `near_align_node` 新增 `centered` 字段：只看目标锚点是否稳定落在
  `u_center/v_center ± u_tol/v_tol` 内，持续 `ready_dwell`；
  **不要求框内只有一块**。
- `ready_to_enclose` 仍保留原来的严格条件（单块、无危险块在区域）。
- 这样两块同时在中心邻域时，`FineAlign` 也能结束，把“单块/两块有缝/其他”
  交给框口分支判断；不会因为板卡 `require_single=true` 卡到 15 s 超时。
- 危险块进入中心邻域时，`near_align` 会零速；`FineAlign` 等
  `fine_forbidden_dwell`（默认 0.3 s）后停稳返回 SUCCESS，交给框口分支打散。
- `FineAlign` 成功后零速并等 `fine_stop_settle`，再进入框口判定。

### 0.5 框口分支

1. **单块**：`GateSuitable` 读最新框口反馈，`gate.suitable==true` 后，
   `FrameGateGuard confirm_single` 在 `gate_guard_window` 内要求至少
   `gate_guard_min_suitable` 次 suitable，且期间不能出现两块/其他物块/危险块。
   通过 → 本轮成功 → 外层落 160°。
2. **两块有缝**：`GateSeparable` 判断 `gate.separable`（两块都在框内且有间隙，
   或一块稳稳在框内、另一块压边）。通过后 `OffsetCapture`：
   - 方向取框口反馈的 `adjust_vx/vy`（远离另一块）；
   - 每步速度 `capture_micro_speed`、位移 `capture_micro_step_distance`、
     停稳 `capture_micro_settle`，最多 `capture_micro_max_steps` 步（n 可配，0 表示禁用偏移）；
   - 任意一步后框口变 suitable → 返回 SUCCESS，再由 `confirm_after_offset` 确认；
   - 步数用完、方向不可用、或不再 separable → 返回 FAILURE，落到打散分支。
3. **其他**：`ScatterAction` 打散，`ForceFailure` 让本轮失败，回到搜索。

`GateSuitable` / `GateSeparable` 会最多等 `gate_wait_timeout` 取一帧新鲜反馈；
反馈无效或超时都返回 FAILURE，让 Fallback 继续下一个分支。

`ScatterAction` 从旧 `AdaptiveCaptureSearch` 抽出，动作与实车调好的一致：

```
后退 capture_backoff_distance @ capture_backoff_speed，停 capture_backoff_settle
→ 框降到 scatter_mid_angle_deg（155°），停 scatter_mid_settle
→ 前推 capture_push_distance @ capture_push_speed，停 capture_push_settle
→ 原地自转 scatter_turn_deg @ scatter_turn_wz，方向 scatter_turn_dir
→ 框抬回 scatter_rest_angle_deg（135°），停 scatter_rest_settle
```

### 0.6 重试与失败语义

- 普通失败：搜索软失败、`ApproachBlock` 失败、`FineAlign` 失败、
  偏移失败、落框前确认失败、打散完成 —— 都回到循环开头重新搜索，**不限次数**。
- 硬失败：`SearchForTarget` 累计 360° 无目标 → 整棵树 FAILURE。
  这是当前唯一的硬终止条件；后续可在这里扩展其他鲁棒策略。
- 每个子节点仍保留自己的超时（搜索总超时、靠近超时、校准超时、打散超时），
  防止单步卡死。
- 外层 `ReactiveSequence` 守卫（在线、上位机、未出界、场地状态）仍会中止整棵树。

### 0.7 参数

复用现有 launch 参数：

| 参数 | 用途 | 备注 |
|---|---|---|
| `backoff_max_distance` | 固定后退距离 | 板卡当前 0.6 m；实车可调 |
| `backoff_speed` | 后退速度 | 板卡当前 0.35 m/s |
| `backoff_segment_settle` | 后退/每步自转停稳时间 | 0.30 s |
| `backoff_view_window` | 每次停稳后的观察窗口 | 0.60 s |
| `backoff_view_hits` | 观察窗口内最少命中帧数 | 2 |
| `target_class_mask` / `target_min_conf` | 命中过滤 | 与 SelectTarget 共用 |
| `target_range_min/max` / `target_corridor_deg` | 命中距离带/走廊 | 0.5~1.3 m / 35° |
| `capture_micro_speed` / `step_distance` / `max_steps` / `settle` | 偏移套取 | n = `max_steps`，0 禁用偏移 |
| `capture_backoff_*` / `capture_push_*` / `scatter_*` | 打散动作 | 与实车调好的一致 |
| `gate_guard_window` / `min_suitable` / `timeout` | 落框前短确认 | 0.5 s / 2 次 / 3 s |
| `fine_*` | 近距校准执行层 | 含 `fine_stop_settle` |
| `gate_wait_timeout` | 等一帧新鲜框口反馈 | 0.5 s |
| `fine_forbidden_dwell` | 危险块压中心区的停稳时间 | 0.3 s |
| `near_search_min_conf` | 近端优先：near_align 最低置信度 | 0.4 |
| `near_confirm_dwell` | 近端目标连续有效多久才切换 | 0.2 s |
| `post_enclose_*` | 落框后微转 | 见 0.11 |

新增搜索参数：

| 参数 | 默认 | 含义 |
|---|---|---|
| `search_turn_step_deg` | 0.0 | 单步自转角；`<=0` 自动取 `target_corridor_deg/2`，并限制 ≤ 走廊 |
| `search_turn_wz` | 0.8 | 扫描自转角速度（rad/s） |
| `search_turn_dir` | +1 | +1 逆时针 / -1 顺时针 |
| `search_turn_timeout` | 3.0 | 单步自转超时（s） |
| `search_scan_timeout` | 45.0 | 整次 360° 扫描超时（s） |
| `search_wait_timeout` | 3.0 | 启动时等里程计超时（s） |

已从正式 `decision.launch` 清理的旧参数：`max_attempts`、`backoff_view_range_*`、
`backoff_view_lateral`、`backoff_view_stable`、`backoff_segment_distance`、
`backoff_unwind_*`、`capture_suitable_dwell`、`capture_confirm_min_hits`、
`capture_max_cycles`、`capture_slam_*`。旧节点/旧测试树仍保留代码默认值，
但正式树不再读取这些 launch 项。

### 0.8 预期日志

成功路径（近端优先）：

```
[SearchForTarget:search] pre-check near camera (valid=1)
[SearchForTarget:search] near target detected: state=centering conf=0.8x err=(...)
[TargetSourceIs:is_near] source=near
[FineAlign:fine_align_near] centered: ... / ready_to_enclose: ...
[GateSuitable:gate_suitable] true: state=single_ok inside=1 partial=0 ...
[FrameGateGuard:confirm_single] confirmed single target: ...
[decision] tree status -> SUCCESS
```

成功路径（远端）：

```
[SearchForTarget:search] retreat 0.600 m at 0.350 m/s
[SearchForTarget:search] retreat done: 0.602 / 0.600 m
[SearchForTarget:search] observe 0.60 s (need >=2 hits), swept 0.0/360 deg
[SearchForTarget:search] target found: class=0 range=... bearing=... -> map=(...)
[TargetSourceIs:is_far] source=far
[ApproachBlock:approach] target locked ... / approach done: range=...
[FineAlign:fine_align_far] centered: state=multi(2) centered=1 ready=0 ...
[GateSuitable:gate_suitable] true: state=single_ok inside=1 partial=0 ...
[FrameGateGuard:confirm_single] confirmed single target: ...
[decision] tree status -> SUCCESS
```

打散路径：

```
[GateSeparable:gate_separable] true: state=pair_separated ...
[OffsetCapture:offset] step #1/5: ... dir=(...)
[OffsetCapture:offset] step #1 done ...
[OffsetCapture:offset] failure: offset steps exhausted (5 steps)
[ScatterAction:scatter] backoff done ... / frame lowered to 155.0 deg / push done / spin done
[RetryUnlessHardFail] child failed; retry #N
[SearchForTarget:search] retreat ...
```

搜索硬失败：

```
[SearchForTarget:search] no target at 360.0 deg: 0/2 hits in 0.60 s
[SearchForTarget:search] hard failure: full 360 deg scan without a target
[RetryUnlessHardFail] hard failure, stop retrying ...
[decision] tree status -> FAILURE
```

### 0.9 手调顺序

1. **先确认能否搜索到目标**：看 `SearchForTarget` 的 `retreat done` 和每次
   `observe` 的 `hits`。若一直 0 命中：
   - 固定后退距离是否合适（板卡 `backoff_max_distance` 当前 0.6 m）；
   - `target_range_min/max`、`target_corridor_deg` 是否过窄；
   - `search_turn_step_deg` 是否大于走廊（会被节点限制），或 `backoff_view_hits` 太大；
   - 远端距离本身是否标定偏大：`block_perception` 的 `v_source=center` 对地面物块会系统性偏大
     （约 `h/(h−H/2)`，h=0.15 m、5 cm 物块约 +20%）。先按 perception 的 3 点静态测试
     确认，再考虑 `v_source=bottom` 或重标 pitch/height。
2. **调近端优先**：看 `pre-check near camera` / `near target detected` / `TargetSourceIs`：
   - 误触发：提高 `near_search_min_conf` 或 `near_confirm_dwell`；
   - 近端目标出现但不切换：检查 `near_align` 反馈是否新鲜、`valid=true`、置信度是否达阈值；
   - 近端切换后 FineAlign 失败：看近端 `err_u/err_v` 和目标是否在图像边缘。
3. **调扫描步长**：默认 0（走廊一半）。步长越大扫得越快，但必须 ≤ 走廊；
   若经常“目标在视野里但某一步没命中”，减小步长或增大 `backoff_view_window`。
4. **调偏移**：`capture_micro_max_steps` 是 n。偏移失败先看
   `OffsetCapture` 的 `step #` 和 `state`；方向不可用检查 `frame_gate.launch`
   的 `k_vx_*/k_vy_*`；步数不够增大 n，但别把块推走。
5. **调打散**：沿用现有 `capture_backoff_*` / `capture_push_*` / `scatter_*`；
   先不要动，确认搜索和偏移都正常后再微调。
6. **调框口**：`bbox_scale`、`safe_margin`、`risk_extra` 仍按第 8.8 节。
7. **调中心邻域**：`near_align.launch` 的 `u_center/v_center/u_tol/v_tol/ready_dwell`；
   不要改板卡 `require_single`，`FineAlign` 已经用 `centered` 绕过单块限制。
8. **调确认窗口**：`gate_guard_window` / `gate_guard_min_suitable`；太短会误落，
   太长会拖慢每次成功。

### 0.10 代码索引


| 文件 | 作用 |
|---|---|
| `bt/flows/capture_blocks.xml` | 新流程二子树 |
| `src/bt_nodes/search_for_target.cpp` | 近端优先 + 固定后退 + 定角扫描 + 选中目标 |
| `include/.../target_source_is.h` | near/far 分支条件 |
| `src/bt_nodes/gate_conditions.cpp` | `GateSuitable` / `GateSeparable` |
| `src/bt_nodes/offset_capture.cpp` | 最多 n 步偏移套取 |
| `src/bt_nodes/scatter_action.cpp` | 从旧 CaptureSearch 抽出的打散动作 |
| `src/bt_nodes/post_enclose_turn.cpp` | 落框后朝其他物块反方向微转 |
| `src/decision/world_model.cpp` | 新增 camera2 原始检测缓存 |
| `src/bt_nodes/retry_unless_hard_fail.cpp` | 普通失败重试、硬失败终止 |
| `src/bt_nodes/fine_align.cpp` | `centered` 完成条件、危险块快速交接 |
| `src/bt_nodes/select_target.cpp` | `findBestTarget` 共享过滤/排序 |
| `scripts/near_align_node.py` | 新增 `centered` 反馈 |
| `msg/FineAlignFeedback.msg` | 新增 `bool centered` |
| `bt/main.xml` | `CaptureBlocks` 子树端口映射更新 |

### 0.11 落框后微转：PostEncloseTurn

**目的**：160° 框住后，框边可能只差几毫米就蹭到旁边物块，车一动就被撑起。
落框后先看近端视野，有其他物块就朝它的反方向让一点。

**数据源**：`decision_node` 直接订阅 `/camera2/detections`（`near_detections_topic`），
由 `WorldModel` 缓存为 `nearBlocks()`，带新鲜度和帧序号；不经过 `near_align`，
也不依赖 camera2 外参。

**状态机**：

```
kWaitFresh  等一帧新鲜 camera2 检测（wait_timeout）；没有就跳过
kObserve    按帧序号统计 window 内的检测：
              1) 取离 (center_u, center_v) 最近的框作为“已套住的块”
              2) 其余框去掉与它中心距离 ≤ 0.08 的重复框，作为“其他物块”
              3) 记录有其它物块的帧数、其他物块质心 u 的均值
            命中帧数 < min_hits → 跳过（视野干净）
kTurn       质心 u 相对 center_u 的符号决定方向：
              其他物块在图像右侧 → 向左（+wz）转
              其他物块在图像左侧 → 向右（-wz）转
            里程计闭环转到 turn_deg；超时/里程计中断 → 跳过
kSettle     零速 settle 后 SUCCESS
```

- 图像右侧对应车体右侧（与 `near_align` 的 `k_vy_u` 约定一致）；因此“向反方向转”
  就是 `other_u > center_u` 时 `wz>0`。
- 其他物块分居两侧、质心落在 `direction_deadband` 内时不转（往哪边都可能蹭到另一边）。
- 套取已经完成，本节点**只返回 SUCCESS**：缺端口、参数非法、检测/里程计不可用、
  超时都记日志后跳过，避免把一次成功套取变成流程失败。
- `center_u/center_v` 应与 `near_align.launch` 的 `u_center/v_center` 一致；
  板卡当前是 `(0.5, 0.77)`，改近端区域标定后同步改这两个值。

**参数（`decision.launch`）**：

| 参数 | 默认 | 说明 |
|---|---|---|
| `near_detections_topic` | `/camera2/detections` | camera2 原始检测 |
| `post_enclose_enable` | `true` | 关闭微转 |
| `post_enclose_wait_timeout` | 1.0 s | 等新鲜检测 |
| `post_enclose_window` | 0.5 s | 观察窗口 |
| `post_enclose_min_hits` | 2 | 有其它物块的最少帧数 |
| `post_enclose_min_score` | 0.5 | 其他物块最低置信度 |
| `post_enclose_class_mask` | 15 | 默认所有物块类别 |
| `post_enclose_center_u/v` | 0.5 / 0.77 | 已套物块图像锚点 |
| `post_enclose_deadband` | 0.02 | 质心居中死区 |
| `post_enclose_turn_deg` | 6.0 | 固定微转角 |
| `post_enclose_turn_wz` | 0.25 rad/s | 微转速度 |
| `post_enclose_settle` | 0.2 s | 转后停稳 |
| `post_enclose_timeout` | 3.0 s | 总超时 |

**日志**：

```text
[PostEncloseTurn:post_enclose_turn] camera2 detections ready; observe 0.50 s for other blocks
[PostEncloseTurn:post_enclose_turn] other blocks: hits=4/2 mean_u=0.83 -> turn CCW(+) 6.0 deg
[PostEncloseTurn:post_enclose_turn] nudge done: 6.0 deg in 0.42 s
[PostEncloseTurn:post_enclose_turn] done after 0.64 s
```

跳过时：

```text
[PostEncloseTurn:post_enclose_turn] skip: no other block in view
[PostEncloseTurn:post_enclose_turn] skip: no fresh camera2 detections
[PostEncloseTurn:post_enclose_turn] skip: other blocks straddle the image center
```

---

## 1. 总体结构与重试语义（历史）

### 1.1 正式树结构

`bt/main.xml`：

```
ReactiveSequence
├── VehicleOnline
├── HostControlActive
├── NotEmergedStop
├── FieldStatusKnown
└── Sequence
    ├── SubTree Departure       (flow0，内部 RunOnce)
    ├── SubTree ChargeCenter    (flow1，内部 RunOnce)
    ├── SubTree CaptureBlocks   (flow2，内部 RunOnce)
    └── Idle
```

`bt/flows/capture_blocks.xml`：

```
CaptureBlocks (RunOnce)
└── Sequence
    ├── LogMessage  [flow2] capture blocks
    ├── RetryUntilSuccessful(num_attempts={max_attempts})
    │   └── Sequence
    │       ├── BackOffToView        分段倒车到观测位
    │       ├── SelectTarget         选一个目标并写地图点
    │       ├── ApproachBlock        粗靠近到 standoff
    │       ├── AdaptiveCaptureSearch 框口判定 + 微调/打散搜索
    │       ├── FineAlign            消费 near_align 反馈做最终对中
    │       └── FrameGateGuard       落框前复核：框内/压边目标必须始终只有 1 个
    ├── ServoSet enclose  160°（在重试之外，只有 guard 通过才会执行）
    └── LogMessage  [flow2] block enclosed
```

### 1.2 RunOnce 的真实语义（为什么流程一失败后流程二还会跑）

BT.CPP 4.11 的 `RunOnce` 是装饰器，`then_skip` 默认 `true`：

- 第一次子节点结束时，返回子节点的真实状态（SUCCESS / FAILURE）；
- 之后每次 tick 直接返回 **SKIPPED**。

`Sequence` 对 SKIPPED 的处理是：**跳过该子节点，继续下一个子节点**，不把它当成失败。

所以实测会出现：

```
[VisionServoCharge] scatter push timeout
[decision] tree status -> FAILURE        ← 第一次 tick 返回 FAILURE
[flow2_start] [flow2] capture blocks     ← 下一次 tick：Departure/ChargeCenter 的 RunOnce 返回 SKIPPED，Sequence 继续
```

这不是 bug，是 `then_skip=true` 的结果。如果希望“流程一失败就停在失败状态”，可选：

- 给 `ChargeCenter` 内部的 `RunOnce` 加 `then_skip="false"`：之后永远返回第一次的 FAILURE（需要重启节点才能重跑）；
- 或在 `main.xml` 的 `SubTree ChargeCenter` 外包一层 `Precondition`；
- 或去掉 `RunOnce`，由外部显式管理。

当前实现保留“流程一失败也继续流程二”的行为，避免一次打散动作失败就让整场比赛停机。

### 1.3 RetryUntilSuccessful 的计数方式

`num_attempts` 是**总执行次数**（含第一次），不是“重试次数”。BT.CPP 源码逻辑：

```
try_count_ = 0
while (try_count_ < max_attempts) {
    status = child.tick()
    if SUCCESS: 返回 SUCCESS
    if FAILURE: try_count_ += 1  // 然后继续循环
}
返回 FAILURE
```

因此 `max_attempts=2` 表示：

- 第 1 次 attempt：BackOff → Select → Approach → Search → FineAlign → Guard；
- 任一步 FAILURE → 整个 attempt 失败；
- 第 2 次 attempt 从 `BackOffToView` 重新开始；
- 第 2 次也失败 → `CaptureBlocks` 返回 FAILURE，外层树 FAILURE。

注意：**后退阶段失败也算一次 attempt**。实测中常见“第一次后退因检测丢失失败、第二次 FineAlign 超时”，两次预算就用完了。

### 1.4 外层守卫与中止

`ReactiveSequence` 的四个守卫每个 tick 都会重新检查：

- `/vehicle/online`
- `/vehicle/state` 的控制源是否为 HOST
- 未触发急停
- 场地状态已收到

任一守卫失败，整棵树被 halt，`decision_node` 在 `zero_on_abort=true` 时补发零速并进入 IDLE。
因为各流程内部有 `RunOnce`，中止后重新切回 HOST 时：
- 已完成的流程不会重跑；
- 未完成的流程从**当前位置**继续（例如流程一会重新按当前点计 `charge_distance`）。

---

## 2. 数据通道与职责边界

| 话题 | 发布者 | 消费者 | 内容 |
|---|---|---|---|
| `/camera2/detections` | YOLO | `near_align_node`、`frame_gate_node` | 近端俯视相机原始框 |
| `/decision/fine_align_feedback` | `near_align_node` | `FineAlign`、`VisionServoCharge`（near servo / 触发） | 锚点、误差、建议速度、ready、in_frame |
| `/decision/frame_gate_feedback` | `frame_gate_node` | `AdaptiveCaptureSearch`、`FrameGateGuard` | 框内/压边数量、suitable、separable、微调方向 |
| `/block_perception/blocks_camera` | 远端感知 | `BackOffToView`、`SelectTarget`、`ApproachBlock`、`VisionServoCharge` | 远端相机系物块（距离/左向/类别/置信度） |
| `/block_perception/odom_aligned` | 定位 | 所有运动节点 | 地图系位姿与 yaw |
| `/decision/cmd_vel` | 各运动节点 | 串口桥 | 车体速度 |
| `/decision/cmd_servo` | `ServoSet` / 搜索节点 | 串口桥 | 舵机 id + 角度 |

职责约定：

- `frame_gate_node` / `near_align_node` 只做**图像判定**，不发任何运动指令；
- BT 动作节点负责限幅、超时、停车兜底；
- 所有“新鲜度”判断都在消费端自己完成，`WorldModel` 只缓存最近一帧和收到时间。

`WorldModel` 的新鲜度用 **steady_clock 收到消息的时刻**，不是消息头里的 stamp：

- `odomFresh(t)`：`now - odom.last_rx <= t`；
- `blocksFresh(t)`、`fineAlignFresh(t)`、`frameGateFresh(t)` 同理。

---

## 3. 流程一触发后的打散（VisionServoCharge）

相关代码：`src/rescue_control/src/bt_nodes/servo.cpp`，类 `VisionServoCharge`。

### 3.1 触发条件

流程一正常走视觉伺服直行，同时每个 tick 看近端反馈：

```
near_fresh = fineAlignFresh(fine_feedback_timeout=0.3)
触发 = near_fresh && near.valid && near.target_in_frame
```

`target_in_frame` 由 `near_align_node` 给出：

```
|err_u| <= trigger_u_tol (0.5) &&
|err_v| <= trigger_v_tol (0.25) &&
没有 danger 在触发区内
```

触发要持续 `near_trigger_dwell`（launch 0.05 s）；中途目标离开触发区则取消本次触发。

触发前的运动律（便于理解打散前的位姿）：

- 远端 `blocks_camera` 有效时：整堆质心方位 `θ_body`，`wz = clamp(servo_gain*θ_body, ±servo_max_wz)`；
  `|θ_body| > 60°` 时先原地转，`vx=0`；
- 远端丢失、但近端反馈有效时：保持巡航 `vx`，用 `vy = clamp(-near_lateral_gain*err_u, ±near_max_vy)` 横移修正，
  同时用里程计保持进入流程时的航向；
- 两者都无效时：纯航向保持（`servo_hold_gain`）；
- 停车只看里程计直线位移是否达到 `distance`，视觉只负责对准。

### 3.2 打散状态机

流程一子树 `charge_center.xml` 在 `VisionServoCharge` 之前先有一个独立的 `ServoSet`：

```
ServoSet precharge_frame: id=servo_id, angle=scatter_mid_angle_deg (155°),
                          settle=scatter_mid_settle (0.5 s)
```

含义：流程零（越障出发）结束后、正式冲向物块堆之前，**先把框落到 155° 中间态**。
这样不依赖近端相机是否及时报 `target_in_frame`；即使近端检测闪烁，框也已经处于打散高度。
触发打散时 `VisionServoCharge` 仍会再发一次 155°（机构已经在 155°，无实际动作）。

随后是 `VisionServoCharge` 内部状态机：

| 阶段 | 行为 | 结束条件 | 失败条件 |
|---|---|---|---|
| `kRunning` | 视觉伺服直行；监视触发 | 里程达到 `distance` 或触发确认 | 里程计超时/丢失 |
| `kScatterDrop` | 零速；发舵机 **155°** | `scatter_mid_settle`（0.5 s） | 无 |
| `kScatterPush` | 以 `scatter_speed`（0.6 m/s）继续前冲，yaw 用里程计保持 | 位移达到 `scatter_extra_distance`（0.25 m） | 前冲超时（`scatter_push_timeout` 3 s）或里程计失效 |
| `kScatterSpin` | 原地自转 `scatter_turn_deg`（360°），`scatter_turn_wz`（1.0 rad/s） | 累计转角达到目标（容差 2°） | `scatter_turn_timeout`（8 s）或里程计失效 |
| `kScatterRest` | 零速；发舵机 **135°** | `scatter_rest_settle`（0.5 s） | 无 |

细节：

- `kScatterDrop` 的 155° 指令只发一次，靠固定等待时间当“机构到位”；舵机没有角度反馈。
- `kScatterPush` 的位移用 odom 起止点的欧氏距离，不是沿车头投影；yaw 保持用 `scatter_yaw_`（进入前冲时的 yaw）。
- `kScatterSpin` 用逐 tick 累加 yaw 增量（见第 13 节），结束后输出 `spin_yaw_deg=999`，表示“流程二不需要回正”。
- 自转为整圈，结束时朝向与开始时基本一致；`BackOffToView` 的 unwind 逻辑仍保留，但当前流程不会触发。
- 距离保底（没触发近端目标）直接结束流程一，**不执行打散**，也不动舵机。

### 3.3 为什么是 155°

机构标定：**90° 抬起、135° 常态、160° 落下框住**。

- 145° 时框离地太高，实测会顶在物块上把车架起来，前冲只走了 0.06 m 就超时；
- 155° 更接近 160°，框的侧梁能压到物块高度，前冲和自转才能把物块扫开；
- 90° 不再参与正式流程，只保留给 `lift_frame.xml` 机构自检。

### 3.4 参数

| 参数 | launch 值 | 节点默认 | 含义 |
|---|---|---|---|
| `near_trigger_dwell` | 0.05 | 0.05 | 近端目标在触发区持续多久才确认打散（s） |
| `scatter_extra_distance` | 0.25 | 0.2 | 触发后继续前冲的距离（m） |
| `scatter_speed` | 0.6 | 0.4 | 继续前冲速度（m/s） |
| `scatter_push_timeout` | 3.0 | 3.0 | 前冲超时（s） |
| `scatter_mid_angle_deg` | **155.0** | 155.0 | 打散时框先降到的中间角（度） |
| `scatter_mid_settle` | 0.5 | 0.5 | 降框后等待机构到位（s） |
| `scatter_turn_deg` | 360.0 | 360.0 | 原地自转角度（度） |
| `scatter_turn_wz` | 1.0 | 1.0 | 自转角速度（rad/s） |
| `scatter_turn_dir` | 1 | 1 | +1 逆时针 / -1 顺时针 |
| `scatter_turn_timeout` | 8.0 | 8.0 | 自转超时（s） |
| `scatter_rest_angle_deg` | 135.0 | 135.0 | 打散后抬回角度（度） |
| `scatter_rest_settle` | 0.5 | 0.5 | 抬回后等待（s） |

`scatter_mid_angle_deg` 等 8 个参数由流程一和流程二共用，板卡与主机 `decision.launch` 已对齐。

---

## 4. 流程二一次 attempt 的六个步骤

> 历史：旧版 `BackOffToView + SelectTarget + AdaptiveCaptureSearch` 的实现；
> 当前版见第 0 节。

进入流程二时，`capture_blocks.xml` 先执行一条 `ServoSet`：

```
ServoSet flow2_hold: id=servo_id, angle=scatter_rest_angle_deg (135°),
                     settle=scatter_rest_settle (0.5 s)
```

原因：流程一可能以打散结束（已经回到 135°），也可能因距离保底或中途失败停在 155°。
流程二统一先回 135° 常态，再开始后退找目标。

之后才进入 `RetryUntilSuccessful`：

| 顺序 | 节点 | 作用 | 失败后 |
|---|---|---|---|
| 1 | `BackOffToView` | 分段倒车到能稳定看到目标的距离 | 整个 attempt 失败，重试 |
| 2 | `SelectTarget` | 选一个可套取目标，写地图点 | 同上 |
| 3 | `ApproachBlock` | 追地图点，停在 standoff 并对准 | 同上 |
| 4 | `AdaptiveCaptureSearch` | 判框口；微调或打散；确认单块 | 同上 |
| 5 | `FineAlign` | 用 near_align 反馈做最终对中 | 同上 |
| 6 | `FrameGateGuard` | 落框前复核框口始终只有 1 个目标 | 同上 |

`ServoSet enclose 160°` 在 `RetryUntilSuccessful` **之外**：
只有六步全部成功、guard 通过，才会真正落框。

---

## 5. BackOffToView：分段倒车找观测位

> 历史：新流程已由 `SearchForTarget` 的固定后退 + 定角扫描替代；当前版见第 0 节。

相关代码：`src/rescue_control/src/bt_nodes/back_off.cpp`。

### 5.1 状态机

```
kWaitingOdom → (可选 kUnwind) → kSegmentMove → kSegmentSettle
      → kSegmentCheck ─成功→ kDone(SUCCESS)
                      ├失败但还有段/距离→ beginSegment → kSegmentMove
                      └退满 max_distance 仍无视野→ FAILURE
```

### 5.2 回正（unwind）

- 输入 `unwind_yaw_deg` 是流程一自转起点的绝对 yaw；`999` 表示不需要回正。
- 目标相对角 = `wrapPi(unwind_yaw_deg - start_yaw)`；如果绝对值 ≤ `unwind_tol_deg`（1°）直接跳过。
- 否则原地只发 `wz`（`unwind_wz` 0.5 rad/s），方向由目标符号决定，`vx=0`。
- 当前流程一自转为整圈、朝向不变，输出 999，因此这一步实际总是跳过。
- 超时计算会把回正时间额外加进去：`|目标角| / unwind_wz`。

### 5.3 分段倒车

每段：

1. 后退 `segment_distance`（0.10 m），速度 `-speed`（0.35 m/s）；
2. 停车稳定 `segment_settle`（0.30 s）；
3. 静止观察 `view_window`（0.60 s）；
4. 判定是否“看见目标”。

最后一段的段长会被缩短为剩余距离；当剩余距离 ≤ 段长时标记 `final_segment_`。

### 5.4 “看见目标”的判据

`hasViewCandidate()` 只认远端 `blocks_camera`，且必须新鲜（`blocks_timeout` 0.4 s）：

- `class_id` 在 `class_mask`（默认 bit0 material）里；
- `range` 在 `[range_min, range_max]` = `[0.7, 1.2]` m；
- `|left| <= lateral_max`（0.6 m）。

返回满足条件的数量 `count` 和最近距离 `nearest`。

### 5.5 两种放行方式

- **连续可见**：从第一次可见开始连续保持 `stable_time`（0.3 s）→ 立即成功；
- **累计命中**：每个观察窗口内，可见的“上升沿”计一次 `view_hits_`；窗口结束时如果
  `view_hits_ >= min_view_hits`（2）且最近一次命中在 `blocks_timeout` 内 → 成功。

每段开始时 `resetObservation()` 会清零命中数、连续可见计时和最近命中。

设计原因：实测远端 YOLO 在车停止时也只有约 18% 的帧能检出目标，原始 `/camera1/detections`
却每帧都有框；“连续 0.3 s 可见”几乎永远等不到，所以加入“窗口内累计命中”作为兜底。

### 5.6 最后一段与失败

- 最后一段（或已到 `max_distance`）观察窗口结束时：
  - 当前仍可见，或最近一次命中在 `blocks_timeout` 内 → 放行成功；
  - 否则失败：`reached max reverse distance ... without a view`。
- 任何阶段里程计丢失/超时 → 立即停车并失败。
- 总超时 = 倒车时间×1.8 + 4 s + 段数×(settle + window + 0.2 s) + 回正时间。

### 5.7 参数

| 参数 | launch 值 | 含义 |
|---|---|---|
| `backoff_speed` | 0.35 | 倒车速度（m/s） |
| `backoff_max_distance` | 0.5 | 最大倒车距离（m） |
| `backoff_view_range_min` / `_max` | 0.7 / 1.2 | 判定“看见”的距离带（m） |
| `backoff_view_lateral` | 0.6 | 允许的横向偏移（m） |
| `backoff_view_stable` | 0.3 | 连续可见时间（s） |
| `backoff_segment_distance` | 0.10 | 每段倒车距离（m） |
| `backoff_segment_settle` | 0.30 | 每段停车稳定时间（s） |
| `backoff_view_window` | 0.60 | 每段静止观察窗口（s） |
| `backoff_view_hits` | 2 | 窗口内最少命中次数 |
| `backoff_unwind_wz` | 0.5 | 回正角速度（rad/s） |
| `backoff_unwind_tol_deg` | 1.0 | 回正容差（度） |

---

## 6. SelectTarget：选目标

> 历史：过滤/排序逻辑已抽成 `findBestTarget()`，由 `SearchForTarget` 和
> `SelectTarget` 共用；新流程二不再单独跑 `SelectTarget`。当前版见第 0 节。

相关代码：`src/rescue_control/src/bt_nodes/select_target.cpp`。

### 6.1 过滤

只保留：

- 类别在 `target_class_mask`（默认 bit0 material）；
- 置信度 ≥ `target_min_conf`（launch 0.7）；
- 距离在 `[target_range_min, target_range_max]` = `[0.5, 1.3]` m；
- 方位在车头前向走廊 `±target_corridor_deg`（35°）内。

### 6.2 相机系 → 地图系

```
map_x = odom.x + cos(yaw) * forward - sin(yaw) * left
map_y = odom.y + sin(yaw) * forward + cos(yaw) * left
```

### 6.3 孤立度评分

对所有“类别和置信度合格”的检测（包括不在距离/走廊内的）两两算地图距离：

```
neighbors = 在 isolation_radius（0.3 m）内的其他检测数量
score     = 10 * neighbors + range - 0.5 * confidence
```

取 `score` 最小的候选。含义：**邻居越少越优先 → 距离越近越优先 → 置信度只做轻微加权**。
选择理由：框内的块越孤立，近距校准越容易只框住一个。

输出：`target_x`、`target_y`、`target_class`、`target_range`、`target_bearing_deg`、`target_conf`。

### 6.4 参数

| 参数 | launch 值 | 含义 |
|---|---|---|
| `target_class_mask` | 1 | 类别位掩码（bit0 material / bit1 danger / bit2 core / bit3 casualty） |
| `target_min_conf` | 0.7 | 最低置信度 |
| `target_range_min` / `_max` | 0.5 / 1.3 | 选目标距离带（m） |
| `target_corridor_deg` | 35.0 | 车头前向走廊（度） |
| `isolation_radius` | 0.3 | 孤立度半径（m） |
| `odom_timeout` / `blocks_timeout` | 0.5 / 0.4 | 里程计/检测新鲜度（s） |

---

## 7. ApproachBlock：粗靠近

相关代码：`src/rescue_control/src/bt_nodes/approach_block.cpp`。

### 7.1 目标刷新

靠近过程中持续用远端检测刷新目标地图点：

- 只取与 `target_class` 相同的检测；
- 换算到地图系后，与当前目标点距离 ≤ `lock_gate`（0.15 m）才认为关联成功；
- 取最近的一个，用 EMA 更新：`target = (1-α)·target + α·detection`，`ema_alpha=0.3`；
- 每次关联成功刷新 `last_seen_`；超过 `lock_timeout`（1.5 s）没有关联 → 失败。

### 7.2 运动律

把目标点转到车体系：

```
dx = target_x - odom.x
dy = target_y - odom.y
body_x =  cos(yaw)*dx + sin(yaw)*dy
body_y = -sin(yaw)*dx + cos(yaw)*dy
range  = hypot(body_x, body_y)
bearing = atan2(body_y, body_x)
```

- 如果 `range <= standoff` 且 `|bearing| <= align_tol` 持续 `align_dwell`（0.2 s）→ 成功；
- 否则：
  - `wz = clamp(gain * bearing, ±max_wz)`；
  - 默认 `vx = speed`；
  - 如果已在 standoff 内，或 `|bearing| > 45°`，则 `vx = 0`，先原地转正；
- 总超时 `approach_timeout`（10 s）。

### 7.3 参数

| 参数 | launch 值 | 含义 |
|---|---|---|
| `approach_speed` | 0.5 | 靠近速度（m/s） |
| `approach_gain` / `approach_max_wz` | 2.2 / 0.5 | 方位误差 → 角速度 |
| `approach_standoff` | 0.3 | 停车距离（m），交给近距校准 |
| `approach_align_tol_deg` / `_dwell` | 3.0 / 0.2 | 停车时的方位容差与保持时间 |
| `lock_gate` / `lock_timeout` | 0.15 / 1.5 | 目标关联门限（m）与丢失超时（s） |
| `approach_timeout` | 10.0 | 总超时（s） |
| `ema_alpha` | 0.3（节点默认） | 目标点 EMA 系数 |

---

## 8. frame_gate_node：框口数量判定

相关代码：`src/rescue_control/scripts/frame_gate_node.py`。
输入 `/camera2/detections`，输出 `/decision/frame_gate_feedback`。

### 8.1 框口标定

在 135° 常态、空框时标定框口四角（归一化图像坐标，顺时针）：

| 参数 | 默认/板卡值 | 含义 |
|---|---|---|
| `frame_u1` / `frame_v1` | 0.184 / 0.478 | 左上角 |
| `frame_u2` / `frame_v2` | 0.848 / 0.465 | 右上角 |
| `frame_u3` / `frame_v3` | 0.920 / 1.0 | 右下角（= 图像底边，底边开放） |
| `frame_u4` / `frame_v4` | 0.113 / 1.0 | 左下角（= 图像底边，底边开放） |
| `bbox_scale` | 0.80 | bbox 以底边中点为锚收缩，收掉 YOLO 框偏大的部分 |
| `safe_margin` | 0.0 | keeper 判定时向框口内收的余量 |
| `risk_extra` | 0.01 | 第二块风险区向框口外扩的余量 |
| `single_w` | 0.45 | 单块归一化宽度，用于间隙门槛 |
| `min_gap_ratio` | 0.5 | 两块间隙 ≥ 该值×`single_w` 才算“有缝” |
| `inside_margin` | 0.015 | **已弃用**，节点不再使用，仅保留兼容 |

### 8.2 框口判定（底部开放 + 上边两点）

框口按**底部开放**处理：物理框口的近半部分在画面外，多边形底边就是图像底边，
因此只判上边、左边、右边，不再要求 bbox 离底边有余量。

对每个 bbox：

1. 以底边中点为锚乘以 `bbox_scale`，得到缩放后的 bbox；
2. 取缩放后 bbox 的**上边两个角** TL、TR；
3. 每个角分别满足三条边即算在框口内：
   - `v >= 上边(u) + margin`
   - `u >= 左边(v) + margin`
   - `u <= 右边(v) - margin`
4. 两个角都满足 → 目标在框口内。

为什么两个点就够：当前标定的框口是向下张开的，bbox 轴对齐；上边两个角是最远、
最窄的约束，上边过了，下边两个角必然也过。

两级判定：

- **safe**：两个上角都满足 `inside(+safe_margin)`；
- **risk**：两个上角都满足 `inside(-risk_extra)`（区域向外扩）；
- `inside_target_count = safe 数`；
- `partial_target_count = risk 但不 safe 的数`；
- `in_frame_target = inside + partial`，即“风险区内目标数”。

其他类和危险类使用同一套开放框口判定：只要落入 risk 区就计入
`inside_other` / `forbidden_blocked`（保守计数）。旧的“bbox 与多边形相交”判定已删除。

### 8.3 suitable 的判据

```python
in_frame_target = inside_target + partial_target
suitable = (in_frame_target == 1 and inside_other == 0)
```

含义：**风险区内只有 1 个目标，且没有其他类别物块进入风险区**。
单个目标即使只在 risk 区（safe 不成立，例如略压边）也算 suitable；
这是 135° 常态“半框住也能套”的语义。

设计原因：旧实现要求 bbox 四角完整落在可见框口内并留 margin，而框口底边就是图像底边，
单块几乎永远不满足 `inside`，两块判断全部退化。现在底边开放 + 上边两点 + bbox 缩放，
既能接受半框住，又能用 risk 区识别第二块。

### 8.4 separable 的两种来源

1. **稳稳在框内恰好 2 块**（`inside=2`、`partial=0`、`other=0`）：
   - `keeper` 取离框口质心更近的一块，`other` 是另一块；
   - `gap = pair_gap(keeper, other)`；
   - `separable = gap >= min_gap_ratio * single_w`（板卡 0.5×0.45 = 0.225）。

2. **稳稳在框内 1 块 + 至少 1 块在风险区**（`inside=1`、`partial>=1`、`other=0`）：
   - `keeper` 是 safe 那块；
   - `other` 取与 keeper 间隙最小的 risk 目标；
   - 这一支**不再要求初始间隙门槛**，`separable=True`。

微调方向：

```
du = keeper.u - other.u
dv = keeper.v - other.v
(du, dv) 归一化
bx = k_vx_u * du + k_vx_v * dv
by = k_vy_u * du + k_vy_v * dv
(bx, by) 归一化 → adjust_vx / adjust_vy
```

板卡 `k_vx_u=0`、`k_vx_v=-0.75`、`k_vy_u=-0.5`、`k_vy_v=0`。
含义：图像里“把另一块往框外推”的方向，换成车体横移/前后方向。

### 8.5 状态优先级

| 状态 | 条件 |
|---|---|
| `single_ok` | `inside + partial == 1` 且 `inside_other == 0`（风险区只有 1 个） |
| `pair_separated` | 上面的两种 separable 情况 |
| `pair_tight` | `inside == 2`（且不 separable） |
| `multi` | `inside > 2` |
| `partial` | `partial > 0`（其余情况） |
| `other_block` | `inside_other > 0` |
| `no_target` | 没有目标进入风险区 |
| `uncalibrated` | `frame_calibrated=false` |
| `not_135` | 舵机不在 135°±`angle_tol_deg`，不判定（`valid=false`） |
| `servo_settling` | 刚发 135° 命令，未到 `servo_valid_delay`（`valid=false`） |
| `servo_unknown` | 尚未收到 servo 2 的命令（`valid=false`） |

注意：`suitable` 不直接考虑 danger；danger 进入风险区会让 `inside_other > 0`，
使 suitable 为 false，同时 `forbidden_blocked` 单独发布，搜索节点和 guard 会直接判失败。

### 8.6 新鲜度、135° 门控与发布

- 检测超过 `lost_timeout`（0.7 s）没更新 → 发布 `valid=false, state=no_target`；
- 默认 20 Hz 发布；
- 日志只在状态变化或距上次 ≥1 s 时打印，避免刷屏；
- 节点订阅 `/decision/cmd_servo`（`ServoCommand`），只跟踪 `servo_id=2`；
  只有当命令角度在 `valid_angle_deg`（135°）±`angle_tol_deg` 内、且距角度变化
  超过 `servo_valid_delay`（0.2 s）时才判定；否则发布 `valid=false`，
  state 为 `not_135` / `servo_settling` / `servo_unknown`；
- 打散周期前推到 155° 时 gate 自动无效，`CaptureSearch` 的提前停车分支不会触发，
  周期可以完整跑完；回到 135° 后 `CaptureSearch` 在 `kCheck` 里等待 gate 恢复有效
  （`waiting for frame gate at 135 deg`），而不是直接判失败；
- 舵机没有位置反馈，门控只能基于命令角度 + `servo_valid_delay`，不能确认真实到位。

### 8.7 其他参数

| 参数 | 板卡值 | 含义 |
|---|---|---|
| `target_class_mask` / `danger_class_mask` | 1 / 2 | material / danger |
| `min_score` | 0.4 | 最低置信度 |
| `frame_calibrated` | true | 标定完成标志 |
| `lost_timeout` / `publish_rate` | 0.7 / 20.0 | 检测丢失超时 / 发布频率 |
| `servo_cmd_topic` | `/decision/cmd_servo` | 舵机命令话题 |
| `servo_id` | 2 | 只跟踪 2 号舵机 |
| `valid_angle_deg` | 135.0 | 只在该角度下判定 |
| `angle_tol_deg` | 4.0 | 角度容差 |
| `servo_valid_delay` | 0.2 | 角度变化后等待机构到位再判定的时间 |

### 8.8 手调标定顺序（bbox_scale / safe_margin / risk_extra）

目标：让“稳稳在框内”和“第二块风险”两个边界符合实车落框结果，而不是只让框口多边形好看。

1. 保留现有四角标定，起点 `bbox_scale=0.80`、`safe_margin=0`、`risk_extra=0.01`；
2. 单块放框口正中：应 `single_ok`；若仍是 `partial`，说明上边/两侧仍偏严，
   把 `bbox_scale` 往 0.7 调（每次 0.02~0.05）；
3. 单块放左/右压边：仍应 `single_ok`（风险区唯一目标即可套）；
   若直接 `no_target`，说明 `bbox_scale` 太大（框没缩够）或 `risk_extra` 太小；
4. 单块放远边（图像上方）：能套住时应 `single_ok`；若判成 `partial/no_target`，
   优先调小 `bbox_scale`，不要先动 `safe_margin`；
5. 放第二块在框口左/右/远边外侧：应出现 `partial` 或 `inside_other`；
   如果第二块明明会被一起套住却仍 `single_ok`，增大 `risk_extra`（如 0.02、0.03）；
   如果第二块只是路过也被算风险，减小 `risk_extra`；
6. 两块一格：一稳一压边 → `pair_separated`；两块都稳 → `pair_tight`；
   两块都压边 → `partial`；不符合时先回看 `safe_margin`（keeper 边界）；
7. 每次只改一个参数，改完重启 `frame_gate_node`，用 `rostopic echo
   /decision/frame_gate_feedback` 看 `inside/partial/suitable/state`，
   并在 `/camera2/debug_image` 上确认 bbox 位置；
8. 参数只在 135° 下有效；打散 155° 时看到 `state=not_135` 是正常的。

---

## 9. AdaptiveCaptureSearch：自适应套取搜索

> 历史：新流程已拆成 `GateSuitable/GateSeparable + OffsetCapture + ScatterAction +
> RetryUnlessHardFail`；当前版见第 0 节。

相关代码：`src/rescue_control/src/bt_nodes/capture_search.cpp`。
这是流程二里最复杂的技能节点，同时控制底盘和舵机。

### 9.1 阶段枚举

| 阶段 | 作用 |
|---|---|
| `kHoldServo` | 发 135° 常态，等待 `capture_hold_settle` |
| `kWaitFeedback` | 等第一帧框口反馈，最多 `fine_wait_timeout`（3 s） |
| `kCheck` | 根据当前框口状态做决策 |
| `kMicroMove` | 沿微调方向平移一步 |
| `kMicroSettle` | 微调后等待检测刷新 |
| `kConfirmSuitable` | suitable 确认窗口 |
| `kScatterBackoff` | 打散周期：先后退 |
| `kScatterBackoffSettle` | 后退后停稳 |
| `kScatterMidSettle` | 框降到 155°，等待机构到位 |
| `kPush` | 前进一段（期间监视 suitable/separable） |
| `kPushSettle` | 前进后停稳 |
| `kScatterSpin` | 原地自转一周 |
| `kScatterRestSettle` | 框抬回 135°，等待 |
| `kDone` | 成功/失败结束 |

### 9.2 决策顺序（kCheck）

```cpp
if (!gate.valid && state in {not_135, servo_unknown, servo_settling})
                                  -> 等待 kWait（停车，等门控恢复）
if (!gate.valid)                  -> 失败 "frame gate invalid"
if (!gate.frame_known)            -> 失败 "frame polygon not calibrated"
if (gate.forbidden_blocked)       -> 失败 "danger block intersects frame"
if (gate.suitable && allow_suitable_) -> 进入确认窗口
if (gate.separable && micro_steps_ < micro_max_steps_) -> 微调
if (cycles_ < max_cycles_)        -> 打散周期
否则                              -> 失败 "capture search exhausted"
```

`kWait` 由整体 `capture_timeout` 兜底，用于打散回 135° 后 gate 还在
`servo_valid_delay` 内的短暂无效；其他无效状态（shutdown、no_target 等）仍直接失败。

`allow_suitable_` 的作用：如果确认窗口失败（没够命中数，或期间出现两块），
置 false；之后即使帧口仍报 suitable，也不会立刻再次进入确认，
必须先做一次微调或打散（这两个动作开始时会把 `allow_suitable_` 重置为 true），
避免在同一个位姿上反复“确认—失败—确认”。

### 9.3 suitable 确认窗口（kConfirmSuitable）

进入时：

- 停车；
- 记录 `confirm_start_`；
- `confirm_hits_ = 0`；
- 按 `gate.last_rx` 去重，每个新反馈样本只处理一次。

每个新样本：

1. `in_frame = inside_target + partial_target`（风险区目标数）；
2. 如果 `in_frame >= 2`、`inside_other > 0` 或 `forbidden_blocked`：
   - 立即拒绝，`allow_suitable_ = false`，回到 `kCheck`；
3. 如果 `gate.suitable`：`confirm_hits_ += 1`。

窗口结束（`suitable_dwell` 0.2 s）：

- `confirm_hits_ >= confirm_min_hits_`（2）→ 成功，进入 FineAlign；
- 否则 `allow_suitable_ = false`，回 `kCheck` 继续搜索。

注意：确认窗口期间如果框口反馈变陈旧，节点直接失败（`frame gate stale while confirming suitable`），
整个 `AdaptiveCaptureSearch` 失败，交给外层 retry。

### 9.4 微调（kMicroMove / kMicroSettle）

- 方向来自 `gate.adjust_vx/adjust_vy`，归一化；如果模长 < 0.2 直接失败；
- 以 `micro_speed`（0.15 m/s）沿该方向平移，直到 odom 位移达到 `micro_step_distance`（0.05 m）；
- 每步计数 `micro_steps_`，最多 `micro_max_steps`（5）；
- 完成后停车等 `micro_settle`（0.3 s），再回 `kCheck`；
- 平移过程中如果出现 `suitable`，立即停车进入确认窗口。

### 9.5 打散周期

触发条件：不是 suitable、不是可微调，且 `cycles_ < max_cycles_`（3）。

一个周期按顺序执行：

```
1. 后退 backoff_distance (0.10 m) @ backoff_speed (0.15 m/s)
2. 停稳 backoff_settle (0.2 s)
3. 舵机降到 scatter_mid_angle_deg (155°)，等 scatter_mid_settle (0.5 s)
4. 前进 push_distance (0.10 m) @ push_speed (0.30 m/s)
5. 停稳 push_settle (0.2 s)
6. 原地自转 scatter_turn_deg (360°) @ scatter_turn_wz (1.0 rad/s)
7. 舵机抬回 scatter_rest_angle_deg (135°)，等 scatter_rest_settle (0.5 s)
8. 回到 kCheck
```

前进阶段（第 4 步）在 155° 下执行，`frame_gate` 此时 `valid=false`
（state=`not_135`），所以 suitable/separable 提前停车分支不会触发，打散周期
会完整跑完“后退 → 降框 → 前推 → 自转 → 抬回”。代码里仍保留这两个检查
作为兜底（例如舵机门控参数异常时），但正常情况下打散前推不再被框口反馈打断。

注意：后退阶段不检查 suitable/separable，只按里程退完；这是当前实现的取舍，
因为后退时框口视角变化大，容易误判。真正判定在回到 `kCheck` 后做。

自转阶段：

- 用 odom yaw 逐 tick 累加，目标 360°，容差 2°；
- 自转期间只发 `wz`，不前进；
- 超时 `scatter_turn_timeout`（8 s）→ 整个搜索失败；
- 自转为整圈，结束时朝向基本不变，因此不需要回正。

周期计数 `cycles_` 在周期开始时加一；`max_cycles=3` 表示最多 3 个打散周期。
整体超时 `capture_timeout=30 s`，超时直接失败。

### 9.6 成功与失败

- 成功：确认窗口通过（`suitable confirmed: N hits in T s`）；
- 失败：框口无效/未标定/danger 压框/反馈陈旧/里程计失效/微调方向不可用/
  自转超时/打散轮数用尽/总超时。
- 成功后不代表已经套取，只是“可以把车交给 FineAlign 做最终对中”。

### 9.7 参数

| 参数 | launch 值 | 节点默认 | 含义 |
|---|---|---|---|
| `capture_hold_settle` | 0.3 | 0.3 | 启动时发 135° 后等待 |
| `capture_micro_speed` | 0.15 | 0.04 | 微调速度（m/s） |
| `capture_micro_step_distance` | 0.05 | 0.02 | 单步位移（m） |
| `capture_micro_max_steps` | 5 | 3 | 最大微调步数 |
| `capture_micro_settle` | 0.3 | 0.3 | 微调后等待（s） |
| `capture_suitable_dwell` | 0.2 | 0.2 | suitable 确认窗口（s） |
| `capture_confirm_min_hits` | 2 | 2 | 窗口内最少 suitable 样本数 |
| `capture_backoff_speed` | 0.15 | 0.10 | 打散周期后退速度（m/s） |
| `capture_backoff_distance` | 0.10 | 0.10 | 打散周期后退距离（m） |
| `capture_backoff_settle` | 0.2 | 0.2 | 后退后停稳（s） |
| `capture_push_speed` | 0.3 | 0.12 | 前进速度（m/s） |
| `capture_push_distance` | 0.1 | 0.06 | 前进距离（m） |
| `capture_push_settle` | 0.2 | 0.2 | 前进后停稳（s） |
| `capture_max_cycles` | 3 | 3 | 最大打散周期数 |
| `capture_timeout` | 30.0 | 30.0 | 搜索总超时（s） |
| `scatter_mid_angle_deg` | 155.0 | 155.0 | 打散中间角（度） |
| `scatter_mid_settle` | 0.5 | 0.5 | 降框后等待（s） |
| `scatter_turn_deg` | 360.0 | 360.0 | 自转角度（度） |
| `scatter_turn_wz` | 1.0 | 1.0 | 自转角速度（rad/s） |
| `scatter_turn_dir` | 1 | 1 | 自转方向 |
| `scatter_turn_timeout` | 8.0 | 8.0 | 自转超时（s） |
| `scatter_rest_angle_deg` | 135.0 | 135.0 | 打散后抬回角度（度） |
| `scatter_rest_settle` | 0.5 | 0.5 | 抬回后等待（s） |

---

## 10. FineAlign 与 near_align_node：近距校准

### 10.1 near_align_node：反馈是怎么算出来的

相关代码：`src/rescue_control/scripts/near_align_node.py`。

输入 `/camera2/detections`，输出 `/decision/fine_align_feedback`。

**候选**：类别在 `target_class_mask`，置信度 ≥ `min_score`；
`forbid_class_mask` 的框单独记为 forbidden。

**锚点**：默认是 bbox 中心 `(u, v)`；`use_bottom_center=true` 时用底边中点。

**跨帧关联**：

- 有跟踪目标时，选与上一帧锚点最近的候选；
- 距离 ≤ `assoc_gate`（0.25 归一化）→ 关联成功；
- 否则进入丢失计时，`lost_timeout`（0.7 s）内允许短暂丢失；
- 超时后清掉跟踪，重新选离区域中心最近的候选。

**框内目标区域**：`u_center=0.5`、`v_center=0.77`，
半宽 `u_tol=0.2`、半高 `v_tol=0.04`。

**误差与速度**：

```
e_u = u - u_center
e_v = v - v_center
死区：|e| < deadband (0.01) 时置 0
vx = clamp(k_vx_u*e_u + k_vx_v*e_v, vx_max)
vy = clamp(k_vy_u*e_u + k_vy_v*e_v, vy_max)
wz = 0
```

板卡增益：`k_vx_u=0`、`k_vx_v=-0.75`、`k_vy_u=-0.5`、`k_vy_v=0`；
near_align 自身限幅 `vx_max=vy_max=0.5`，决策层 `FineAlign` 再限到 0.35。

**ready 条件**：

```
在区域内（|e_u|<=u_tol 且 |e_v|<=v_tol）
且没有 forbidden 在区域内
且 require_single=true 时区域内目标数 == 1
且连续满足 ready_dwell (0.3 s)
-> ready_to_enclose = true
```

**centered 条件（流程二用）**：

```
|e_u| <= u_tol 且 |e_v| <= v_tol
且连续满足 ready_dwell (0.3 s)
-> centered = true
```

`centered` 只看几何中心邻域，不要求区域内只有一块，也不因 forbidden 置 false；
流程二用它结束微调，再由框口分支决定单块/两块有缝/打散。

**target_in_frame**（流程一触发用）：

```
|e_u| <= trigger_u_tol (0.5)
|e_v| <= trigger_v_tol (0.25)
且没有 forbidden 在区域内
```

**状态**：`centering`、`ready`、`forbidden`、`multi(n)`、`track_lost`、`no_target`。

### 10.2 FineAlign：执行与兜底

相关代码：`src/rescue_control/src/bt_nodes/fine_align.cpp`。

阶段：`kWaitingFeedback → kRunning → kStopping → kDone`。

- 启动后等第一帧反馈，最多 `fine_wait_timeout`（3 s）；等不到 → 失败；
- 每 tick 要求里程计新鲜（`odom_timeout` 0.5 s）；
- 要求反馈新鲜（`fine_feedback_timeout` 0.3 s）；已经收到过反馈后变陈旧 → 立即失败；
- `feedback.valid == false` → 零速保持，不动作；
- `feedback.valid == true` 且未完成：
  - 把 `feedback.vx/vy` 限幅到 `fine_vx_max/fine_vy_max`（0.35），`wz` 限到 `fine_wz_max`（0.8）；
  - 下发；
- `feedback.valid == true` 且 `(ready || centered) && confidence >= fine_min_confidence`（0.3）：
  - 立即零速；
  - 等 `fine_stop_settle`（0.2 s）；
  - 成功，进入框口分支；
- `feedback.state == "forbidden"` 持续 `fine_forbidden_dwell`（0.3 s）：
  - 零速停稳后返回 SUCCESS，交给框口分支（通常会打散）；
- 总超时 `fine_timeout`（15 s）→ 失败。

实测中如果 FineAlign 15 s 超时，日志会一直是：

```
[FineAlign] state=centering conf=0.9x raw=(0.2x, -0.1x, 0.000) cmd=(...)
[FineAlign] timeout after 15.x s without centered/ready feedback
```

含义是 near_align 一直认为锚点没进中心邻域，不是 FineAlign 自身卡死。
常见原因：

- 锚点 `e_v` 或 `e_u` 长期超出 `u_tol/v_tol`（区域标定/框口与物块实际位置不匹配）；
- 目标关联反复丢失（`track_lost`）；
- 框/机构被物块顶住，车实际没动，误差不收敛；
- `centered` 字段没有发布/消息未重编译（此时状态可能显示 `multi(n)` 但 centered 一直 false）。

### 10.3 参数

**near_align.launch（板卡值）**

| 参数 | 值 | 含义 |
|---|---|---|
| `target_class_mask` / `forbid_class_mask` | 1 / 2 | material / danger |
| `min_score` | 0.4 | 最低置信度 |
| `u_center` / `v_center` | 0.5 / 0.77 | 目标区域中心（归一化） |
| `u_tol` / `v_tol` | 0.2 / 0.04 | 区域半宽/半高 |
| `trigger_u_tol` / `trigger_v_tol` | 0.5 / 0.25 | 流程一触发区 |
| `ready_dwell` | 0.3 | 稳定在区域内多久才 ready（s） |
| `require_single` | true | 区域内只允许一个目标 |
| `use_bottom_center` | false | 锚点是否用底边中点 |
| `k_vx_u` / `k_vx_v` | 0 / -0.75 | 图像误差 → 前后速度 |
| `k_vy_u` / `k_vy_v` | -0.5 / 0 | 图像误差 → 横移速度 |
| `vx_max` / `vy_max` / `wz_max` | 0.5 / 0.5 / 0.3 | 节点内限幅 |
| `deadband_u` / `deadband_v` | 0.01 / 0.01 | 误差死区 |
| `assoc_gate` | 0.25 | 跨帧关联门限（归一化） |
| `lost_timeout` | 0.7 | 目标丢失超时（s） |
| `publish_rate` | 20.0 | 发布频率（Hz） |

**decision.launch 的 FineAlign 参数**

| 参数 | 值 | 含义 |
|---|---|---|
| `fine_feedback_timeout` | 0.3 | 反馈最大中断（s） |
| `fine_wait_timeout` | 3.0 | 等首帧反馈（s） |
| `fine_timeout` | 15.0 | 总超时（s） |
| `fine_vx_max` / `fine_vy_max` / `fine_wz_max` | 0.35 / 0.35 / 0.8 | 决策层限幅 |
| `fine_min_confidence` | 0.3 | ready/centered 所需最低置信度 |
| `fine_stop_settle` | 0.2 | 完成后零速稳定（s） |
| `fine_forbidden_dwell` | 0.3 | 危险块压中心区后交给框口判定的停稳时间（s） |

---

## 11. FrameGateGuard：落框前复核

相关代码：`src/rescue_control/src/bt_nodes/frame_gate_guard.cpp`。
位置：新流程中作为落框前短确认，出现两次：
`GateSuitable` 之后的 `confirm_single`，以及 `OffsetCapture` 之后的
`confirm_after_offset`。只读反馈，不发运动。

逻辑：

1. 启动后等待框口反馈，最多 `gate_guard_timeout`（3 s）；
2. 反馈必须新鲜（`fine_feedback_timeout` 0.3 s）；
3. 每个新样本（按 `gate.last_rx` 去重）：
   - 框口未标定 → 失败；
   - `forbidden_blocked` 或 `inside + partial >= 2` 或 `inside_other > 0` → 立即失败；
   - `gate.suitable` → 命中数 +1；
4. 观察窗口 `gate_guard_window`（0.5 s）结束后：
   - `suitable_hits >= gate_guard_min_suitable`（2）且最近一次 suitable 在反馈超时内 → 成功；
   - 否则失败。

设计原因：`GateSuitable`/`OffsetCapture` 只代表当前帧合适；落框前仍要观察一个短窗口，
防止两块的检测时隐时现、或偏移后相邻物块又进入框口。guard 失败会落到打散分支，
不会落框。

参数：

| 参数 | 值 | 含义 |
|---|---|---|
| `fine_feedback_timeout`（复用） | 0.3 | 框口反馈新鲜度（s） |
| `gate_guard_window` | 0.5 | 复核观察窗口（s） |
| `gate_guard_min_suitable` | 2 | 窗口内最少 suitable 样本 |
| `gate_guard_timeout` | 3.0 | 等待反馈总超时（s） |

---

## 12. 套取动作：135° → 160°

每轮循环开头的 `ServoSet flow2_hold` 已经把框恢复到 135°；某一轮框口分支成功、
`RetryUnlessHardFail` 退出后，`capture_blocks.xml` 只发一条 `ServoSet`：

```
ServoSet enclose: id=2, angle=enclose_angle_deg (160), settle=enclose_settle (1.0)
```

- 不再先发 90°；
- 135° 是常态，机构从 135° 直接落到 160° 框住；
- 90° 参数仍保留在 launch 和 `lift_frame.xml`，只用于机构自检；
- 舵机没有角度反馈，节点只发指令 + 等固定时间。

---

## 13. 自转判断的实现细节

流程一和流程二打散都用到“原地自转一周”，实现相同：

```cpp
// 进入自转时
spin_last_yaw_ = odom.yaw;
spin_accum_rad_ = 0;

// 每个 tick
spin_accum_rad_ += wrapPi(odom.yaw - spin_last_yaw_);
spin_last_yaw_ = odom.yaw;

target = scatter_turn_deg * M_PI / 180;
tol = 2 * M_PI / 180;
done = (dir > 0) ? (spin_accum_rad_ >= target - tol)
                 : (spin_accum_rad_ <= -target + tol);
```

要点：

- **不能**直接用 `wrapPi(odom.yaw - spin_start_yaw)` 与 360° 比较：
  `wrapPi` 会把角度折回 [-π, π]，整圈永远达不到；
- 逐 tick 累加增量可以跨过 ±π 的边界；
- 停止条件是“累加值 ≥ 目标 − 2°”，按 20 Hz tick、1.0 rad/s 计算，
  单 tick 约 2.9°，因此实际可能多转 0~3°，对整圈场景足够；
- 反向自转（`dir=-1`）时累加值为负，判据取反；
- 自转期间只发 `wz`，`vx=vy=0`；
- 超时独立计算，不按角度比例，直接 `scatter_turn_timeout`；
- 整圈结束时朝向与开始时基本一致，所以 `spin_yaw_deg` 写 999，
  `BackOffToView` 的 unwind 会被跳过。

如果以后改成非整圈（例如 180°），需要：

1. 在流程一自转开始时记录绝对 yaw，写入 `spin_yaw_deg`；
2. `BackOffToView` 会先原地转回这个绝对航向，再倒车；
3. 注意 `BackOffToView` 的 unwind 目标角是 `wrapPi(abs_yaw - start_yaw)`，
   只能处理 ±180° 范围内的回转。

---

## 14. 重试、超时与失败语义汇总

> 历史：以下按旧版 `BackOffToView + AdaptiveCaptureSearch` 汇总；
> 新版语义见 0.6。

### 14.1 一次 attempt 内部

| 阶段 | 失败条件 | 结果 |
|---|---|---|
| BackOffToView | 退满 max 仍无视野；里程计失效；总超时 | attempt 失败 |
| SelectTarget | 无新鲜检测/里程计；无候选 | attempt 失败 |
| ApproachBlock | 目标丢失 > lock_timeout；总超时；里程计失效 | attempt 失败 |
| AdaptiveCaptureSearch | 框口未标定/无效；danger；反馈陈旧；里程计失效；微调方向不可用；自转超时；轮数用尽；总超时 | attempt 失败 |
| FineAlign | 无反馈 > wait_timeout；反馈陈旧；里程计失效；目标连续丢失 1.5 s；总超时 | attempt 失败 |
| FrameGateGuard | 框口未标定；出现两块/其他块/danger；窗口内 suitable 不足；等反馈超时 | attempt 失败 |

任一步失败 → `RetryUntilSuccessful` 重置子树，下一次 attempt 从 `BackOffToView` 重新开始。

### 14.2 重试预算

- `max_attempts=2`（板卡当前值）表示最多两次完整 attempt；
- 后退阶段失败也会消耗一次；
- 两次都失败 → `CaptureBlocks` FAILURE → 树 FAILURE → Idle；
- 树 FAILURE 后不会自动落框，舵机保持 135°（流程二搜索在失败前会发 135°）。

如果现场经常第一次后退就丢检测，可以把 `max_attempts` 提到 3~4，
但每次 attempt 的耗时和风险都会增加。

### 14.3 时间尺度

- 所有节点用 `std::chrono::steady_clock` 计时；
- 超时是“本节点启动后”的墙钟时间，不是里程；
- 流程二的几个大超时：`capture_timeout=30 s`、`fine_timeout=15 s`、
  `approach_timeout=10 s`、BackOff 的公式超时；
- 外层没有单独的“流程二总超时”，由各阶段超时和 attempt 次数间接限制。

### 14.4 失败后的舵机状态

- `AdaptiveCaptureSearch` 失败时可能停在 155°（自转超时/里程计失效）；
- 正常成功结束会发 135°；
- `FineAlign`/guard 失败不会动舵机（保持 135°）；
- 重启 decision_node 不会自动把舵机回 135°，需要重新上电或手动发 135°。

---

## 15. 参数总表

> 历史：以下参数总表保留旧版；新版参数复用/新增/废弃见 0.7。

### 15.1 decision.launch（流程二部分）

> 主机与板卡当前逐字节一致；以下为启动默认值。

**后退 / 观测位**

| 参数 | 值 | 含义 |
|---|---|---|
| `backoff_speed` | 0.35 | 倒车速度（m/s） |
| `backoff_max_distance` | 0.5 | 最大倒车距离（m） |
| `backoff_view_range_min` / `_max` | 0.7 / 1.2 | 视野距离带（m） |
| `backoff_view_lateral` | 0.6 | 横向窗口（m） |
| `backoff_view_stable` | 0.3 | 连续可见时间（s） |
| `backoff_segment_distance` | 0.10 | 每段距离（m） |
| `backoff_segment_settle` | 0.30 | 每段停稳（s） |
| `backoff_view_window` | 0.60 | 每段观察窗口（s） |
| `backoff_view_hits` | 2 | 窗口内最少命中次数 |
| `backoff_unwind_wz` | 0.5 | 回正角速度（rad/s） |
| `backoff_unwind_tol_deg` | 1.0 | 回正容差（度） |

**选目标**

| 参数 | 值 | 含义 |
|---|---|---|
| `target_class_mask` | 1 | 类别位掩码 |
| `target_min_conf` | 0.7 | 最低置信度 |
| `target_range_min` / `_max` | 0.5 / 1.3 | 距离带（m） |
| `target_corridor_deg` | 35.0 | 前向走廊（度） |
| `isolation_radius` | 0.3 | 孤立度半径（m） |

**粗靠近**

| 参数 | 值 | 含义 |
|---|---|---|
| `approach_speed` | 0.5 | 靠近速度（m/s） |
| `approach_gain` / `approach_max_wz` | 2.2 / 0.5 | 航向伺服 |
| `approach_standoff` | 0.3 | 停车距离（m） |
| `approach_align_tol_deg` / `_dwell` | 3.0 / 0.2 | 停车对准容差/保持 |
| `lock_gate` / `lock_timeout` | 0.15 / 1.5 | 目标关联门限/丢失超时 |
| `approach_timeout` | 10.0 | 总超时（s） |

**框口搜索**

| 参数 | 值 | 含义 |
|---|---|---|
| `capture_hold_settle` | 0.3 | 135° 稳定（s） |
| `capture_micro_speed` | 0.15 | 微调速度（m/s） |
| `capture_micro_step_distance` | 0.05 | 微调单步（m） |
| `capture_micro_max_steps` | 5 | 最大微调步数 |
| `capture_micro_settle` | 0.3 | 微调后等待（s） |
| `capture_suitable_dwell` | 0.2 | suitable 确认窗口（s） |
| `capture_confirm_min_hits` | 2 | 确认窗口命中数 |
| `capture_backoff_speed` / `_distance` / `_settle` | 0.15 / 0.10 / 0.2 | 打散周期后退 |
| `capture_push_speed` / `_distance` / `_settle` | 0.3 / 0.1 / 0.2 | 打散周期前进 |
| `capture_max_cycles` | 3 | 最大打散周期 |
| `capture_timeout` | 30.0 | 搜索总超时（s） |

**近距校准 / 复核 / 落框**

| 参数 | 值 | 含义 |
|---|---|---|
| `fine_feedback_timeout` | 0.3 | 反馈新鲜度（s） |
| `fine_wait_timeout` | 3.0 | 等首帧反馈（s） |
| `fine_timeout` | 15.0 | 校准总超时（s） |
| `fine_vx_max` / `fine_vy_max` / `fine_wz_max` | 0.35 / 0.35 / 0.8 | 决策层限幅 |
| `fine_min_confidence` | 0.3 | ready 最低置信度 |
| `fine_stop_settle` | 0.2 | ready 后停稳（s） |
| `gate_guard_window` | 0.5 | 复核窗口（s） |
| `gate_guard_min_suitable` | 2 | 复核最少 suitable 数 |
| `gate_guard_timeout` | 3.0 | 等待反馈超时（s） |
| `enclose_angle_deg` / `enclose_settle` | 160.0 / 1.0 | 落框角度/等待 |
| `max_attempts` | 2 | 总 attempt 次数 |

**打散共用参数（流程一 + 流程二）**

| 参数 | 值 | 含义 |
|---|---|---|
| `scatter_mid_angle_deg` | 155.0 | 打散中间角（度） |
| `scatter_mid_settle` | 0.5 | 降框后等待（s） |
| `scatter_turn_deg` | 360.0 | 自转角度（度） |
| `scatter_turn_wz` | 1.0 | 自转角速度（rad/s） |
| `scatter_turn_dir` | 1 | +1 逆时针 / -1 顺时针 |
| `scatter_turn_timeout` | 8.0 | 自转超时（s） |
| `scatter_rest_angle_deg` | 135.0 | 打散后抬回角度（度） |
| `scatter_rest_settle` | 0.5 | 抬回后等待（s） |

流程一额外的 `scatter_extra_distance`/`scatter_speed`/`scatter_push_timeout` 见第 3.4 节。

### 15.4 launch 中保留但不再参与正式流程的参数

为了遵守“板卡 launch 只加行、不改现有值”的约定，下面这些旧参数仍留在 `decision.launch` 里，
但正式树不再读取或不再使用：

| 参数 | 状态 |
|---|---|
| `scatter_spin_deg` / `scatter_spin_wz` / `scatter_spin_dir` / `scatter_spin_timeout` | 旧流程一固定自转；已被 `scatter_turn_*` 取代 |
| `slam_enable` / `slam_lift_*` / `slam_down_*` / `slam_cycles` | 旧的“抬 90°→落 135°”补打散子树，已从 `main.xml` 移除 |
| `capture_slam_lift_*` / `capture_slam_down_*` | 旧流程二打散，已被打散周期取代 |
| `lift_angle_deg` / `lift_settle` | 仅 `bt/flows/lift_frame.xml` 机构自检使用 |

`decision_node` 已不再读取这些参数（launch 里仍存在是历史值，不影响运行）。

### 15.2 frame_gate.launch（板卡值）

见第 8.7 节与 8.1 节。

### 15.3 near_align.launch（板卡值）

见第 10.3 节。

---

## 16. 日志速查

> 历史：以下日志速查保留旧版；新版关键日志见 0.8。

| 日志 | 含义 |
|---|---|
| `[ServoSet:precharge_frame] command servo 2 -> 155.0 deg` | 流程一启动前先把框落到 155° |
| `[ServoSet:flow2_hold] command servo 2 -> 135.0 deg` | 流程二开始前把框恢复 135° |
| `[VisionServoCharge] near target in frame ... waiting ...` | 近端目标进入触发区，开始计时 |
| `[VisionServoCharge] scatter trigger confirmed: frame -> 155.0 deg` | 触发确认，发 155° |
| `[VisionServoCharge] command servo 2 -> 155.0 deg` | 实际舵机指令 |
| `[VisionServoCharge] scatter push start/done/timeout` | 前冲阶段 |
| `[VisionServoCharge] scatter spin X / 360 deg` | 自转进度（每 0.2 s） |
| `[VisionServoCharge] scatter spin done: ...; frame -> 135.0 deg` | 自转完成并发抬回 |
| `[BackOffToView] segment #N view hit 1/2` | 观察窗口内第一次命中 |
| `[BackOffToView] view ready ...` | 连续可见放行 |
| `[BackOffToView] view accepted ...` | 命中数放行 |
| `[BackOffToView] reached max ... without a view` | 退满仍看不到，失败 |
| `[SelectTarget] selected #...` | 选中目标 |
| `[ApproachBlock] target locked` | 远端检测关联成功 |
| `[ApproachBlock] approach done: range=...` | 到达 standoff 并对准 |
| `[frame_gate] servo angle=...; only judge at 135.0+/-4.0 deg` | gate 因舵机角度无效（155° 打散期间正常） |
| `[CaptureSearch] waiting for frame gate at 135 deg (state=...)` | 打散回 135° 后等待 gate 恢复有效 |
| `[CaptureSearch] cycle #N: state=...` | 选择打散周期 |
| `[CaptureSearch] scatter backoff done` | 打散周期后退完成 |
| `[CaptureSearch] command servo 2 -> 155.0 deg` | 打散降框 |
| `[CaptureSearch] frame lowered to 155.0 deg; push ...` | 降框完成，开始前进 |
| `[CaptureSearch] suitable during push; stop and confirm` | 前推中发现 suitable（155° 下 gate 应无效，出现说明舵机门控没生效） |
| `[CaptureSearch] suitable confirmed: N hits in T s` | 确认成功 |
| `[CaptureSearch] suitable rejected: in_frame=...` | 确认窗口出现两块/其他块 |
| `[CaptureSearch] scatter spin done ...; frame -> 135.0 deg` | 打散自转完成 |
| `[CaptureSearch] success/failure: ...` | 搜索结束 |
| `[FineAlign] feedback received: state=...` | 收到近距反馈 |
| `[FineAlign] ready_to_enclose ...` | 对中完成，准备落框 |
| `[FineAlign] timeout after ... without ready_to_enclose` | 15 s 校准超时 |
| `[FrameGateGuard] verify single target before enclose` | 开始落框前复核 |
| `[FrameGateGuard] suitable hit N/M` | 复核命中 |
| `[FrameGateGuard] refuse to enclose: in_frame=...` | 复核拒绝，触发重试 |
| `[FrameGateGuard] confirmed single target` | 复核通过，允许落框 |
| `[ServoSet:enclose] command servo 2 -> 160.0 deg` | 落框 |

---

## 17. 已知现象与排查建议

> 历史：以下排查建议针对旧版；新版排查见 0.9。

### 17.1 FineAlign 15 s 超时

日志表现：`state=centering` 持续、`raw/cmd` 一直有值，最后 `timeout after 15.x s`。

先查：

1. `/decision/fine_align_feedback` 的 `err_u/err_v` 是否长期超出 `u_tol/v_tol`；
2. `state` 是否 `track_lost` 或 `multi(n)`；
3. 车是否真的在动（框/机构被物块顶住时误差不会收敛）；
4. `u_center/v_center` 是否与框口实际位置匹配（换过相机/机构后需要重标）。

### 17.2 打散后仍不合格 / 物块没有散开

- 155° 仍偏高：可以再往 160° 靠（156~158），注意不要压得太深把车顶起；
- 前冲距离/速度不合适：调 `scatter_extra_distance` / `capture_push_distance`；
- 自转半径不够：自转中心在车体中心，物块太远时扫不到，先调前冲距离。

### 17.3 BackOffToView 退满仍看不到

- 先看 `view candidate` 的 count/nearest，确认是距离带、横向窗口还是检测断续；
- 检测断续优先用 `backoff_view_hits` 调整，不要先放宽 `backoff_view_range_*`；
- 近端有图像不代表远端窗口满足。

### 17.4 重试预算不够

- `max_attempts=2`，任一步失败都消耗一次；
- 如果第一次后退经常丢检测，先优化观测位/后退参数，再考虑加到 3。

### 17.5 套取时框住两个

- `AdaptiveCaptureSearch` 的 suitable 确认窗口负责第一次过滤；
- `FrameGateGuard` 负责 FineAlign 之后的第二次过滤；
- 如果仍然发生，检查 guard 是否在跑、框口标定是否准确、反馈是否新鲜。

---

## 18. 代码索引

> 历史：以下代码索引保留旧版；新版见 0.10。

| 内容 | 文件 |
|---|---|
| 树结构 | `src/rescue_control/bt/main.xml` |
| 流程二子树 | `src/rescue_control/bt/flows/capture_blocks.xml` |
| 流程一子树 | `src/rescue_control/bt/flows/charge_center.xml` |
| 流程一打散 + 视觉伺服 | `src/rescue_control/src/bt_nodes/servo.cpp`、`include/rescue_control/bt_nodes/servo.h` |
| 分段倒车 | `src/rescue_control/src/bt_nodes/back_off.cpp` |
| 选目标 | `src/rescue_control/src/bt_nodes/select_target.cpp` |
| 粗靠近 | `src/rescue_control/src/bt_nodes/approach_block.cpp` |
| 自适应搜索 | `src/rescue_control/src/bt_nodes/capture_search.cpp` |
| 近距校准执行 | `src/rescue_control/src/bt_nodes/fine_align.cpp` |
| 落框前复核 | `src/rescue_control/src/bt_nodes/frame_gate_guard.cpp` |
| 舵机单指令 | `src/rescue_control/src/bt_nodes/servo_set.cpp` |
| 框口判定算法 | `src/rescue_control/scripts/frame_gate_node.py` |
| 近距反馈算法 | `src/rescue_control/scripts/near_align_node.py` |
| 参数加载/黑板注入 | `src/rescue_control/src/decision_node.cpp` |
| 参数文件 | `src/rescue_control/launch/decision.launch`、`frame_gate.launch`、`near_align.launch` |
| BT.CPP `RunOnce` | `/home/feng/opt/btcpp-4.11/include/behaviortree_cpp/decorators/run_once_node.h` |
| BT.CPP `Sequence` | `/home/feng/src/btcpp-4.11-src/src/controls/sequence_node.cpp` |
| BT.CPP `Retry` | `/home/feng/src/btcpp-4.11-src/src/decorators/retry_node.cpp` |
