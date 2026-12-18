# 新框框内判定与手动配置

本文按 2026-12-14 主机当前代码解释 `frame_gate_node.py` 和流程二的使用方式。新框三边矩形已完成静态图像初标，本轮合并单摄伺服与板端定向撞击，实际套取效果未验证。本文中的命令供负责人手动执行，设备动作仍由负责人手动验证。

入口：[姿态与新框几何标定](frame_servo.md)、[流程二手调](../../rescue/bt_manual_test.md)、[标定原图叠加预览](../../rescue/images/frame_rect_110_20261214.html)。

## 1. 先区分三个“框”

| 名称 | 参数或来源 | 决定什么 |
|---|---|---|
| 机械套取框 | 实物与 110°/145° 姿态 | 实际能否避让、围住物块 |
| 图像框口区域 | `frame_u1..frame_v4` | 在图像中统计哪些物块可能被套入 |
| 视觉伺服目标区域 | near_align 的 `u_center/v_center/u_tol/v_tol` | 车辆把物块移动到哪里、何时结束对中 |

另一个容易混淆的框是 YOLO 的 bbox：`x1,y1,x2,y2` 是每个物块的检测框，不是机械框边界。

修改框口几何只改变计数和套取分支，不改变停车目标。修改伺服中心只改变对中目标，不会让框口跟着平移。两者必须分别标定，再用实际落框验证它们是否配合。

## 2. 从一帧检测到框口反馈

```mermaid
flowchart TD
  A[收到 camera1 检测] --> B{收到搜索位舵机指令且等待完成？}
  B -->|否| X[valid=false；不作有效框口判断]
  B -->|是| C{检测在 lost_timeout 内？}
  C -->|否| X
  C -->|是| D{frame_calibrated=true？}
  D -->|否| U[valid=true、frame_known=false、uncalibrated]
  D -->|是| E[过滤低分和无效检测框；归一化]
  E --> F[bbox 以底边中点为锚缩放]
  F --> G[检查缩放后上边两个角]
  G --> H[分别统计稳妥区目标、风险区目标、其他类别]
  H --> I[输出 suitable、separable、forbidden 和状态]
```

没有收到过任何检测消息时，节点不发布反馈。收到一帧“检测列表为空”的消息，则能正常发布“无目标”反馈。这与检测话题断流不同。

节点不发底盘或舵机指令。流程二先用图像伺服接近，停车后才根据框口反馈决定确认、偏移或打散。

## 3. 当前三边矩形怎样表示

图像 1280×720，原点在左上，x 向右、y 向下。归一化坐标 `u=x/1280`、`v=y/720`。

```text
P1 左上 (250,380) ────────────────── P2 右上 (1140,380)
      │                                   │
      │              接受区域             │
      │                                   │
P4 左下 (250,720)                    P3 右下 (1140,720)
                     下方开放
```

| 点 | 参数 | 当前值 |
|---|---|---|
| P1 | `frame_u1 / frame_v1` | 0.1953125 / 0.5277777777777778 |
| P2 | `frame_u2 / frame_v2` | 0.890625 / 0.5277777777777778 |
| P3 | `frame_u3 / frame_v3` | 0.890625 / 1.0 |
| P4 | `frame_u4 / frame_v4` | 0.1953125 / 1.0 |

顺序必须是左上、右上、右下、左下。程序用 P1→P2 定义上边，P1→P4 定义左边，P2→P3 定义右边，没有下边检查。720 表示图像边界位置，不是最后一个像素的索引。

修改矩形时保持以下配对关系，避免无意变成梯形：

- 左边内收：同时增大 `frame_u1`、`frame_u4`。
- 右边内收：同时减小 `frame_u2`、`frame_u3`。
- 上边内收：同时增大 `frame_v1`、`frame_v2`。
- 当前左右边垂直，P3/P4 的 v=1 用来定义侧边延伸，不构成底部限位。

同一数值在横纵轴代表不同像素数：u 增加 0.01 是 12.8 像素，v 增加 0.01 是 7.2 像素。分辨率变化且画面内容只做等比例缩放时归一化几何可复用；裁剪、相机安装或视场变化后须重新核对。

## 4. 并非只看物块中心：实际比较的两个点

假设原始检测框为 `(x1,y1,x2,y2)`，宽 w、高 h、横向中心 cx。`bbox_scale=s`，缩放时固定底边中点：

```text
cx = (x1+x2)/2
缩放后左上角 = (cx - s*w/2, y2 - s*h)
缩放后右上角 = (cx + s*w/2, y2 - s*h)
```

这两点必须同时通过上、左、右三边检查。不检查原始 bbox 四角，也不计算多边形相交面积。

例如原框 `(200,350,400,550)`，`s=0.9`，得到比较点 `(210,370)`、`(390,370)`。相对当前矩形，上边 y=380 没过，左点 x=250 也没过，因此不属于稳妥区。物块中心 `(300,450)` 虽然在矩形内部，仍不能据此说它“在框内”。

当 s 从 1 减小时，两点向内、向下移动，通常更容易进入区域。它用于补偿检测框偏大；过小会让物块实际压框却被接受。s=1 才是不缩放。不要通过缩小 s 掩盖几何边界错误。

当前三边矩形对两点的基础检查是：

```text
两点的 x 都在 [250,1140] 内
两点的 y 都 >= 380
不检查 y 是否越过图像底部
```

这是图像几何近似。物块下缘裁切、检测误差、机构运动轨迹和真实三维干涉均不能单凭该判据确认。

## 5. 稳妥区、风险区和 partial 的准确含义

对每一个目标检测，按顺序只归入一组：

1. 两点通过收缩后的区域 → `inside_target_count` 加 1。
2. 否则，两点通过扩张后的区域 → `partial_target_count` 加 1。
3. 否则，不计入本次框口内目标数量。

对其他类别，只检查扩张区域，通过则 `inside_other_count` 加 1。危险类别也在这些“其他类别”中进一步识别。

矩形使用 `safe_margin=m`、`risk_extra=r` 时，稳妥区和风险区分别为：

```text
稳妥区：u >= 左边+m，u <= 右边-m，v >= 上边+m
风险区：u >= 左边-r，u <= 右边+r，v >= 上边-r
```

这里的 margin 是归一化 u/v 的偏移，既不是米，也不是斜边法向的真实距离。

当前 m=0、r=0.005，稳妥区就是基础矩形；风险区约为左 x=243.6、右 x=1146.4、上 y=376.4。两组检查都作用于缩放后的两个点。

**`partial` 不是“物块与框有任意交叠”。** 一个很大的框即使穿过区域，只要上边两点没有同时通过扩张区检查，也可能完全不计数。其他类别与危险块也使用这个两点规则，不能把它当作所有交叠都能检测到的碰撞保护。

**只有 1 个 partial 目标时也可以 suitable=true。** 代码用 `1 <= inside+partial <= max_in_frame_targets`，不要求必须 inside=1。因此增加 safe_margin 可能只是把 inside 改成 partial，不改变判定结果。若想“只有稳妥区中的目标才能落框”，需要改判定策略。

物资组（`target_class_mask`，默认 5 = class0 普通物资 + class2 核心物资）允许 1~3 个同框；首轮由行为树 `GateSuitable max_targets=1` 与 `required_class=0` 进一步限制为单块绿色。伤员组（`casualty_class_mask=8`）按未缩放 bbox 保守判定是否碰框，当前默认 `casualty_capture_enable=true`，可放行纯伤员框（不超过 `max_casualty_targets`，默认 1，即一次最多 1 个伤员），但与物资同框时两个分支都不满足，仍拒绝。

## 6. 状态、计数与动作怎样对应

令 `I=inside_target_count`、`P=partial_target_count`、`O=inside_other_count`。当前物资框条件：

```text
suitable = (1 <= I + P <= max_in_frame_targets) 且 (O == 0)
```

| 典型计数/情况 | 输出 | 主机当前流程二的后续 |
|---|---|---|
| 1 <= I+P <= max_in_frame_targets、O=0 | `single_ok`（单块）或 `multi_ok`（多块）、suitable=true | 确认窗口通过后落框；上层按首轮/后续轮次限额复核 |
| I+P 超限或含伤员/其他类 | suitable=false | 拒绝落框 |
| I=2,P=0,O=0，间隙足够 | `pair_separated`、separable=true | 有限步偏移，再确认 |
| I=2,P=0,O=0，间隙不足 | `pair_tight` | 进入板端 BumpTarget，不附加资格检查 |
| I=1,P>=1,O=0 | `pair_separated`、separable=true | 此特殊分支不受间隙门槛限制，先尝试偏移 |
| I>2 且未命中前述分支 | `multi` | 进入板端 BumpTarget，不附加资格检查 |
| 其他含 P>0 的组合 | `partial` | 可能进入 BumpTarget 降框撞击 |
| 有其他类别 | suitable=false、separable=false | 单块确认拒绝，但可能进入 BumpTarget 降框撞击 |
| 无框口内目标/其他块 | `no_target`，valid 可为 true | 若图像伺服仍提供可用目标，也可能进入 BumpTarget |

状态名按 `single_ok/multi_ok/casualty_ok → casualty_blocked → pair_separated → other_block → pair_tight → multi → partial → no_target` 的优先顺序选出。伤员或其他类别存在时优先显示 other_block/other 计数，不能只看 state；危险标志与计数应一起读。

`forbidden_blocked=true` 表示被计入风险区的其他块中存在 danger 类。单块落框确认会拒绝它；按本次合并决定，正式树不保留打散资格检查，失败后仍可能进入 BumpTarget 降框撞击。不能据此标志推断整棵树不会运动。

### 6.1 观察反馈时逐项读什么

| 字段 | 正确读法 |
|---|---|
| `valid` | 当前姿态、等待和检测时效允许判定；不代表里面有块，也不代表已经标定 |
| `frame_known` | 启动时读取的 frame_calibrated 标记；程序没有据此自动验证四角几何是否正确 |
| `target_count` | 通过基础过滤的整张画面目标数量；可以大于 inside+partial，不能当成框内数量 |
| `inside_target_count / partial_target_count` | 两组互斥计数；inside+partial 才是当前单块判断使用的总数 |
| `inside_other_count / forbidden_blocked` | 风险区域中的其他类别数量，以及其中是否含危险类别 |
| `keeper_u/v / keeper_class_id` | 建议保留目标的原 bbox 中心与类别；不是 near_align 使用底边锚点时的同一几何量 |
| `other_u/v` | 分离分支选择的另一个目标中心；没有选中时是默认值，不能把 0 当成真实目标点 |
| `confidence` | 有 keeper 时取其检测分数，两块分支取两者较小分数；不是机械套取成功概率 |
| `pair_gap / adjust_vx/vy` | 图像间隙与车体微调单位方向；不是米制间隙或实际速度 |
| `detection_seq` | 本地接收检测消息计数；重复反馈保持序号，异常等早退分支可能为 0 |
| `header.stamp` | 框口反馈发布时刻；不是原始图像拍摄时刻 |

例如 target_count=4、inside=1、partial=0、other=0，说明画面中检测到 4 个目标，但按当前规则只有 1 个计入框口。反过来，valid=false 时即使几个计数都是 0，也不能解释成“已经确认空框”。

## 7. 两块的间隙和微调方向

### 7.1 pair_gap 是怎样算的

对两个目标的原始归一化 bbox，计算中心连线距离，再减去两个 bbox 沿连线方向的投影半尺寸：

```text
pair_gap = 两中心归一化距离 - 第一个框投影半尺寸 - 第二个框投影半尺寸
```

该间隙使用原 bbox 的 w/h，不使用 bbox_scale 缩放后的框。正值表示估计有缝，负值表示投影重叠。它不是两块实物之间的米制距离，u/v 的归一化比例也不同，不能把它直接换算成统一的厘米数。

恰好两块都在稳妥区、没有风险区目标和其他类别时：

```text
separable = pair_gap >= min_gap_ratio × single_w
```

launch 当前 `single_w=0.45`、`min_gap_ratio=0.5`，门槛是 0.225。脚本备用默认 single_w=0.10 与 launch 不同，现场以实际加载值为准。single_w 是固定参考宽度，不会自动从当前物块框宽估计。横向排列时 0.225 约对应 288 像素的归一化横向间隙，仅作量级说明。

“1 个稳妥目标 + 至少 1 个风险目标”走特殊分支，直接 separable=true，不比较该乘积。提高 min_gap_ratio 不能关闭所有偏移动作。

### 7.2 keeper 和 adjust_vx/vy

两块稳妥目标中，选择 bbox 中心更靠近四角平均中心的块作为 keeper；另一块作为 other。1 稳妥+风险目标时，保留稳妥块，选与它 pair_gap 最小的风险块作为 other。

从 other 指向 keeper 的图像方向，经 `k_vx_u/k_vx_v/k_vy_u/k_vy_v` 映射到车体方向，再归一化。输出的 `adjust_vx/vy` 是方向分量，不是 m/s。OffsetCapture 乘 `capture_micro_speed` 才得到速度。

四角平均中心也不是 near_align 的停车目标。改变框口四角可能改变 keeper 选择，但不改变伺服停车锚点。

## 8. 框口节点参数逐项配置

下表值来自当前主机 launch 与新框 YAML。新几何仍需显式选择，执行前读取实际启动参数。节点只在启动时读取参数，`rosparam set` 不会让正在运行的节点重新加载。

### 8.1 几何与使能

| 参数 | 当前值/来源 | 手动配置作用 |
|---|---|---|
| `calibration_file` | 默认空；选择新框 YAML 时显式传入 | launch 入口参数，不是节点私有参数 |
| `frame_calibrated` | 新 YAML 为 true | 允许使用所给几何；不是实物验收通过标志 |
| `frame_u1..frame_v4` | 见第 3 节 | 三条边的位置；坐标越界、交叉、点序错误不能靠其他参数补救 |
| `bbox_scale` | 0.9 | 越小越容易通过；代码限制 0.3～1.0 |
| `safe_margin` | 0.0 | 内收稳妥区；代码限制 0～0.2；单独增大不保证禁止单 partial 落框 |
| `risk_extra` | 0.005 | 外扩风险区；代码限制 0～0.2；会改变邻块计数，也可能把仅一块边缘目标纳入 suitable |
| `inside_margin` | launch 保留 0.015 | **已废弃并被忽略**，启动会警告，改它不影响判定 |

### 8.2 类别、检测质量与数据源

| 参数 | 当前值 | 作用与调整方向 |
|---|---|---|
| `detections_topic` | `/camera1/detections` | 输入 Detection2DArray，应包含画面尺寸和所有类别检测；不是 image_raw |
| `feedback_topic` | `/decision/frame_gate_feedback` | 输出需与 decision 的 frame_gate_topic 一致 |
| `target_class_mask` | 5 | 物资组位掩码：1=class0 绿色普通物资，4=class2 黑色核心物资，默认 5=两类合计 |
| `casualty_class_mask` | 8 | 伤员组位掩码（class3），与物资组分开计数，不能同框 |
| `max_in_frame_targets` | 3 | 物资框内最多目标块数 |
| `max_casualty_targets` | 1 | 伤员框内最多目标块数（一次最多 1 个，预留） |
| `casualty_capture_enable` | true | 是否放行纯伤员框；已启用，伤员一次最多 1 个 |
| `danger_class_mask` | 2 | 默认 class1 为危险；只在非目标类别中检查危险标志 |
| `min_score` | 0.4 | 低于门槛的检测先被丢弃，目标与危险块都受影响；增大可能同时漏掉危险块 |

不要让 target_class_mask 和 danger_class_mask 包含同一类别。当前代码先按目标掩码分组，危险类如果也被当作 target，就不进入 others 的危险检查。这里是使用约束，程序没有自动消除重叠掩码。还需与 near_align 和正式树的目标类别配置一致。

### 8.3 搜索姿态与时序

| 参数 | 当前值 | 作用与调整方向 |
|---|---|---|
| `servo_cmd_topic` | `/decision/cmd_servo` | 监听最近下发的舵机角度，不是实际角度传感器 |
| `servo_id` | 2 | 只接受该舵机编号的指令 |
| `valid_angle_deg` | 110° | 允许框口判定的中心角，必须与拍照姿态一致 |
| `angle_tol_deg` | 4° | 指令角与中心角偏差不超过该值才允许判定；不是机械安全范围 |
| `servo_valid_delay` | 0.2 s | 首次收到角度或角度改变后等待；重复相同角度不重置等待；代码限制 0～2 s |
| `lost_timeout` | 0.7 s | 距本节点最近收到检测消息过久则 valid=false；不是按图像拍摄时间计算 |
| `publish_rate` | 20 Hz | 反馈发布频率；提高不会增加新的相机帧 |

节点在 110° 指令发出之后才启动时，可能没见到那条指令，表现为 servo_unknown。不要把扩大角度容差当作修复；应在节点就绪后，通过已有合法入口重新下发搜索位。135°/145° 指令不应满足 110±4°。

### 8.4 分离判定与方向映射

| 参数 | 当前值 | 作用 |
|---|---|---|
| `single_w` | 0.45 | 固定参考归一化宽度，至少 0.01；越大，两稳妥块分离门槛越高 |
| `min_gap_ratio` | 0.5 | 乘 single_w 构成间隙门槛；越大越不容易走常规两块分离分支 |
| `k_vx_u / k_vx_v` | 0 / -0.75 | 图像 u/v 方向映射到车体前后方向 |
| `k_vy_u / k_vy_v` | -0.5 / 0 | 图像 u/v 方向映射到车体横移方向 |

这里映射结果会归一化，所以四个增益同比放大不会让偏移变快；实际速度由 decision 中的 capture_micro_speed 控制。它们是框口节点自己的参数，不会自动改变 near_align 同名参数。

## 9. decision 中相关参数：帧通过后为何仍不落框

框口节点 suitable=true 只是一帧结果。当前主机正式流程还要满足类别限制和 FrameGateGuard 确认。

| decision.launch 参数 | 当前值 | 实际作用 |
|---|---|---|
| `frame_gate_topic` | `/decision/frame_gate_feedback` | 消费框口反馈 |
| `fine_feedback_timeout` | 0.3 s | 当前树同时用于框口反馈新鲜度；与节点 lost_timeout 不是同一个计时器 |
| `gate_wait_timeout` | 0.5 s | Gate 条件最多等新鲜反馈多久；拿到新鲜但不满足的反馈会直接失败 |
| `gate_guard_window` | 0.5 s | 确认开始后至少观察到这个时间才决定 |
| `gate_guard_min_suitable` | 2 | 至少多少个不同 detection_seq 的合格结果 |
| `gate_guard_timeout` | 3.0 s | 确认总时限；不是每次失败后自动重开完整窗口 |
| `capture_micro_speed` | 0.15 m/s | 偏移速度，不是图像节点方向向量的数值 |
| `capture_micro_step_distance` | 0.05 m | 每步用里程计累计的平面位移长度 |
| `capture_micro_max_steps` | 5 | 最多偏移步数，耗尽后进入后续分支 |
| `capture_micro_settle` | 0.3 s | 每步停止后的等待 |
| `capture_timeout` | 30 s | 该树传给偏移与打散动作的总时限；不是整轮流程二总时限 |

FrameGateGuard 检查 valid、frame_known、suitable、无危险块、`1 <= inside+partial <= max_targets`、other=0，并在指定 required_class 时核对 keeper 类别。首轮 `max_targets=1`，后续轮次取 `capture_max_targets`（默认 3）。detection_seq 必须非零，重复同一个序号不会增加确认次数；当前反馈也必须仍合格。

这是窗口中的合格次数，不是“连续 0.5 s 每帧都合格”的严格连续判据。中途无目标等变化不一定清零累计次数；出现有效的多目标、其他类别或危险压框会直接失败。反馈过期则继续等待，直至新鲜反馈或总超时。到了观察窗口且当前反馈新鲜时，条件不够会失败，并不会必然等满 3 s。

detection_seq 是框口节点每收到一条检测消息就递增的本地序号，重发同一反馈不会增加它；如果上游重复发布同一张图的检测数组，当前实现仍可能视为新的序号，不能据此声称已验证图像内容唯一。

OffsetCapture 在检查阶段验证反馈；进入单步移动后，代码主要靠里程计、步长与总超时约束，框口反馈失效并不保证该步立即中断。静态框口测试不能替代运动中的异常验收。

## 10. 手动配置方式与命令

### 10.1 几何在 YAML，运行策略用 launch 参数

新几何文件：[frame_gate_rect_20261214.yaml](../../../src/rescue_control/config/frame_gate_rect_20261214.yaml)。编辑这个文件中的 9 项几何/使能配置，并保存旧副本用于比较；遵守板端当前配置优先规则，不直接覆盖板端文件。

指定 calibration_file 时，launch 不再发送原来的四角与 frame_calibrated 参数，节点从 YAML 读取。因此这时再同时传 `frame_u1:=...` 不会覆盖 YAML；应修改 YAML 中对应值。文件应包含完整 8 个坐标与 frame_calibrated，缺项会落到脚本备用默认，形成混合几何。

其他参数如 bbox_scale、安全余量、类别、间隙与增益已有显式 launch 参数，应通过它们配置。不要把它们追加进几何 YAML 后就认为一定生效；ROS launch 的显式 param 与 rosparam 加载有优先关系。用下面的 dump 命令核对实际加载值。

伤员已启用：本文件默认 `casualty_capture_enable=true`，decision 的 `target_class_mask` 默认 13（class0+2+3），`/decision/search_target_mask` 会在首轮投放完成后向 near_align 广播 13；首轮仍自动限制为 class0。伤员一次最多 1 个，且不能与物资同框；flow3 使用独立伤员投送参数 `flow3_casualty_stage_distance / flow3_casualty_push_distance / flow3_casualty_sub_area_offset`，当前数值与物资相同，后续可单独修改。

### 10.2 只看框口，逐次改变一个参数

以下入口依赖本轮合并后的 launch；不要在旧入口上直接套用。确保原 frame_gate_node 已停止；只运行感知和框口节点，不使能决策树。

```bash
source devel/setup.bash
roslaunch rescue_control frame_gate.launch \
  calibration_file:="$(rospack find rescue_control)/config/frame_gate_rect_20261214.yaml" \
  bbox_scale:=0.9 safe_margin:=0.0 risk_extra:=0.005
```

例如仅比较“不缩小检测框”的效果，退出该次启动后重启，改为 bbox_scale:=1.0；其余值不变。不要一次同时移动边界、缩 bbox、扩风险区，否则无法定位判定变化的原因。

仅用主机读取启动参数，不运行节点：

```bash
roslaunch --dump-params rescue_control frame_gate.launch \
  calibration_file:="$(rospack find rescue_control)/config/frame_gate_rect_20261214.yaml" \
  bbox_scale:=1.0
```

查看已运行节点的参数与反馈：

```bash
rosparam get /frame_gate_node
rostopic info /decision/frame_gate_feedback
rostopic echo /decision/frame_gate_feedback
rostopic hz /camera1/detections
```

`rosparam get` 看到的是参数服务器值。节点启动后再用 rosparam set 修改，节点内部仍可能保留旧值；改参数后重启并核对启动日志中的 poly、scale、safe_margin、risk_extra。

### 10.3 与视觉伺服一起运行

```bash
roslaunch rescue_control near_align.launch \
  frame_gate_calibration_file:="$(rospack find rescue_control)/config/frame_gate_rect_20261214.yaml"
```

near_align 的启动入口目前只转发 detections_topic 和几何文件给框口节点。这里的 `min_score`、`target_class_mask` 等同名参数用于 near_align 自己，不会自动转发给框口节点。如果要分别调框口其他参数，可分开启动：

```bash
roslaunch rescue_control near_align.launch enable_frame_gate:=false
```

再在另一终端用 10.2 的 frame_gate.launch 配置框口参数。不要同时启动集成框口与独立框口两个实例。

## 11. 静态摆块验证与调参顺序

| 顺序 | 手动摆放 | 需要核对 |
|---|---|---|
| 1 | 无物块 | 新鲜空帧应 valid=true、无目标；断流应 valid=false |
| 2 | 一块明显处于矩形内 | inside=1、partial=0、other=0、single_ok |
| 3 | 一块分别靠近上/左/右边 | 与缩放后的两角位置对照，记录 inside→partial→不计数的转变 |
| 4 | 一块明显在外但中心接近边缘 | 检查是否被 bbox_scale 或 risk_extra 纳入；不能只凭中心判定 |
| 5 | 两块都在区域内，逐步改变间隙 | 记录 pair_gap 与 separable，区分常规和特殊分支 |
| 6 | 一块稳妥、一块风险区 | separable 可能直接为 true，不受 single_w 门槛限制 |
| 7 | 目标旁放危险块，再逐步靠边 | 对照 other、forbidden；包含穿边但两角不满足的情况，记录模型漏计边界 |
| 8 | 切换搜索/套取姿态 | 110° 等待后有效；135°/145° 无效；按真实动作耗时核对延迟 |

先调几何，第二步核对 bbox 是否系统性偏大，再分别调缩放与风险余量，最后调整双块分离门槛。停车中心单独标定。做完静态验证后再按手调文档验证低速偏移、落框和带块动作。

## 12. 现象速查

| 现象 | 优先检查/解释 |
|---|---|
| 我把 inside_margin 调大了，没变化 | 参数已经废弃；当前逻辑使用 safe_margin/risk_extra |
| safe_margin 增大，inside 变 partial 仍可套 | 当前单块条件允许 inside+partial=1；属于现有策略 |
| 收紧 bbox_scale 后更容易通过 | bbox_scale 数值越小，比较点越向内下方收缩，更宽松 |
| 明显有一块横跨边界，却没计数 | 判定不是任意交叠；要看缩放后上边两点是否同时通过 |
| 增大 risk_extra 后更容易单块可套 | 原来在外的唯一目标进入风险区，partial=1 也可 suitable |
| 提高间隙门槛仍然偏移 | 可能进入“1 稳妥+风险目标”的免门槛分支 |
| 已是 110° 但 servo_unknown | 节点没见到舵机指令；这里没有实际角度反馈 |
| min_score 提高后其他块消失 | 门槛同时过滤其他类与危险类，不只过滤目标 |
| YAML 改了 frame_u1 但显示仍旧 | 是否显式传了 calibration_file、路径是否正确、是否重启或有重复发布者 |
| suitable=true 但没落框 | 还可能在图像伺服、确认窗口、类别限制或树外使能检查阶段 |
| 调框口增益却没改变对中速度 | 两个节点参数独立；框口增益主要决定偏移方向，速度另有参数 |

打散分支按负责人确认使用板端 BumpTarget，无资格守卫；其具体参数与超时分支见[手调手册的定向撞击说明](../../rescue/bt_manual_test.md)。

本文记录现有实现，不把图像初标描述成机械验收，也不把配置能够调节的部分与需要修改策略的部分混为一谈。
