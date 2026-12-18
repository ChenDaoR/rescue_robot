# 行为树手调验证手册

> 2026-12-14 当前唯一现行实机操作文档。其他说明文档已归档至 `doc/archive/rescue/`（保留历史内容，不再作为操作依据）。

2 号舵机安全区间为 110°～150°；板端当前初始化/搜索常态 120°、套取/运输/打散 145°、释放前推 135°、推进后抬框 120°。使能后流程零先发初始化指令，等待完成再越障。新框几何与独立姿态测试见归档文档[新框标定与独立测试](../archive/rescue/frame_servo.md)。

> 用途：行为树决策层每实现一个流程，都先在实机上按本文档验证通过，再进入下一阶段。
> 当前覆盖流程零越障出发、流程一质心伺服与到距转向、流程二单摄连续伺服与套取、流程三直接运输与投放。
> 相关代码：`src/rescue_control/bt/`、`src/rescue_control/src/decision_node.cpp`、`src/rescue_control/scripts/near_align_node.py`、`src/rescue_control/scripts/frame_gate_node.py`。

## 当前调试入口

项目负责人已完成单摄链路的实车调试和测试。本轮直接进入行为树适配调试。板端已有 `perception` 启动入口，统一拉起相机、YOLO、近距校准、框口判定和感知定位。使用该入口时复用现有节点。

- **同一摄像头的两条处理路径**：`/camera1/detections` 同时供定位和框口判定。规划开启时近距图像校准接收过滤后的检测。远端以 `/block_perception/blocks_camera` 及里程计为输入，近端以 `/decision/fine_align_feedback` 和 `/decision/frame_gate_feedback` 为输入。
- **规则地图**。新版本先核对[规划层地图与约束](#planning)。
- **流程零**。先[单独验证初始化、越障和末端对准](#flow0)。
- **流程一**。再[验证单摄质心修正、到距转向和恢复](#flow1)，最后[只联跑零和一](#joint01)。
- **流程二**：单独验证单摄目标关联与连续图像伺服、框口异常与拥挤分支，以及落框后的邻块观察。已合并单摄伺服与板端定向撞击（取消远近分支）；2026-12-14 两次全流程实测已运行流程二，新框机械套取效果仍待验证。当前树见 [capture_blocks.xml](../../src/rescue_control/bt/flows/capture_blocks.xml)。
- **流程三**。按[流程三调试指南](#flow3)核对坐标转换、预推区对位、推进补偿、卡住完成及首轮回场。
- **记录**：记录输入话题、状态迁移和机械动作。参数按板卡实车档读取，改动前按 [AGENTS.md](../../AGENTS.md) 核对板端基准。历史节点与旧版说明不作为当前验收依据；实测记录见归档目录 `doc/archive/rescue/test_records/`。

---

<a id="planning"></a>
## 规则地图与规划层（第一版）

> 规划层第一版。当前板端默认关闭规划约束（planning_enabled=false），可通过 launch 参数重新开启。2026-12-18 板卡联调中流程零完成 0.76 m、流程一完成冲刺及自转，流程二出现四次异步视觉反馈误拒绝，随后套取成功进入流程三预推，结束时已调用 perception stop。针对出生点原地纠偏和异步反馈关联的修复已加入主机回归测试，修复版随后实车复测越障 0.78 m（4.40 s），完成首轮及第二轮套取运输。当前板端后续修改版仍待独立验收。第一版主机 9 项隔离 ROS 测试通过。本轮修复主机构建、7 项规则地图测试、3 项运输和目标过滤几何测试以及 9 项隔离 ROS 测试通过。半径、角区边界和制动参数为第一版初值，需按实车外廓、实际障碍布置及制动能力核对。

规划层的几何算法位于 [rescue_planning](../../src/rescue_planning/include/rescue_planning/rule_map.h)，ROS 运动入口位于 [MotionPlanner](../../src/rescue_control/include/rescue_control/decision/motion_planner.h)。当前以独立功能包、决策进程内调用的方式接入，运动任务同时携带期望速度和通行模式。所有原行为树底盘节点都通过该入口下发运动。后续可扩展目标位姿导航、路径规划和搜索覆盖规划。第一版采用固定规则地图与短时轨迹约束，遇到不可通行的路线会限速或停车，交由原行为树重试逻辑处理。搜索后退被规则限制时直接进入原地扫描，避免反复向同一禁行区后退。

```mermaid
flowchart TD
    F[场地编号与里程计] --> M[规则地图]
    R[场地边界 两方安全区 四角障碍区 附加区域] --> M
    O[原始检测与同帧相机定位] --> T[目标过滤]
    M --> T
    T --> N[near_align 与目标评分]
    N --> B[行为树]
    B -->|运动任务与通行模式| P[MotionPlanner]
    M --> P
    P -->|cmd_vel 或 cmd_pose| C[串口桥与下位机]
    P -->|BLOCKED / LIMITED / RUNNING| S[规划状态]
    B -->|cmd_servo| C
```

### 规则地图与坐标

场地系沿用[流程三坐标转换](#flow3)。原点在场地中心，X 东正、Y 北正，所有长度单位为 m。令出生点场地坐标为 S、出发车头场地航向为 θs，初始底盘地图航向为 θ0，参数 `flow3_map_rotation_deg` 为 δ。

```
α = θ0 + δ - θs
p_map = R(α) × (p_field - S)
p_field = S + R(-α) × p_map
```

规划器将当前里程计位置和期望速度转换回场地系检查矩形区域。RViz 地图原点经同一变换发布在里程计地图系，避免安全区旋转后的轴对齐矩形误判。

| 区域 | 规则地图范围 |
|---|---|
| 场地 | X、Y 均为 [-1.50, 1.50] |
| 红安全区 | X [-0.33, 0.33]，Y [1.14, 1.50] |
| 蓝安全区 | X [-0.33, 0.33]，Y [-1.50, -1.14] |
| 四角减速带及出生区 | 两轴绝对值均大于等于 0.73 的四个角区，按现有仿真减速带外缘生成保守包围范围 |
| 触发点等附加固定障碍 | 通过 launch 的 `planning_extra_rectangles` 录入实际场地矩形 |

四角区域初值由仿真中出生点 1.30 m、减速带中心偏移 0.20 + 2×0.11 m、带长 0.30 m 得出内边界 1.30 − 0.42 − 0.15 = 0.73 m。现场位置不同时直接调整角区内边界。

### 运动限制与任务例外

规划器使用包含套取框的圆形保守外廓。运动安全半径等于配置的机器人外接圆半径与额外余量之和。对车体系速度（Twist）按平移与自转曲率预测弧线，对地图系速度（PoseCommand）预测直线。预测距离包含指令前视位移及估计制动距离：

```
预测距离 = |v| × planning_horizon + |v|² / (2 × planning_braking_deceleration)
```

按约 1 cm 间隔检查轨迹与所有区域的距离。若原速度不可行，缩小速度与角速度直到轨迹满足约束，无法执行时输出零速度。若当前已处在膨胀区内，允许沿距离单调增加的方向脱离，四角区只能朝场地内部脱离。圆形轮廓也用于原地自转检查。

| 任务模式 | 对应行为 | 区域许可 |
|---|---|---|
| Normal | 搜索、视觉接近、打散、预定位、回场 | 两方安全区、所有角区和附加障碍全部限制 |
| Departure | 流程零 DriveStraightYawHold | 仅允许跨越自身出生角区，其他区域继续限制。自身出生区内停车纠偏时允许原地转正，初始边界膨胀带不阻止该动作。此动作结束后自动使用 Normal |
| Push | 流程三实际固定距离推送 | 本方安全区豁免，固定距离、横向补偿、停滞完成的现有逻辑仍有效 |
| Retreat | 流程三小陀螺退出 | 本方安全区豁免，平移速度必须朝安全区外侧，其他禁行区仍生效 |

通行许可随每条运动任务传入。停止、失败、遥控接管或退出动作结束均不持有豁免状态。流程三从推送前对位进入 Push，退出时切换 Retreat，完成退出后回场或搜索立即使用 Normal。规划层拒绝推送时返回失败，避免把规划停车算作机械停滞完成。

### 物块过滤

普通物资、核心物资、伤员候选统一检查两个安全区、四角区域、附加障碍与场地边界。安全区外的目标禁选余量可独立于机器人半径调整。原始 YOLO 检测与 `blocks_camera` 按图像时间戳匹配，再按类别、检测框像素行及方位角关联。定位帧接收时记录底盘位姿，沿用相机安装外参换算物块位置。没有匹配到定位的救援目标暂不参与选择。

- `/planning/target_detections` 发布允许近距校准节点选取的检测框，近距节点连接规划发布者后自动使用该输入，独立运行时直接使用原始检测。
- `WorldModel::fineAlign()` 使用反馈携带的原始图像时间戳检查该帧已经发布的合法候选。下一帧的检测框合并或消失不会误拒绝上一帧合法反馈。短时缺失关联时停车等待，连续丢失才返回搜索。
- 质心冲刺、地图候选评分和视觉跟踪中的定位候选也经过规则地图过滤。
- 框口判定与流程三框内类别检查继续读取原始检测，危险目标保留在近距输入中，确保安全区过滤不隐藏机构附近的危险物块。
- 旧的本方安全区 AABB 筛选仅在关闭规划功能时使用。

### 参数和调试

所有新增参数均在 [decision.launch](../../src/rescue_control/launch/decision.launch) 配置。

| 参数 | 主机默认值 | 调参作用 |
|---|---:|---|
| `planning_enabled` | false | 默认关闭规则地图与过滤；true 可重新开启受限规划用于比较或回归 |
| `planning_robot_radius` | 0.23 m | 以里程计参考点为中心到机器人最远地面投影点的距离，包括落框状态 |
| `planning_margin` | 0.03 m | 底盘额外安全余量 |
| `planning_target_margin` | 0.05 m | 物块目标禁选区边界外扩量 |
| `planning_corner_inner` | 0.73 m | 四个角区朝中心的边界绝对坐标，数值越小限制面积越大 |
| `planning_horizon` | 0.40 s | 短时预测时间 |
| `planning_braking_deceleration` | 1.0 m/s² | 估计制动减速度，数值越小越早减速 |
| `planning_resolution` | 0.02 m | RViz 栅格分辨率，几何判定使用连续坐标 |
| `planning_frame` | camera_init | 地图发布坐标帧，必须与实际 odom_aligned 的 header.frame_id 一致 |
| `planning_extra_rectangles` | [] | 每四个数字定义一个附加矩形 [xmin, xmax, ymin, ymax] |

添加两个实测触发点区域时使用扁平数组，下面数值仅为配置写法示例。

```bash
roslaunch rescue_control decision.launch \
  planning_extra_rectangles:="[-0.8,-0.7,0.2,0.3,0.7,0.8,-0.3,-0.2]"
```

主机编译和不连接硬件的测试：

```bash
catkin build rescue_control --no-status
source devel/setup.bash
catkin build rescue_planning --no-status --catkin-make-args run_tests_rescue_planning_gtest_test_rule_map
catkin build rescue_control --no-deps --no-status --catkin-make-args run_tests_rescue_control_gtest_test_transport_alignment
python3 src/rescue_control/test/test_transport_alignment_ros.py
```

实车启动步骤与之前一致。决策启动后，可在 RViz 中选择 Fixed Frame `camera_init`，添加 Map 显示 `/planning/rule_map`。地图值 100 表示固定禁行区域，80 表示车体膨胀区域，0 表示普通可通行区域。该地图显示普通任务限制，越障与推送例外在执行时应用。

```bash
rostopic echo -n 1 /planning/status
rostopic echo -n 1 /planning/rule_map/info
rostopic echo /planning/target_detections
rostopic echo /decision/cmd_vel
rostopic echo /decision/cmd_pose
```

联调时建议把规划状态与原始感知一起录包，便于区分真实卡住和规划主动停车。

```bash
rosbag record -o /tmp/planning /rosout /vehicle/field_status /vehicle/state \
  /block_perception/odom_aligned /block_perception/blocks_camera /camera1/detections \
  /planning/rule_map /planning/status /planning/target_detections \
  /decision/fine_align_feedback /decision/cmd_vel /decision/cmd_pose /decision/cmd_servo
```

| 现象 | 排查方向 |
|---|---|
| 地图整体旋转或平移错误 | 先核对 FIELD_STATUS、初始 odom、雷达安装角和 `flow3_map_rotation_deg` |
| 机器人离障碍还有距离就减速 | 查看 `[planning]` 日志中的受限区域名、场地坐标、要求速度和 scale，核对半径、余量、前视及制动参数 |
| 安全区内物块仍参与搜索 | 对照原始检测、同帧定位和 `/planning/target_detections`，检查近距节点版本和话题连接 |
| 视觉目标消失 | 检查相机定位是否连续、原始与定位时间戳是否一致、像素位置和外参是否正确 |
| 流程三推送被限制 | 核对模式是否 Push、本方颜色、目标半区及其他障碍/场地边界；规划停车会导致本轮失败 |
| 长时间停在禁行区边界 | 第一版没有路径绕行，行为树只能通过现有重试、后退和搜索寻找可行方向 |

后续扩展入口为 `RuleMap::clearance()`、`RuleMap::targetAllowed()` 和 `RuleMap::constrain()`。可以新增动态障碍地图、覆盖搜索及目标位姿到路径的规划器，继续复用现有任务模式和控制出口。

---

## 流程零和流程一共用的调试准备

**2026-12-14 板端工作区核对版。** 以下描述当前代码行为。单摄链路已由负责人测试，新框下的越障、到距位置和打散效果仍待实车验收。参数表列板端 launch 默认值，现场覆盖值另记。先读 [流程零](#flow0)，再读 [流程一](#flow1)，最后做 [两段联调](#joint01)。

| 本轮要验证 | 入口 | 成功后 | 可能发生的动作 |
|---|---|---|---|
| 仅检查框 | [独立舵机树](../archive/rescue/frame_servo.md) | 回常态 | 只动舵机 |
| 越障 | [departure.xml](../../src/rescue_control/bt/flows/departure.xml) | 保持 120° | 直行、纠偏、原地对准 |
| 巡航与转向 | [charge_center.xml](../../src/rescue_control/bt/flows/charge_center.xml) | 回 120° | 预降框 145°、单摄质心修正航向直行、到距原地自转 360°、恢复搜索角 |
| 验证交接 | 本文临时两段树 | 回 120° 后结束 | 先零后一，不套取 |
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
| 1 | `LogMessage` 输出 `[flow0] cross obstacle departure`。[ServoSet](../../src/rescue_control/src/bt_nodes/servo_set.cpp) 的 `init_frame` 给 2 号发 120°，等待 1.0 s | 每次尝试先抬框，等待后才发前进指令。上电至使能前由固件决定姿态 |
| 2 | [DriveStraightYawHold](../../src/rescue_control/src/bt_nodes/departure.cpp) 获得新鲜里程计后记录 x₀、y₀、yaw₀，开始运动计时；默认 `departure_reverse=true` 时倒车出发 | `start: yaw0 ... reverse=1` 对照车尾方向，第一帧后退 |
| 3 | 直行（倒车）时按起始航向修正。偏差超过 15° 时先发零速，再停 0.15 s | `yaw disturbance` 后应停止运动 |
| 4 | 原地转至误差绝对值 ≤ 3°，零速停 0.15 s 后继续运动 | `rotate in place → rotation done → resume straight`，起点不变。小偏差时跳过这一步 |
| 5 | 位移 ≥ 0.70 m 进入最终对准。倒车模式会原地转 180° 面向场内，进入 ±3° 连续 0.15 s 才成功。出界会重新计稳定时间 | `distance reached → aligned → departure done`；倒车完成后的车头朝向应回到正常场内方向 |
| 6 | `LogMessage` 输出 `[flow0] departure finished` | 独立树至此完成，联跑才进入预降框 |

**纠偏怎么算。** 航向误差为 yaw₀ 减当前 yaw，折回 ±π；倒车出发时末端对准目标航向为 yaw₀ + π，因此离场后会自动转回正常场内方向。用相邻新里程计的航向变化除以接收间隔估算角速度，再以 0.30 的新值权重低通。角速度命令为 `kp × 误差 − kd × 滤波角速度`，按当前模式限幅。直行时只有误差 ≤ 3° **且**角速度绝对值 < 0.02 rad/s 才直接置零。大偏差原地转正的退出看死区，末端对准看独立的出口容差。总超时从获得起点起算，包含纠偏和末端对准。倒车出发意味着 SLAM 起步时车头已相对场地反 180°，决策层场地换算会同步补上 180°，避免流程三和规则地图方向反置。

### 0.2 单独运行

先按共用准备检查。若只想确认 120° 位置和等待，可单独加载抬框树。它使用 `lift_angle_deg`，初始化使用 `init_angle_deg`，两者当前同为 120°。退出后再启动越障树。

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
| `servo_id` / `init_angle_deg` / `lift_settle` | 2 / 120° / 1.0 s | 先查举框和过坎净空，实测动作未完成再增加等待 |
| `departure_speed` / `departure_distance` | 0.50 m/s / 0.70 m | 先量到最后一轮落地的距离，再调速度。检查打滑导致的里程偏差 |
| `departure_reverse` | true | 倒车出发；到达 `departure_distance` 后原地转 180° 面向场内，再交给流程一 |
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

- [ ] 平地验证先 120° 后移动，无视觉输入也可完成本段。
- [ ] 实际过坎无刮碰，记录峰值偏航、停车转正次数、全轮落地位置和末端误差。
- [ ] 独立树完成后无重复起步、无 145°。联跑时确认停稳后才降框。

<a id="flow1"></a>

## 1. 流程一 · 单摄质心伺服、到距转向

负责人确认的新方案为 **预降框 → 单摄质心修正航向并前进 → 里程计到距停车 → 原地自转一圈（默认 360°）→ 恢复搜索姿态 → 下一阶段**。流程一不再读取近端校准反馈，不横移、不判断图像到达、不追加前冲。

![流程一的判断顺序](images/flow1_priority.svg)

### 1.1 节点与执行顺序

| 顺序 | 行为节点 | 实际行为与日志 |
|---|---|---|
| 1 | LogMessage | 输出 `[flow1] charge toward center` |
| 2 | ServoSet:precharge_frame | 按 `scatter_mid_angle_deg` 发 145°，等待 `scatter_mid_settle` 0.2 s |
| 3 | VisionServoCharge 等待里程计 | 新鲜里程计到来后记录起点位置和起始 yaw。最多等约 5 s，超时停车失败 |
| 4 | 质心视觉伺服 | 单摄 `blocks_camera` 质心修正角速度，保持巡航速度，vy 恒为 0。日志 `target acquired` 和 `progress` |
| 5 | 到距 | 起点到当前位置的平面直线位移达到目标，先发零速，日志 `distance reached` |
| 6 | 首次撞击后自转 | 默认原地顺时针转 360°，逐帧累加里程计 yaw 增量，同时扫描绿色物资。若选到候选，转满后面向该候选再恢复搜索角。日志 `scatter spin` 与 `scatter spin done`。设 `impact_turn_west:=true` 可选择旧的场地固定朝向 |
| 7 | 恢复搜索角 | 停车，发 120°，等 0.2 s。日志 `scatter spin done`、`scatter spin finished` |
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

### 1.3 距离与转向判据

| 项目 | 判据与边界 |
|---|---|
| 联跑距离 | `max(0, charge_distance − departure_distance)`，板端默认 2.00 − 0.70 = 1.30 m |
| 独立距离 | 单独加载流程一直接用 charge_distance，默认 2.00 m。从坎后复现联跑需显式设 1.30 m |
| 位移含义 | 从本段起点到当前位置的平面直线距离，不是累计轨迹长度。只扣配置中的越障距离，不补偿打滑 |
| 正常到达 | 唯一条件是位移达标。物块进入画面、ready、target_in_frame 均不能提前触发或延长行程 |
| 巡航超时 | 距离 / max(速度, 0.05) × 1.5 + 6 s。默认联跑约 8.79 s，独跑约 10.29 s |
| 旋转 | 默认 `impact_turn_west=false`，顺时针累计 360°，容差 2°。角速度由 `scatter_turn_wz` 控制，超时由 `scatter_turn_timeout` 控制。启用场地固定朝向时才使用出生点、初始 yaw 和场地地图旋转 |
| 恢复 | 120° 等 0.2 s，无舵机角反馈，实际到位由现场观察。spin_yaw_deg 仍输出 999 占位 |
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
| impact_turn_west / impact_yaw_world_deg | false / 180° | 默认自转一圈。设为 true 时用场地目标航向，180° 为西 |
| impact_turn_gain / impact_turn_tol_deg | 2.0 / 3° | 航向闭环比例增益与到位容差；实车先低速核对方向与超调 |
| scatter_turn_deg / scatter_turn_dir | 360° / −1 | 仅在 `impact_turn_west=false` 时使用的相对自转；方向 +1 逆时针，−1 顺时针 |
| scatter_turn_wz / scatter_turn_timeout | 1.2 rad/s / 10 s | 相对自转速度和超时，也供固定朝向分支限速 |
| scatter_rest_angle_deg / scatter_rest_settle | 120° / 0.2 s | 转完恢复搜索，观察停止及机构稳定时间 |

### 1.6 常见问题

| 现象 | 先查 | 处理 |
|---|---|---|
| 没目标还前进 | yaw hold 日志、目标距离带及数据年龄 | 当前保留丢目标保向，空场记录方向是否稳定 |
| 车头修正相反 | left_m、补偿后方位、实际角速度符号 | 静态左右摆块，再检查坐标转换与底盘方向 |
| 物块很近但还在走 | progress 位移和起点 | 图像不判到达。调整实际巡航距离前确认单跑与联跑参数 |
| 改触发区或追加前冲没效果 | 实际树文件 | 已移除这些分支，使用 charge_distance 和 impact_turn_* / scatter_turn_* |
| 到距后只转一小段 | `impact_turn_west`、`scatter_turn_deg` 和累计转角 | 核对默认 `false` / 360°。同时查看 `scatter spin done` 或超时日志 |
| 到距后仍平移 | decision/cmd_vel 发布者、日志 | 此阶段 vx、vy 必须为 0，核查旧进程和底盘执行 |
| 自转一直转不完 | 累计角符号、里程计中断、车轮打滑 | 先对照实际运动，再调整角速度或超时 |
| 又从头冲行 | retry 前第一条错误 | 接管，检查里程计及超时，重新摆车后重启 |

### 1.7 独立验收清单

主机隔离 ROS 回环已验证质心左右转向、近端信号无效、无目标保向、到距后仅旋转、跨 ±π 累计一圈、145 → 120 恢复及一次完成。另验证了里程计中断、自转超时和切回遥控停车。测试使用模拟输入，以下实车项目仍为未验证。


- [ ] 未到距时，即使近端反馈 target_in_frame=true，也不提前自转、追加前冲或横移。
- [ ] 左右偏置物块能产生对应方向的质心修正。无目标时保向，所有阶段 vy=0。
- [ ] 到达设定位移后先零速，再原地旋转。实测实际停车位置和距离误差。
- [ ] 转角按累计 yaw 判断，跨 ±π 正常；vx、vy 始终为 0。
- [ ] 舵机仅按 145 → 120 执行，转完等待后独立树成功结束，不进入套取。
- [ ] 里程计中断、中途接管、自转超时能停车，异常重试行为符合预期。
- [ ] 完成单跑后按下一节只联跑零和一，观察交接和实际打散效果。

<a id="joint01"></a>

### 1.8 只联跑流程零和一

**越障后停在场地中心。** 使用独立测试树 [flow01_center_test.xml](../../src/rescue_control/bt/flow01_center_test.xml)。保留流程零的抬框、航向控制和越障末端对准。测试版流程一按出生点和初始航向把场地中心换算到里程计地图，平移到中心附近并发零速结束。框保持初始化角，流程一无需视觉输入，也没有打散转向。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/flow01_center_test.xml"
```

中心段使用 `center_test_speed`（默认上限 0.25 m/s）、`center_test_pos_tol`（0.05 m）和 `center_test_timeout`（12 s）。定位应在实际出生点初始化，`FIELD_STATUS.spawn_id` 应与摆位一致。若地图轴有已知偏差，沿用 `flow3_map_rotation_deg`，坐标换算见[流程三坐标说明](#flow3-route)。观察 `departure finished`、`center_map` 与 `center parking complete`。位置误差进入容差后停车，成功只执行一次。测试树保留在线、接管、急停与场地守卫。越障或到中心失败时先按日志排查，树内不会自动重试。

**联跑正式的视觉巡航与打散。** 以下临时树保留流程一原有的降框、视觉巡航和转向。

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

- [ ] 日志中 `charge_remaining=1.30 m`，流程零从 120° 起步。核对 `departure finished` 先于 `precharge_frame`。
- [ ] 末轮平稳落地后才发 145°。记录实际降框位置、冲中心方向与到距位置。
- [ ] 转完回 120°，看到 `[flow1] charge finished`，底盘静止，未进入套取。
- [ ] 未覆盖的质心修正、丢目标保向或异常分支单独标记。不要用一次联跑代替独立验收。

板端开局扫描使用 `spin_scan_class_mask=1` 和 `spin_scan_min_conf=0.5`，自转时保留最分散的绿色候选，整圈完成后若选到候选再面向它。可查看 `scatter spin done` 中候选坐标及后续面向日志。

### 1.9 反馈与复测记录

| 日期 / 轮次 | 树与临时覆盖参数 | 现场摆放 | 关键量 | 结果 / 下一次只改哪一项 |
|---|---|---|---|---|
| 待测 | 流程零 | 起点、减速带 | 实际距离、最大偏航、纠偏次数、出口误差 | |
| 待测 | 流程一 | 物块位置、框遮挡 | 质心偏角、到距位置、累计角 | |
| 待测 | 两段联跑 | 同一起点 | 降框位置、最终朝向、打散分布、日志文件 | |

每次反馈附上异常前后日志、运行参数和预期动作。下一轮先按负责人选定的行为修改代码，复核同一组场景，再更新流程图、参数与验收结果。

---


## 2. 流程二 · 单摄锁定、连续视觉伺服与套取

**2026-12-14 合并版：单摄连续伺服 + 板端 BumpTarget，未实车验收。** 已按负责人选择取消远近分支。单摄感知链路之前的实测结果不等于本次行为逻辑验收通过。

![流程二状态与异常分支](images/flow2_capture.svg)

### 2.1 输入、目标和成功含义

框口算法与配置的完整说明见归档文档[新框框内判定与手动配置](../archive/rescue/frame_gate_manual.md)，包括 inside/partial 的准确含义、单块可套规则、双块间隙、危险块过滤与各参数加载方式。当前新框采用三边矩形初标 [frame_gate_rect_20261214.yaml](../../src/rescue_control/config/frame_gate_rect_20261214.yaml)：图像 1280×720，左 x=250、右 x=1140、上 y=380、下边开放；归一化四角 P1(0.1953125, 0.5277778)、P2(0.890625, 0.5277778)、P3(0.890625, 1.0)、P4(0.1953125, 1.0)。通过 `frame_gate.launch calibration_file:=...` 或 `near_align.launch frame_gate_calibration_file:=...` 显式加载，尚未实测套取。判定比较缩放后 bbox 的上边两点，当前 `bbox_scale=1.0`、`safe_margin=0`、`risk_extra=0.005`（风险区外扩已收紧，前方更远的邻块不再因余量被算作同框而误进打散）；`suitable` 允许 `inside+partial == 1` 且 `other == 0`，因此单个 `partial` 目标也可落框；后续轮次 `max_in_frame_targets=3`。危险/其他/伤员按未缩放 bbox 九点保守触碰计数；class3 伤员单独成组、默认最多 1 个，物资与伤员同框会被拒绝；`inside_margin` 已废弃并被忽略。

`camera1/detections` 同时供图像伺服节点和框口节点使用。`SearchForTarget` 和 `FineAlign:visual_capture` 共用 `/decision/fine_align_feedback`；正式流程二不再调用 `ApproachBlock`，不再使用地图锚点或 `approach_standoff` 切换控制方式。流程一继续使用 `blocks_camera` 计算整堆质心。

流程二跟踪一个物块。`near_align_node.py` 首次按图像锚点距目标区域中心的距离选块；后续优先关联上一帧位置附近的同类目标，避免每帧改追画面中另一块。关联是图像距离启发式，没有物块唯一 ID；同类目标交叉或严重遮挡时仍可能误关联，需要实车观察。

新增 `full_frame_search=true` 允许全图候选，原 `near_min_v` 数值保留；只有设为 false 时才使用下部区域筛选。首轮正式任务只允许 class 0；之后按 `target_class_mask`、`required_capture_class` 和图像节点的类别掩码工作，各层需一致。搜索命中输出 `target_source=camera`，`target_class` 为真实反馈类别。保留的 `target_x/y/range` 输出为 0 占位，不代表目标就在地图原点。

流程成功代表视觉确认后发出了落框指令并等待结束。当前没有夹持或舵机位置传感器，不能据此证明物块已实际套住。

### 2.2 按节点理解执行过程

| 节点 | 行为与完成条件 | 异常或失败 |
|---|---|---|
| `flow2_hold` | 每轮先发搜索位参数，当前 120°，等待 `capture_hold_settle` | 角度超安全区间拒绝执行 |
| `SearchForTarget` | 先停车观察稳定图像目标；有目标后按 `search_lock_extra_turn_deg`（默认 10°）额外朝目标中心方向转一点，再进入 `FineAlign`；无目标则固定后退、停稳、分步旋转扫描 | 后退阶段 1.0 s 内位移不足 0.01 m 判为停滞失败；扫满一圈、总超时或运动中里程计失效，本轮失败；外层重新开始 |
| `FineAlign:visual_capture` | 使用同一图像节点持续输出的 vx/vy/wz，决策层再限幅；`centered` 或 `ready` 成立且满足类别与置信度后停车等待 | 反馈过期立即停车失败；目标无效时停车，连续 1.5 s 后失败；有前进/后退建议但 `|err_v|` 在 `stall_window` 内改善不足 `stall_min_progress` 时先停车 `stall_pause` 让目标稳定，再次卡住且目标在框内、`|err_u|<=stall_lateral_tol` 时交给框口判定，否则失败；规划层完全阻断时按 `blocked_backoff_*` 安全后退、记录临时跳过点后失败重搜，避免原地无限重试；总时限 `fine_timeout` |
| `GateSuitable` → `FrameGateGuard` | 新鲜且已标定的框口反馈满足可套条件（`capture_max_targets` 内且 other=0），再按不同原始检测序号经确认窗口复核；首轮 `capture_max_targets=1` 且只认 class0，后续轮次默认最多 3 块绿+黑物资 | 确认失败后尝试后续分支，不直接落框 |
| `GateSeparable` → `OffsetCapture` → `FrameGateGuard` | 两块有间隙（物资双块，或两个伤员同框且无其他块）时按反馈方向最多微调 `capture_micro_max_steps` 次，每步停稳再判断 | 偏移耗尽或失败后直接进入 BumpTarget |
| `BumpTarget` | 定向撞击打散：后退、图像转向对准、145° 落框、直行推出、抬框后后退直到框取范围内没有物块；发现目标后的第一次撞击，或抬框后仍显示有物块（没打散）时忽略框口，按 `bump_clear_fixed_backoff` 固定后退 | 不加打散资格检查；框口异常或危险压框也可能进入此节点；无可用图像时对准超时仍撞；退开/撞后退出/清框后退阶段 1.0 s 内位移不足 0.01 m 也判停滞失败；框口反馈不可用且达到后退上限仍未清空则失败；连续 `bump_max_attempts`（首轮 2 次，后续轮次默认 3 次）次撞击仍未进入可套状态时放弃当前目标，记录临时跳过点后回搜索找下一个；确认套取成功时清空计数与跳过点 |
| `enclose` | 仅在框口确认通过后发套取位参数，当前 145°，等待 `enclose_settle` | 超安全范围拒绝下发 |
| `PostEncloseTurn` | 沿用现有邻块避让微转；无邻块或信息不足则跳过 | 不提供实际套取成功验证 |

搜索的初始观察可以跳过后退。开始后退后仍走完配置距离，再停车观察；旋转扫描期间若图像目标稳定出现，可以提前结束扫描。安全区矩形附近且车头朝向安全区（±60°）时，按 `near_zone_suppress_margin` 抑制搜索命中，避免重新取走交接区物块；原地扫描转过该角度后恢复搜索命中，否则流程三交付后会一直看不到其他物块。仍依赖车的位置与朝向而非目标地图坐标，边缘场景需实测。

定向撞击按新实现执行：首次先退 0.12 m（0.15 m/s），停稳后用 near_align 的 err_u 转向对准，落框 145° 等待 1.0 s，前进“退开回程 + 有效推进距离”（默认 0.12 + 0.20 = 0.32 m，0.35 m/s）。撞完先后退 `bump_exit_backoff`（默认 0.03 m）避免带块，抬框回 120° 等待 `bump_rest_settle`，再以 `bump_clear_backoff_speed` 继续后退：发现目标后的第一次撞击，或之后抬框仍检测到框内有物块（确认没打散）时，不再继续用框口判定，改按固定距离 `bump_clear_fixed_backoff`（默认 0.08 m）后退后结束；其余情况若 `/decision/frame_gate_feedback` 已显示框取范围内没有物块（`inside_target_count + partial_target_count + inside_other_count == 0` 连续成立 `bump_clear_dwell`）则按原逻辑结束，框口反馈不可用仍按后退上限 `bump_clear_backoff_max` 失败。节点结束仍由 ForceFailure 触发本轮重试，下轮 flow2_hold 恢复 120°。该判定依赖 frame_gate 在 120° 的新鲜有效反馈，不识别物块唯一身份，也不证明已实际套住；ScatterAction 保留代码，正式流程二不调用。

伤员已启用：frame_gate 把 class3 单独作为伤员组按未缩放 bbox 保守计数，默认 `casualty_capture_enable=true`；decision 的 `target_class_mask` 默认为 13（class0+2+3），首轮仍自动只发 class0，首轮投放并回场后切换为 13；与物资同框时仍会被拒绝。`max_casualty_targets` 当前为 1（伤员一次最多 1 个）。flow3 使用独立伤员投送参数 `flow3_casualty_stage_distance / flow3_casualty_push_distance / flow3_casualty_sub_area_offset`，当前数值与物资相同，后续可单独修改。

本次按负责人决定移除打散资格检查，不能再假设“框口反馈无效、未标定或危险压框就一定不降框、不撞击”。单块确认仍拒绝危险压框，但失败后可以落入 BumpTarget。节点只要求首次有可用 fine_align 反馈与里程计；对准阶段反馈不可用达到 1.5 s 后仍降框撞击。反馈持续可用但误差未收敛时，该局部超时分支不会执行，仍受节点 35 s 总超时约束。这是保留的板端行为，没有在本次合并中修正。

外层 `RetryUnlessHardFail hard_fail=false` 无限重试，失败不会终止整场任务。重试会重新执行搜索位与后退，缺失感知时可能反复后退；调试必须记录重试次数并由负责人接管。板卡执行动作只由负责人手动启动。

**板端最新搜索。** 发现目标后继续连续扫描 `search_eval_extra_deg=30°` 并评价候选，再面向选中目标。默认相机水平视场角 `search_eval_hfov_deg=86.25°`，面向误差容差 `search_face_tol_deg=2°`，`search_lock_extra_turn_deg=0°`。日志看 `evaluation scan done`、`facing target done`。未得到候选时继续扫描。

### 2.3 连续伺服怎样计算

图像锚点默认用 bbox 中心；`use_bottom_center=true` 可改用底边中心。归一化误差为 `e_u=u-u_center`、`e_v=v-v_center`。同一套映射覆盖搜索后到居中的整个接近过程：

```text
vx = clamp(k_vx_u × e_u + k_vx_v × e_v, ±vx_max)
vy = clamp(k_vy_u × e_u + k_vy_v × e_v, ±vy_max)
wz = 0（当前图像节点不产生转向建议）
```

当前板端映射基准 `k_vx_v=-0.75`、`k_vy_u=-0.5`，其余两项为 0。物块在目标区域上方时通常产生前进建议，在右侧时通常产生向右平移建议。必须先低速验证符号；不能用增大限幅补偿方向错误。

图像节点与决策节点各有限幅，实际速度受较小一层约束。低置信度、非有限速度与无效目标均不下发运动建议。图像目标暂时丢失先停车并保留关联，超过 `lost_timeout` 才允许重新选块；没有可关联目标时清空居中累计时间，恢复后重新计时。控制器依靠平移完成对中，侧向目标是否可达取决于底盘与相机覆盖，当前没有绕障规划。

多类别同时可见时，`near_align` 的优先级为：**黑色核心 class2 最后框**；前方其他非核心可框目标中**距离更近者优先**，不再为了远处高类别分目标舍近求远；同距离按伤员 class3 > 普通物资 class0 > 黑色核心 class2，再按离目标区域中心距离选择。跟踪过程中若前方出现距离至少小 `closer_switch_margin_m`（默认 0.10 m）的可框目标，立即切换；黑色核心只要还存在其他非核心候选就保持最低优先级，只有前方仅剩黑色核心时才选择。只考虑相机前方视野内的候选。类别分参数与距离权重仍保留用于日志及缺少测距时的回退。

如果当前搜索只选到黑色核心（class2）且标志位尚未置 1，`SearchForTarget` 会先原地旋转 **180°** 检查反方向视野：若旋转中或停稳后发现非黑色核心的可框目标，立即停下并转向该目标去框别的；若转满 180° 仍没有其他可框目标，则把标志位置 **1**（日志 `black core 180 check finished ... flag=1`），之后本进程不再重复该 180° 判断，恢复扫描并允许正常选择/框取黑色核心。

落框后内容检查连续失败达到 `enclose_max_attempts`（默认 3 次）时，记录当前车头前方约 0.45 m 的临时跳过点并重置计数，触发换目标；内容检查通过时清零该计数。

连续撞击次数与放弃点由 `bump_max_attempts` 控制（首轮覆盖为 2 次，后续轮次默认 3 次）；放弃后在车头前方约 0.45 m 记录临时跳过点，`SearchForTarget` 在车头朝向该点 ±45° 且距离 1.5 m 内抑制近端目标，从而转向寻找其他物块；完整 360° 扫描无目标时清空跳过点，确认套取成功也会清空。

### 2.4 启动与常用观察命令

以下实机命令均由负责人执行。使用前核对两端合并版本，部署与编译不等于实车验收。先复用现有 perception 入口；同一反馈话题只启动一个发布者。确认其采用本次新增的全图参数。已有旧版本节点不能直接视为完成适配。

分开调试时，在没有重复节点的前提下启动图像伺服与框口节点：

```bash
source devel/setup.bash
roslaunch rescue_control near_align.launch full_frame_search:=true
```

只跑流程二：

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/capture_blocks_test.xml" \
  fine_vx_max:=0.05 fine_vy_max:=0.05 post_enclose_enable:=false
```

此入口成功后不再启动下一轮；轮内仍会失败重试。直接加载 `bt/flows/capture_blocks.xml` 则成功后会再次执行，不用于单轮验收。此入口会运动、打散和落框；不启动流程零、一、三。正式树前置的使能与树外看门狗仍生效，复用共用准备中的在线、控制源和急停要求。不要为调试绕过这些条件。

观察数据与输出：

```bash
rostopic info /decision/fine_align_feedback
rostopic hz /camera1/detections
rostopic echo /decision/fine_align_feedback
rostopic echo /decision/frame_gate_feedback
rostopic echo /decision/cmd_vel
rostopic echo /decision/cmd_servo
```

记录一轮：

```bash
rosbag record -O flow2_manual.bag /camera1/detections \
  /decision/fine_align_feedback /decision/frame_gate_feedback \
  /block_perception/odom_aligned /decision/cmd_vel /decision/cmd_servo \
  /vehicle/state /vehicle/online /rosout
```

### 2.5 独立调试顺序

1. **框与反馈**。保持搜索位 120°，按归档文档[新框标定](../archive/rescue/frame_servo.md)核对新框四角。原 launch 中的 `frame_calibrated=true` 与坐标来自旧基准；新框三边矩形图像初标需显式选择配置，尚未实测套取。先观察无块、单块、两块、危险块与相机断流的反馈，不使能行为树。
2. **仅搜索**。用下面的搜索树，先将 `backoff_max_distance=0`，摆放目标观察是否输出 `source=camera`、类别正确；遮挡目标观察扫描，随后再低速验证后退与一圈扫描。此树不落框、不打散，但会驱动车轮。
3. **仅伺服**。使用新增伺服树，不含搜索、打散和落框。从远处、左右偏置和近处分别测试，观察同一目标是否持续被关联。遮挡、空帧、低置信反馈和里程计中断都应停车。居中后结束。
4. **框口分支**。全流程低速测试单块、多块可分离、多块拥挤、危险块压框、标定未知、反馈中断。按已确认策略，异常也可能进入定向撞击并发 145°；应区分 BumpTarget 的降框与单块确认后的 enclose 指令，不能只看角度判断套取成功。
5. **落框与交接**。先关闭 `post_enclose_enable` 验证套取，再独立验证邻块微转，最后恢复与流程一、三联跑。未实测前不提高速度。

```bash
# 只搜索，不降框；要提前手动保持 120°
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/search_test.xml" \
  backoff_max_distance:=0 backoff_speed:=0.05 search_turn_wz:=0.3

# 只做连续图像伺服，成功后不套取
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/visual_capture_test.xml" \
  fine_vx_max:=0.05 fine_vy_max:=0.05
```

旧 `capture_search_test.xml` 测试的是 `AdaptiveCaptureSearch`，当前正式流程不再调用它，不能用它替代本节的验收。

### 2.6 参数与调参建议

| 目的 | 参数与位置 | 调整顺序 |
|---|---|---|
| 全图发现目标 | `near_align.launch: full_frame_search` | 新增默认 true；false 恢复旧 `near_min_v` 区域筛选 |
| 选目标类别与置信 | 图像 `target_class_mask/min_score`；decision `target_class_mask/required_capture_class/near_search_min_conf` | 两端类别一致，再提高置信门槛，避免搜索找到目标后伺服拒绝 |
| 图像连续关联 | `assoc_gate/lost_timeout` | 从低速开始，门限覆盖正常帧间运动；过大容易换块，过小易丢锁 |
| 目标区域与停稳 | `u_center/v_center/u_tol/v_tol/ready_dwell` | 先标定目标真实位置，再收紧容差；容差不是框口几何 |
| 搜索运动 | `backoff_max_distance/backoff_speed/search_turn_*` | 先零退距验证发现，再小距离、低速验证后退；扫描步长要有视野重叠 |
| 接近速度 | 图像 `k_* / vx_max / vy_max`；decision `fine_*_max` | 验证正负号，再低速对中，最后逐步提高速度 |
| 接近时限 | `fine_timeout/fine_feedback_timeout/fine_wait_timeout` | 全程都计入 fine_timeout；按远处到框口耗时留余量；不要拉长新鲜度掩盖断流 |
| 多块微调 | `capture_micro_*` | 小步验证方向与邻块变化，再增加步数 |
| 打散与落框 | `scatter_* / enclose_angle_deg / enclose_settle` | 保留新框角度与等待；实物动作完成后再进入下一步 |
| 每轮转运前/推框前摆头 | `chassis_swing_*` / `chassis_swing_normal_*` | 左摆→右摆→回正；首轮默认左右各 60°、2.0 rad/s，后续轮次默认左右各 30°、1.5 rad/s，可分别调整 |

`approach_*`、`lock_*`、目标距离带和孤立度参数不再控制正式流程二的接近或选块；旧 launch 入口保留兼容。`target_corridor_deg` 仍用于推导或限制搜索扫描步长。`max_attempts` 不限制当前正式子树的无限重试。

### 2.6.1 定向撞击参数与独立调试

以下保留板卡 decision.launch 值，首次搜索无目标后退距离为 backoff_max_distance=0.2 m。

| 参数 | 值 | 作用 |
|---|---|---|
| `bump_backoff_distance / bump_backoff_speed` | 0.12 m / 0.15 m/s | 首次撞击前退开并形成回程 |
| `bump_align_tol / bump_align_timeout` | 0.05 / 1.5 s | err_u 对准容差及反馈不可用时的局部时限 |
| `bump_servo_settle` | 1.0 s | 145° 降框等待 |
| `bump_distance / bump_speed` | 0.20 m / 0.35 m/s | 单次撞击的有效推进距离（不含退开回程）与速度 |
| `bump_exit_backoff` | 0.03 m | 撞后抬框前后退，避免带块 |
| `bump_rest_settle` | 0.40 s | 抬回 120° 后等待框口反馈 |
| `bump_clear_backoff_speed / bump_clear_backoff_max / bump_clear_dwell` | 0.20 m/s / 0.08 m / 0.15 s | 清框后退速度、上限与框取范围连续为空判定时间 |
| `bump_clear_fixed_backoff` | 0.08 m | 发现目标后的第一次撞击，或抬框后仍显示有物块（没打散）时，不再查询框口，按该固定距离后退 |
| `bump_timeout` | 35.0 s | 撞击与清框总超时 |

BumpTarget 的其他端口使用节点默认：feedback_timeout=0.3 s、wait_timeout=1 s、min_confidence=0.3、align_gain=2、align_max_wz=0.6 rad/s、exit_backoff_speed=0.15 m/s。它们没有自动跟随 fine_* 或 capture_timeout 修改。节点根据 err_v 变化超过 0.15 暂时拒绝关联，后退后重新取参考。撞后清框判定读取完整框口反馈计数（目标/其他/伤员都在框口内时都阻止清空），没有实际块身份校验；发现目标后的第一次撞击，或抬框后反馈显示框内仍有物块（没打散）时，忽略后续框口反馈，按 `bump_clear_fixed_backoff` 固定后退。

新增独立树先发 120°，跑一次 BumpTarget（单次撞击后抬框；框口清空则按 dwell 结束，仍检测到物块则按固定距离 `bump_clear_fixed_backoff` 后退，停在 120°），成功后恢复 120°。失败时节点可能停在后退上限或对准异常处，不保证执行末尾恢复节点。以下命令会驱动底盘并降框，须由负责人按指定顺序手动验证：

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/bump_target_test.xml"
```

### 2.7 常见问题与验收记录

| 现象 | 优先检查 |
|---|---|
| 远处有块却持续扫描 | 图像节点是否更新、`full_frame_search` 是否 true、类别掩码、置信度、安全区抑制日志 |
| 搜索命中后不走 | `visual_capture` 的有效性与类别、里程计、两层限幅；不要再调 approach_speed |
| 前进方向相反或横移相反 | 单独低速验证图像映射符号、串口坐标转换与相机安装；保留协议轴约定 |
| 车追着另一块走 | 关联门限过大、同类交叉、检测跳动；保存原图和检测记录，不能靠调 ready 容差解决 |
| 快到框口仍无法成功 | 检查 centered 的区域标定、框口真实四角、反馈是否有效；两者是不同判据 |
| 停车后重新后退 | 看首次失败原因；当前无限重试会从搜索阶段重新开始 |
| 框口反馈异常仍进入撞击 | 本次移除打散资格检查，属于已确认策略；核对 BumpTarget 阶段日志，不把降框误认为套取成功 |
| 落框了却没套住 | 检查新框标定、速度惯性、等待时间与真实几何；软件成功没有夹持传感器佐证 |

记录每次起始位置、目标摆放、覆盖参数、关联对象、最大速度、失败原因、重试次数以及是否真实套住。依次验收“搜索发现、连续接近、丢失停车、框口分支、舵机动作、邻块避让”，由负责人决定下一节点调试顺序。

### 2.8 本轮主机验证记录

2026-12-14，`catkin build rescue_control -j 3 --no-status` 通过，无警告。主机单元测试 5 项通过，覆盖全图候选、原 ROI 兼容、同类位置关联、跨类拒绝与丢锁恢复、非有限置信度过滤。复测命令：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 -m unittest discover -s src/rescue_control/test -v
```

**合并前历史验证，不能作为本次撞击策略的验收结果。** 此前在主机隔离 ROS master 上注入模拟里程计和反馈，7 种场景通过：单块仅落框一次、框口无效不落框不打散、危险块压框不打散、视觉反馈过期停车、非有限速度不下发、重复原始检测帧不通过多帧确认、明确拥挤进入打散分支。测试日志本机保存在 `/tmp/rescue-flow2-check/`，临时文件不作为长期归档。

**本次合并验证**：主机构建无警告，5 项单元测试通过；7 种流程二模拟反馈场景通过，按新策略核对框口异常、危险压框及单块确认失败可进入 BumpTarget；另 5 种独立撞击场景通过，覆盖正常撞击并恢复 120°、对准反馈不可用超时仍撞、反馈持续可用但未对准时不触发局部超时、撞击中里程计过期停车、遥控接管中止。日志位于本机 `/tmp/rescue-merge-check/`。没有把旧的“不打散”测试结论沿用到新策略。

**2026-12-14 框取范围清空后退改造验证**：`catkin build rescue_control --no-deps` 通过无警告。在板端隔离 ROS master 上注入合成里程计、fine_align 与框口反馈，驱动独立 BumpTarget 树，13 项检查通过：后退到框取范围清空即成功、一直有物块时退到上限失败、抬框时已无物块直接结束、无框口反馈时退到上限失败；各场景均为单次撞击并核对前进里程 = 退开回程 + 有效推进距离。测试临时文件已清理。未进行实车验证，清框后退距离与上限待现场按实物确认。

**2026-12-14 全流程实测后修复验证**：跳过区由 ±20° 放宽到 ±45°；`SearchForTarget` 后退阶段新增 1.0 s / 0.01 m 停滞检测；`BumpTarget` 退开、撞后退出、清框后退阶段新增同类停滞检测；框口节点为两个伤员同框且无其他块增加可分离偏移分支。主机 `catkin build rescue_control` 无警告，14 项 Python 测试通过；板端 `catkin build rescue_control --no-status` 通过（28.2 s 无警告）。尚未进行新一轮实车验证。

这些是软件逻辑验证，没有接板卡驱动设备。多块偏移的实际效果、邻块避让、新框四角、套取可靠性与流程三联调均未实车验证。


## 3. 现象诊断与调参指南

流程零见 0.4，流程一见 1.6，流程二见 2.7，流程三见[现场排查与验收](#flow3-debug)。优先定位首次异常日志和当时输入，再调整对应参数。

| 层次 | 观察内容 | 处理顺序 |
|---|---|---|
| 输入 | 话题发布者、频率、时间戳、类别、valid | 确认单一发布者与新鲜数据 |
| 决策 | `[SearchForTarget:search]`、`[FineAlign:visual_capture]`、Gate 和 BumpTarget 日志 | 区分等待、失效、正常分支与重试 |
| 输出 | `/decision/cmd_vel`、`/decision/cmd_servo` | 对照反馈建议、限幅、动作阶段 |
| 实物 | 车体方向、框位置、物块是否套住 | 由负责人实测并记录，不以日志代替 |

参数修改后重启所属节点。每次只调整一个方向或一组耦合参数，保存覆盖命令与 rosbag。流程一到流程二的交接姿态为搜索位 120°，流程二每次重试仍会主动恢复该姿态。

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
| `odom_topic` | `/block_perception/odom_aligned` | 里程计话题。地图位置与车体相对检测是不同坐标语义，按既有安装偏角转换；留空则流程一、流程二都会因无里程计失败 |
| `odom_timeout` | `0.5` s | 里程计最大允许中断时长。流程二搜索运动失效时停车，首次等待上限 search_wait_timeout；FineAlign 无新鲜里程计立即停车失败 |
| `blocks_topic` | `/block_perception/blocks_camera` | 流程一物块定位话题（相机系相对量）。留空则流程一改用航向保持；当前流程二不消费此话题 |
| `blocks_timeout` | `0.4` s | 流程一定位检测新鲜度；超时改用航向保持。流程二使用自己的 fine_feedback_timeout |

### 4.3 流程一 · 巡航与打散

详见 [1.6 板端参数与调参建议](#params1) 和 [1.3 距离与转向判据](#flow1)。备用补打散仅用于独立调试，参数与姿态表见归档文档[新框标定与独立测试](../archive/rescue/frame_servo.md)。

### 4.4 流程二搜索

`backoff_max_distance` 是未发现稳定图像目标时的固定后退距离；初始发现目标可跳过。`backoff_segment_settle` 为运动后的停稳时间，`backoff_view_window` 为每个朝向观察窗口。`search_turn_step_deg/wz/dir/timeout` 控制分步扫描，`search_scan_timeout` 控制搜索总时限。稳定命中以 `near_confirm_dwell` 和 `near_search_min_conf` 判断，旧距离带和检测命中次数不再参与全图选块。

### 4.5 流程二目标关联

图像节点用 `target_class_mask/min_score/full_frame_search/assoc_gate/lost_timeout` 控制候选和关联。decision 的 `target_class_mask` 与 `required_capture_class` 再约束搜索命中类别；decision 通过锁存话题 `/decision/search_target_mask` 动态告诉 near_align 当前目标掩码：首轮未完成第一次投放前只发 1（绿色普通物资），之后发 decision 的 `target_class_mask`（默认 13 = 绿+黑物资+伤员）。各处类别配置须一致。`target_x/y` 已是兼容占位，不能当作目标定位结果。

### 4.6 旧粗靠近参数

正式流程二已移除 `ApproachBlock` 和远近分支。`approach_* / lock_* / isolation_radius / target_range_*` 保留在旧节点与 launch 兼容入口中，对当前接近路径无效。不要通过这些参数调节连续视觉伺服。

### 4.7 流程二连续图像伺服

`fine_timeout` 覆盖从搜索命中到居中的整个接近过程。`fine_feedback_timeout` 是反馈新鲜度，`fine_wait_timeout` 是首帧等待上限。`fine_vx_max/vy_max/wz_max` 是决策层限幅；`fine_min_confidence` 同时约束执行速度与完成确认。`fine_stop_settle` 是成功前停车等待。目标无效时立即零速，持续 1.5 s 则失败。`fine_stall_window/fine_stall_min_progress` 检测物块被车头顶着走导致的 `err_v` 不收敛：达到窗口先零速停车 `fine_stall_pause` 让目标稳定；累计 `fine_stall_max_pauses + 1` 次仍不收敛时，若反馈 `target_in_frame` 且 `|err_u|<=fine_stall_lateral_tol`，停稳后直接交给后续 `GateSuitable/FrameGateGuard` 判定，否则本轮失败重试。规划层完全阻断速度时（典型为贴近 `blue_safe_zone` / `corner_3` 安全边界），按 `fine_blocked_backoff_distance`（默认 0.12 m）、`fine_blocked_backoff_speed`（默认 0.15 m/s）沿当前视觉伺服反方向退离，最多 `fine_blocked_backoff_timeout`（默认 2 s）；退离后记录临时跳过点并返回失败，由外层重新搜索下一个目标，而不是原地每 tick 立即失败循环。细节与独立命令见 2.3～2.6。

### 4.8 机构动作

角度、等待时间与手动验收命令见归档文档[新框标定与独立测试](../archive/rescue/frame_servo.md)，独立姿态测试树为 `bt/frame_servo_test.xml`。2 号舵机当前板端姿态：初始化/抬框/搜索常态 120°、打散/套取/运输 145°、释放与前推 135°、推进后抬框 120°；安全区间 110°～150°，越界指令拒绝下发。舵机无角度反馈，节点按设定时间等待。流程二在框口确认后从搜索位直接落到套取位。

### 4.9 失败重试

当前套取流程由 `RetryUnlessHardFail` 控制重试，每轮从 120° 常态重新开始。

### 4.10 单摄图像伺服节点（`near_align.launch`）

下表为当前 launch 基准；节点源码的备用默认值可能不同，以实际启动参数为准。统一入口若设置覆盖值，应先读取实际值。

| 参数 | launch 基准 | 作用 |
|---|---|---|
| `detections_topic / feedback_topic` | `/camera1/detections` / `/decision/fine_align_feedback` | 单摄原始检测与统一图像伺服反馈 |
| `full_frame_search / near_min_v` | true / 0.52 | 全图候选；只有关闭全图时才用 near_min_v 截取下部区域 |
| `enclose_max_attempts` | 3 次 | 落框后内容检查连续失败达到上限时记录当前目标跳过点并换目标；内容检查通过时清零 |
| `target_class_mask / forbid_class_mask / min_score` | 13 / 2 / 0.4 | 目标(绿+黑物资+伤员)、禁止(danger)类别和质量门槛；首轮由 decision 广播临时切回 1 |
| `u_center / v_center` | 0.5 / 0.77 | 归一化目标区域中心，必须按新框实际套取位置复核 |
| `u_tol / v_tol / ready_dwell` | 0.2 / 0.04 / 0.3 s | 区域半宽、半高和连续稳定时间 |
| `require_single / use_bottom_center` | true / false | ready 要求单块；锚点默认 bbox 中心 |
| `search_mask_topic` | `/decision/search_target_mask` | decision 动态下发的目标类别掩码，首轮 1，之后取 decision `target_class_mask` |
| `k_vx_u / k_vx_v` | 0 / -0.75 | 前进方向映射；目标偏上 e_v<0 时前进 |
| `k_vy_u / k_vy_v` | -0.5 / 0 | 横移映射；目标偏右 e_u>0 时向右 vy<0 |
| `vx_max / vy_max / wz_max` | 0.5 / 0.5 / 0.3 | 图像节点限幅，决策层仍会二次限幅；当前 wz=0 |
| `deadband_u / deadband_v` | 0.01 / 0.01 | 图像误差死区 |
| `assoc_gate / lost_timeout` | 0.25 / 0.7 s | 同类位置关联门限、解除丢失关联与检测断流时限 |
| `publish_rate` | 20 Hz | 发布周期应明显小于 decision 的反馈超时 |

centered 只要求锚点进入中心邻域并保持；ready 还要求该区域中没有危险块，并按 require_single 检查单块。这些条件不代替框口多边形检查。target_in_frame 与 trigger_* 供兼容和观察，当前流程一不读取。

全图候选参数会影响同一图像节点的全部消费者；正式流程三使用里程计做场地对位和计距。近距视觉和框口判定供流程二使用。

### 4.11 上游链路（串口桥，仅列与流程行为相关的）

**思路**：决策层每个 tick 只发一次指令，真正保证下位机持续收到的是串口桥的定时重发；
超时补零速也是桥在做。这一组不在 `decision.launch` 里，完整表见 `src/rescue_control/README.md`
的串口桥小节，这里只列会直接影响流程表现的两项。

| 参数 | 默认 | 解析 |
|---|---|---|
| `vel_rate` | `50.0` Hz | `cmd_vel` 重发频率。重发间隔越小，丢一帧的影响越小 |
| `cmd_vel_timeout` | `0.2` s | 超过该时长没收到新 `cmd_vel` 就补发零速并停发。动作节点异常退出时车靠这一项停下，是最后一道机械安全 |

### 4.12 参数之间的联动关系

- 图像增益与两层速度限幅共同决定实际接近速度，先核对符号，再调速度。
- `assoc_gate` 必须覆盖正常帧间运动，同时保持小于容易混淆的邻块间隔。
- `ready_dwell`、图像新鲜度、伺服停稳与框口确认窗口共同影响套取延迟；图像区域和框口四角要分别标定。
- `fine_timeout` 要覆盖最远起点到框口的实际耗时；反馈新鲜度独立设置，不能为了允许慢速接近而放宽断流检测。
- 每轮重试重新恢复搜索位并可能后退，配置退距和搜索超时时同时观察累计位移。
- 流程一的 charge_distance 与 departure_distance 共同决定联跑巡航上限，scatter_turn_* 决定到距后的旋转。

### 4.13 流程零 · 越障出发

见 [0.3 板端参数与调试顺序](#params0)。变更越障距离后按 [1.1 距离预算](#flow1) 重算联跑巡航上限。

<a id="flow3"></a>

## 5. 流程三 · 运输、坐标换算与手调

本节参数以本次同步采用的板卡 launch 为准。实车运行时以 `/decision_node` 参数为准。正式树的流程三收到物块类别后直接运输，按类别规划半区，先原地对准入口，再平移到预推区，前推期间同步补偿横向偏移。最新逻辑的实车表现待验证。

### 5.1 动作顺序

```mermaid
flowchart LR
    A["流程二落框并交接类别"] --> V["检查框内类别"]
    V --> B["145° 低速预推离开块堆"]
    B --> C["规划预推区对位点"]
    C --> D["原地转向入口"]
    D --> E["平移到对位点"]
    E --> F["停车、采样单块偏移，切 135°"]
    F --> G["同步前推与横移，到距或卡住结束"]
    G --> H["抬框至 120°，自转并向外退出"]
    H --> I{"首轮"}
    I -->|是| J["回到中心附近并转向"]
    J --> K["流程二搜索"]
    I -->|否| K
```

| 阶段 | 实际逻辑 | 看哪条日志 |
|---|---|---|
| 转运前内容检查 | 板端正式树在 145° 套取后，通过近端图像验证框中类别及数量。检查通过才开始预推，不通过交给流程二重试 | `content check`、`content check passed` 或失败原因 |
| 从块堆预推 | 保持套取姿态，沿当前车头以 0.08 m/s 前行 0.12 m；预推完成后、开启转运前仅当前方目标物外 0.3 m 内还有别的物块时才原地左右摆头（首轮 60°、后续轮次 30°，左摆→右摆→回正），否则跳过摆头；该选择性摆头之后不再重复判断；再停车发 145° 等 0.5 s 开启转运 | `pre-push from map`、`pre-pushing`、`pre-push done`、`pre-transport swing`、`skip ... chassis swing` |
| 规划和原地转向 | 由场地信息、类别和启动姿态算出对位点。按入口航向原地转动，平移为零，角误差进入 3° 后切换为平移 | `route frame`、`staging plan`、`staging start`、`rotate toward entry`、`entry yaw reached` |
| 平移并释放 | 保持角速度指令为零，平移到名义预推区对位点。停车 0.3 s 后，**不论近旁有无其他物块都执行推送前摆头**：左摆（首轮 60°、后续轮次 30°）→ 沿安全区入口方向平移 0.13 m（不是机体正前方，速度沿用 `flow3_pre_push_speed`，计入总前推距离）→ 右摆 → 回正并多过冲 15° → 回到中心；随后取一次单块偏移、切 135° 等 0.5 s | `translate staging point`、`staging point reached`、`pre-push swing`、`pre-push swing advance`、`skip ... chassis swing`、`push offset`、`frame -> 135.0 deg` |
| 前推与横移 | 切角后记录实际车体位置，保持入口航向，向前推进的同时按进度完成横移补偿。纵向总推进距离仍为 0.50 m（左摆前移 0.13 m 后，固定直推剩余 0.37 m）或里程计窗口判定卡住时停车，抬框、退出 | `push start`、`pushing`、`push stalled`、`push done` |
| 退出与回场 | 停 0.2 s，抬框至 120° 等 0.5 s，沿入口反向边退边转，向外净位移到 0.45 m 后停车 0.2 s。首轮继续平移到场地中心本方一侧 0.35 m，再转向场内并停稳。首轮完成回场后，搜索掩码才从绿色物资切到后续类别 | `push finished; lift frame`、`handoff spin start`、`handoff spin done`、`back near center` |

退出阶段通过 `/decision/cmd_pose` 同时下发地图平移速度和自转角速度。平移方向固定为入口朝向的反方向，自转时车头改变，车体仍沿同一方向离开安全区。只把里程计位移在向外方向上的投影计入退距。观察 `handoff spinning` 的 `outward` 和 `cmd_pose=(vx_w,vy_w,yaw,wz)`，到距后一条零速 `cmd_vel` 切回普通控制。

“预推”指从块堆挪开的一小段。“预推区对位点”指安全区门口外准备释放和直推的位置。直推纵向从对位点预推摆头左摆到位的**实际坐标**起计量，并包含左摆后沿安全区入口方向前进的 `flow3_pre_push_swing_advance`（默认 0.13 m），因此后续固定直推剩余为 `push_distance - 0.13 m = 0.37 m`，最终仍停在 0.50 m 位置；横向补偿仍按切 135° 等待后的单块偏移计算。单块定位可用于推送补偿，缺失时仍能按名义路线推进。阶段超时、里程计过期会零速并返回失败，正式树仍按其原有策略重试该轮。检查首次异常时，及时接管并记录当时日志。

<a id="flow3-route"></a>

**板端新增的内容检查。** 正式树复用 `post_enclose_*` 覆盖参数，默认观察 0.5 s、等待 1 s、至少 2 帧，置信度下限 0.5。首轮限一个绿色物资，后续允许 1–3 个纯物资或一个纯伤员，危险物、混合框或超限返回失败。独立对位入口使用 `content_check_enable=false`，可直接测路线。

### 5.2 坐标换算 · 先找场地目标，再算地图目标，最后发车体速度

**三套坐标对应三个不同的问题。** 米为位置单位，角度逆时针为正。日志中的角度以度显示，代码做三角运算时用弧度。

| 坐标系 | 原点和轴 | 用在哪里 |
|---|---|---|
| 场地系 `world` | 场地中心是原点。+X 东、+Y 北 | 比赛图纸、出生点、红蓝安全区、物资与伤员半区 |
| 里程计地图系 `map` | 按出生位初始化定位，原点应对应出生点。地图轴随定位初始化确定，正常 +x 约等于上电车头方向 | `odom_aligned` 的当前 `x/y`、`stage_map` 目标、入口朝向、位移计距 |
| 底盘车体系 `chassis` | 原点在车上，+x 是当前车头，+y 是当前车左。车一转，轴跟着转 | `/decision/cmd_vel` 中 `linear.x`、`linear.y` 和 `angular.z` |

#### ① 在场地图纸上找目标

入口中点为 `(0,+1.14)`（红、北）或 `(0,-1.14)`（蓝、南）。入口方向 `n` 从场内指向本方安全区。面向入口时，0（物资）和 2（核心）在左侧，3（伤员）在右侧。类别 1（危险品）不运输。板端横向距离均为 0.19 m，预推区在入口外 0.50 m。下面的手算保留 0.40 m 作为示例。

| 区域 | 朝区内方向 | 物资/核心的预推区点 | 伤员的预推区点 |
|---|---|---|---|
| 红 `safe_zone=1` | 北，+Y，+90° | `(-0.19,+0.74)`，面朝北的左手是西 | `(+0.19,+0.74)` |
| 蓝 `safe_zone=2` | 南，−Y，−90° | `(+0.19,-0.74)`，面朝南的左手是东 | `(-0.19,-0.74)` |

手算时从入口中点沿 `−n` 退 `stage_distance`，再横移到对应半区。规划参考终点是在该点沿 `n` 前进 `push_distance`。例如红方物资从 `(-0.19,0.74)` 向北推 0.50 m，名义车体终点为 `(-0.19,1.24)`，深入入口线 0.10 m。横向参数取绝对值，换类别才会换半区。物资和伤员的纵向、横向和推距分别配置。

#### ② 把场地坐标变成里程计导航目标

出生点由 `FIELD_STATUS.spawn_id` 选择。表中的角度表示该出生点在图纸上朝场内的名义方向。

| 出生点 | 场地位置 (m) | 名义初始车头 `yaw_spawn` |
|---|---|---|
| 1 西北 | `(-1.30,+1.30)` | −45° |
| 2 东北 | `(+1.30,+1.30)` | −135° |
| 3 西南 | `(-1.30,-1.30)` | +45° |
| 4 东南 | `(+1.30,-1.30)` | +135° |

先从目标坐标减去出生点，得到“从出生点指到目标”的场地向量。然后把这个向量换成里程计地图的方向。决策第一次收到里程计时记录 `initial_odom_yaw`。这个 yaw 是雷达/IMU 的方向，给它加固定安装偏角 `chassis_yaw_offset_deg`（决策默认 +45.5°），才得到起始车头在地图中的方向 `initial_chassis_yaw`。行驶时用**当前**里程计 yaw 加同一个安装偏角，得到实时车头方向。

```text
initial_chassis_yaw = wrap(initial_odom_yaw + chassis_yaw_offset)
α = initial_chassis_yaw + flow3_map_rotation_deg - yaw_spawn
Δx = x_world - x_spawn
Δy = y_world - y_spawn

x_map   = cos(α) × Δx - sin(α) × Δy
y_map   = sin(α) × Δx + cos(α) × Δy
yaw_map = wrap(yaw_world + α)
```

`α` 是日志中的 `world_to_map`。正的 `flow3_map_rotation_deg` 会绕地图原点逆时针转动目标点与目标朝向，流程一启用场地固定朝向时也引用它。它适用于整体方向偏差。若地图原点偏离出生点，需要先核对定位启动位置和首次 yaw，旋转参数无法校正平移。

**手算例子。** 西北出生点 1、红方物资，若 `initial_odom_yaw=-45.5°`、安装偏角 `+45.5°`、额外地图旋转为 0°，则初始车头地图 yaw 为 0°，`α=+45°`。红物资对位点 `(-0.19,+0.74)` 减出生点后得 `(1.11,-0.56)`。逆时针旋转 45°，得到 `stage_map=(1.181,0.389,+135°)`。同一出生点若改蓝方物资，则 `stage_map=(2.496,-0.389,-45°)`。可直接和 `staging plan` 对照。转到地图 yaw +135° 时，车头在实际场地上朝北。换算实现见 [field_layout.cpp](../../src/rescue_control/src/decision/field_layout.cpp)。

#### ③ 把地图误差换成车体速度

每次平移控制取 `地图误差 = stage_map.xy − 当前里程计.xy`，再以当前底盘朝向 `ψ` 的反方向旋转这个向量。

```text
e_forward =  cos(ψ) × e_map_x + sin(ψ) × e_map_y
e_left    = -sin(ψ) × e_map_x + cos(ψ) × e_map_y
speed     = min(transport_pos_gain × hypot(e_map_x,e_map_y), transport_speed)
vx, vy    = speed × (e_forward,e_left) / hypot(e_map_x,e_map_y)
wz        = 0
```

例如当前车头在地图里朝 +90°，目标在地图 +x 方向 0.20 m。换算到车上就是前向约 0、左向 −0.20 m，底盘应向右平移。若现场看到车往左走，先比对 `err_chassis`、`cmd_chassis` 和固件执行方向。平移开始前，先按 `wrap(入口目标 yaw − 当前底盘 yaw)` 原地转向。这里的 `wrap` 把角差折回 ±180°，避免跨 180° 时绕远路。

<a id="flow3-debug"></a>

### 5.3 从预定位到预推区怎么读日志

到达名义预推点且框仍在运输位时，从 `/block_perception/blocks_camera` 取一次单块位置，换算出车体左向偏移 `b`。横移以入口方向的左侧为正，目标为 `−b × flow3_push_lateral_scale`。物块偏左 7 cm、系数 0.5 时，车体在推进期间逐步向右移 3.5 cm。纵向走了一半时，对应一半横移目标。横向速度沿用 `flow3_transport_speed` 作为上限。多块、无合规候选、外参缺失或消息过期时继续前推，横移目标为零。

默认每 **1.0 s** 按里程计接收时间检查一次车体平面位移，窗口内位移小于 **0.01 m** 视为卡住。日志 `push done` 中的 `reason=stalled` 表示流程把这次卡住按推进完成处理，继续抬框和退出。`reason=distance` 表示纵向到距。里程计断流仍会停车失败。实物是否入区以现场为准。

按下表的顺序对照。平移中的数据约每 0.3 s 一条。

| 日志 | 核对点 |
|---|---|
| `route frame` | `spawn_world` 是否符合出生位，`initial_odom_yaw + chassis_offset` 是否得到 `initial_chassis_yaw`，`world_to_map` 是否符合 5.2 手算 |
| `staging plan` | 先核对 `area/side`、`stage_world`。场地值正确再核对 `stage_map`。矩形 `zone_map` 用于流程二搜索抑制 |
| `staging start` | 起始 `current_map` 应与预推后的里程计一致。核对当前 `odom_yaw` 与 `chassis_yaw`，以及启动参数里的位置、角度容差 |
| `rotate toward entry` → `entry yaw reached` | 先检查车头角误差收敛。达标后才开始平移。 |
| `translate staging point` | 看 `goal_map-current_map=err_map`、`dist` 是否变小，再看 `err_chassis` 和 `cmd_chassis` 的符号。速度非零但位移不变时，检查框是否撑住底盘、控制源和里程计 |
| `staging point reached` → `push offset` → `push start` | 到点停稳后采样，再切释放角。对照 `block_left`、`scale`、`target_left`，核对横移方向和距离 |
| `pushing` → `push done` | 查看纵向进度、实际横移和计划横移，再用 `reason=distance/stalled` 区分结束原因 |

调试先用空框做独立对位，确认红蓝同类别在图纸上镜像。独立树会运动和切 135°，结束在推进前。定位和串口桥按[启动准备](#启动前核对)运行，开始前确认地图原点和首次 yaw 对应出生位。以下实车命令由负责人执行。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/transport_alignment_test.xml" \
  flow3_test_target_class:=0
```

换伤员时令 `flow3_test_target_class:=3`。验证推进及交接时使用正式树，先准备单摄感知链路，再保存参数和录包。切换入口前按现场规程停车并退出旧决策。

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/main.xml"
```

```bash
rosparam dump /tmp/flow3-decision.yaml /decision_node
rosbag record -o /tmp/flow3 /rosout /vehicle/field_status /vehicle/state \
  /vehicle/online /vehicle/event /vehicle/ack /block_perception/odom_aligned \
  /block_perception/blocks_camera /decision/cmd_vel /decision/cmd_pose \
  /decision/cmd_servo /decision/frame_gate_feedback
```

记录视频与首次异常时间。结束按全流程约定调用 `perception stop` 并确认节点和录包结束。复盘分别记录场地目标、地图目标、实际推送起终点和地面物块落点。用 `push done` 的 `reason` 区分到距和卡住完成，物块是否入区由现场位置确认。

### 5.4 调参入口

流程三参数统一在 [decision.launch](../../src/rescue_control/launch/decision.launch)。复测时可用 `参数:=值` 临时覆盖，修改后重启决策节点。

| 参数 | 板端基准和用途 |
|---|---|
| `flow3_stage_distance`、`flow3_push_distance`、`flow3_sub_area_offset` | 板端物资/核心 0.50、0.50、0.19 m。若只想把对位点向外移并维持名义终点，推距同步增加同样长度 |
| `flow3_casualty_stage_distance`、`flow3_casualty_push_distance`、`flow3_casualty_sub_area_offset` | 伤员独立配置，板端同为 0.50、0.50、0.19 m |
| `flow3_map_rotation_deg`、`flow3_zone_margin` | 地图附加旋转 0°，规划层共用该旋转。旧搜索用安全区矩形外扩 0.10 m 仅在关闭规划时有效，外扩值不影响对位点 |
| `flow3_transport_speed`、`flow3_transport_pos_gain`、`flow3_transport_yaw_gain`、`flow3_transport_max_wz` | 平移上限 0.30 m/s、位置增益 1.5 /s、航向增益 2.0 /s、角速度上限 0.8 rad/s |
| `flow3_pos_tol`、`flow3_yaw_tol_deg`、`flow3_align_timeout`、`flow3_pose_settle` | 0.03 m、3°、转向和平移各 12 s、到点后停车 0.30 s |
| `flow3_pre_push_distance`、`flow3_pre_push_speed`、`flow3_push_speed`、`flow3_push_timeout` | 预推 0.11 m、0.08 m/s，直推 0.60 m/s、最长 8 s |
| `flow3_pre_push_swing_advance` | 默认 0.13 m。对位点前推摆头左摆到位后，沿安全区入口方向（非机体前向）以 `flow3_pre_push_speed` 平移该距离，再继续右摆并回正；该位移计入总前推距离，最终仍停在 0.50 m，固定直推剩余相应减少到 0.37 m。0 关闭 |
| `flow3_swing_nearby_radius` | 默认 0.30 m。仅用于落框后、开启转运前的选择性摆头：相机前方目标物外该半径内没有其他物块、都在半径外或检测不新鲜时跳过；推送前摆头不受此参数影响，始终执行。0 关闭检查（恢复每次都摆） |
| `flow3_pre_push_swing_overshoot_deg` | 默认 15°。仅在推送前摆头生效：右摆后回正时先多回 15° 越过中心，再反向回到中心，完成后才切 135° 前推。0 取消过冲 |
| `flow3_push_lateral_scale` | 板端默认 1.3。横移目标距离是实测偏移距离乘以该系数，方向与物块偏移相反。0 时关闭 |
| `flow3_push_stall_window`、`flow3_push_stall_min_displacement` | 默认 1.0 s 和 0.01 m。窗口内平面位移低于门槛时按推进完成处理 |
| `flow3_offset_perception_ns`、`flow3_offset_max_age`、`flow3_offset_min_score` | 相机外参命名空间默认 `/block_perception`。允许接收年龄 0.30 s，置信度下限 0.50 |
| `flow3_offset_max_range`、`flow3_offset_max_left` | 候选水平距离上限 0.80 m，车体左偏绝对值上限 0.15 m。将后者设为 0 可关闭补偿 |
| `flow3_transport_angle_deg`、`flow3_push_angle_deg`、`flow3_handoff_lift_angle_deg` | 145°、135°、120°。各次切角等待默认 0.5 s |
| `flow3_handoff_spin_wz` | 退出自转角速度 1.0 rad/s。正值逆时针，负值顺时针，0 时只沿外向平移 |
| `flow3_handoff_distance`、`flow3_handoff_speed`、`flow3_center_return_offset`、`flow3_timeout` | 后退 0.45 m、0.70 m/s，首轮回到场地中心本方一侧 0.35 m，全流程上限 40 s |
| `chassis_swing_enable`、`chassis_swing_amplitude_deg`、`chassis_swing_wz_max`、`chassis_swing_tol_deg`、`chassis_swing_timeout` | 每轮预推完成开启转运前、每轮对位后抬框前推前原地左右摆头（左摆→右摆→回正）；首轮默认开启、左右各 60°、最大 2.0 rad/s、容差 1.5°、超时 8 s |
| `chassis_swing_normal_amplitude_deg`、`chassis_swing_normal_wz_max`、`chassis_swing_normal_tol_deg`、`chassis_swing_normal_timeout` | 后续轮次摆头独立参数：默认左右各 30°、最大 1.5 rad/s、容差 1.5°、超时 8 s，同样回正 |

发现整条路线偏时先定位出生位与变换；地图目标正常但车体平移方向异常，从两组误差和指令追查换轴；车位正确但物块落点偏时，再单独检查套取偏心、框角和直推期间的滑移。
