# 流程三：转运前框口内容检查与运输

负责人在 2026-12-14 全流程测试后明确要求：完成套取就切换运输，不再用落框后的图像判断“有没有套住”。本版移除新增视觉交接、运输位观测等待与推入前视觉确认。区域划分、固定距离推进及板端原有退出动作保留。后续按新要求，在正式预推前增加框口内容检查阶段：只确认近端框中物块类别符合要求，不判断是否真正夹住。

## 1. 实际流程

![流程三](../../rescue/images/flow3_alignment.svg)

```text
流程二沿用板端套取判定
→ 落框 145° 并等待
→ 板端原有邻块避让动作（可跳过，不判定套取失败）
→ 流程三框口内容检查（首轮单个绿色 / 伤员单个 / 物资≤3 / 物资伤员不混；违规即失败退回上一阶段）
→ 流程三原预推
→ 运输姿态等待
→ 规划入口位置，取一次可选定位偏移
→ 底盘位置与朝向对位
→ 切释放角 135° 并等待
→ 直接推进固定距离
→ 抬框至板端退出角（当前 120°）并等待
→ 后退，按原配置回场或开始下一轮
```

内容检查说明：

- 使用 `/camera1/detections` 近端检测，统计 `post_enclose_*` 对应的近端窗口内所有有效检测框，不再只看最近候选的类别。
- 判定按物块组成执行：
  - 首轮（`target_class_mask=1`）：框内必须有且仅有一个绿色物资（class 0），不允许其他物块；
  - 伤员（class 3）：框内只能有一个伤员，不允许同时出现物资或其他伤员；
  - 物资（绿色 class 0 + 黑色核心 class 2）：数量 1~3 个，超过 3 个失败；
  - 物资与伤员混合：失败；
  - 危险物（class 1）或不属于当前 `target_class_mask` 的类别：失败。
- 观察窗口沿用 `post_enclose_window`，命中阈值沿用 `post_enclose_min_hits`；等待新鲜检测超时沿用 `post_enclose_wait_timeout`，最低置信度沿用 `post_enclose_min_score`。
- 发现组成不符合规则，或者窗口内没有稳定有效目标时，`TransportToSafeZone` 直接失败并输出零速，不额外驱动底盘或舵机；外层 `RetryUnlessHardFail` 会回到流程二重新搜索/套取（框回到搜索角度）。
- 通过后照常进入预推及后续运输流程。

不再调用 `PrepareTransportTarget`，不要求 `carry_target`。没有“145° 再观察若干帧才允许运输”的旧视觉验套阶段，也不在 135° 等待物块重新居中。检测丢失、框被图像边缘截断、图像锚点变化或不同步，不再被流程三解释成套取失败；但框口内容检查本身仍会在无真正稳定有效检测时失败退回。

## 2. 区域左右

左右指车辆在场地内面向本方安全区时的左右。

| 安全区 | 物资 / 核心，左侧 | 伤员，右侧 |
|---|---|---|
| 红，北侧 | 西，场地 −X | 东，场地 +X |
| 蓝，南侧 | 东，场地 +X | 西，场地 −X |

类别决定半区，横向参数取绝对值，不通过参数正负号改变物资和伤员的归属。伤员独立的对位距离、推进距离和横向距离保留。

落框前已有 `FrameGateGuard` 在成功时顺便输出实际 keeper 类别，不新增等待或确认。多块 keeper 未指定时保留板端原目标类别。

## 3. 可选偏移补偿

本版不新增机构标定。进入规划阶段时，仅尝试读取当前 `blocks_camera`，使用感知节点已有安装平移、相机相对 body 的旋转及底盘偏角，换算物块的车体左向位置 b。

- 数据存在时，从当前投放类别组的近距定位中选最近一项估计偏移。物资和核心属于同一投放类别组；伤员单独处理。
- 数据缺失、太旧、外参不可用或估计不合理时，偏移取零，直接走名义入口。
- 偏移只取一次，运输过程中不再跟踪物块、不积累稳定帧、不因图像变化停车。
- 释放姿态不再次视觉对齐，机构等待结束后直接进入推进。

```text
底盘目标.x = 名义入口点.x + b*sin(入口朝向)
底盘目标.y = 名义入口点.y - b*cos(入口朝向)
```

物块偏左时，底盘目标向右补偿。这个估计用于改善对位，不证明物块身份或真实夹持，也不保证多块的所有外沿均能通过入口。多块套取数量规则继续沿用板端，不增加新的多块确认或规划。

入口对位完成仍看底盘位置、航向和原稳定等待时间。停车漂移后可重新修正底盘位置；这属于车辆到点控制，不是视觉验套。

## 4. 参数

原 launch 参数继续以板端为准，现有值不回退。

| 参数 | 当前作用 |
|---|---|
| `flow3_stage_distance` / 伤员独立值 | 名义入口对位点的纵向距离 |
| `flow3_sub_area_offset` / 伤员独立值 | 距安全区中线的横向距离，取绝对值 |
| `flow3_pos_tol`、`flow3_yaw_tol_deg`、`flow3_align_dwell` | 底盘对位完成条件 |
| `flow3_pose_settle` | 入口停车等待 |
| `flow3_push_angle_deg`、`flow3_push_servo_settle` | 释放角和等待；等待后直接推进 |
| `flow3_push_distance` / 伤员独立值 | 从对位完成后的起点推进固定距离，本轮不改算法 |
| `flow3_handoff_lift_angle_deg` / `flow3_handoff_lift_settle` | 推进后抬框及等待 |

[flow3_alignment.yaml](../../../src/rescue_control/config/flow3_alignment.yaml) 保留板端原文。当前只有 `perception_namespace`、`min_score`、`feedback_timeout`、`max_range_m`、`max_offset_m` 参与可选偏移估计；不满足时采用零偏移，不阻止运输。

旧版的 `observe_timeout`、`handoff_timeout`、`association_gate`、`metric_gate_m`、`stable_span_m`、`min_frames`、`fine_speed` 不再参与正式流程三控制，无需调大图像门限，也无需修改这些旧值来发车。旧辅助节点和离线分析类型保留作历史参考，未注册到当前正式决策节点。

## 5. 独立入口与验证

以下实车命令仅用于负责人手动执行或已明确授权的当次联调，本轮不自动发车：

```bash
# 已准备串口、定位等正式依赖，并已携带物块时使用
# 会驱动底盘和舵机；跳过预推，对位并切释放角等待后停止，不推进
roslaunch rescue_control decision.launch \
  tree_file:=$(rospack find rescue_control)/bt/transport_alignment_test.xml \
  flow3_test_target_class:=0
```

该独立入口在 XML 中显式设置 `content_check_enable="false"`，因此不执行框口内容检查；即使没有相机、原始检测或近距反馈，也能按名义位置对位；里程计和正式使能条件仍必须有效。`alignment_only` 在切释放角并等待后成功结束。

主机验证：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin build rescue_control
catkin build rescue_control --catkin-make-args run_tests_rescue_control_gtest_test_transport_alignment
python3 src/rescue_control/test/test_transport_alignment_ros.py
```

验证重点：图像在落框后大幅移动、定位缺失、释放时检测丢失都不应阻止运输；里程计失效仍应停车。固定推进、抬框退出与板端原文逐段核对。

## 6. 测试依据与状态

上一轮[22:24 全流程记录](test_records/full_flow_20261214_2224.md)确认：目标定位持续输出，但落框、预推后的图像位移全部超过旧图像门限，导致五次运输观测失败。负责人选择直接取消这类验套，不采用增大门限或重新关联方案。

该记录对应旧代码。本版主机构建通过，18 项算法测试和 9 项隔离 ROS 模拟验证通过。已逐文件增量合入板卡，板端 `catkin build rescue_control --no-status` 通过（25.2 s，无构建警告），回传后 372 个已知项目文件哈希核对一致。尚未开展新一轮实车验证，未提交推送 Git。固定推进距离到达仍不等于物块已入区得分。
