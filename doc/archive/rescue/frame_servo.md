# 新套取框标定与独立验收

框内判定的完整逻辑、全部参数、加载优先级与手动调参步骤见[新框框内判定与手动配置](frame_gate_manual.md)。

2026-12-14，项目负责人提供新框标定。2 号舵机机械安全范围 **110°～150°（含两端）**。决策节点启动时校验姿态，动作节点检查 XML 输入，串口桥丢弃 2 号舵机越界或非有限指令。限位只覆盖经过这些节点的指令。协议量程不能用于推断机械行程。

## 姿态与等待时间

参数来自板卡 `decision.launch`。同角度的动作仍保留独立参数和等待，方便按负载分别调试。

| 用途 | 角度参数 | 默认角度 | 等待参数 | 秒 |
|---|---|---:|---|---:|
| 流程零初始化 | `init_angle_deg` | 110° | `lift_settle` | 1.0 |
| 独立抬框 | `lift_angle_deg` | 110° | `lift_settle` | 1.0 |
| 搜索常态 | `scatter_rest_angle_deg` | 110° | `capture_hold_settle` | 0.3 |
| 打散 | `scatter_mid_angle_deg` | 145° | `scatter_mid_settle` | 0.2 |
| 打散后恢复 | `scatter_rest_angle_deg` | 110° | `scatter_rest_settle` | 0.2 |
| 套取 | `enclose_angle_deg` | 145° | `enclose_settle` | 1.0 |
| 运输 | `flow3_transport_angle_deg` | 145° | `flow3_lift_settle` | 0.5 |
| 释放与前推 | `flow3_push_angle_deg` | 135° | `flow3_push_servo_settle` | 0.5 |

- 流程零每次尝试先初始化，等待结束才越障。初始化发生在车辆在线、HOST 接管、急停解除且已收到场地状态之后。通电至使能前的姿态由下位机决定，需在下位机侧单独核对。
- 流程一冲中心前切到打散位，打散完成回常态。流程二每轮先回常态，框口确认后直接套取。
- 流程三主机版复用已有单摄定位直接估计物块横向偏移，无需运输/释放姿态专用像素标定，见[流程三手册](flow3_transport_manual.md)。110° 框口安全几何仍需标定；近距定位和对位效果尚未实车验证。
- 流程三沿用套取角预推，再发运输角，到安全区入口切换前推角。运输角与套取角相同时可能看不到机构动作，仍需核对两次指令及等待时间。
- 备用 `bt/flows/scatter_slam.xml` 独立测试按 `slam_cycles` 重复抬框和打散，默认 110° 等 0.6 s、145° 等 0.8 s，结束回 110°。正式主树未调用该子树。

## 独立测试（仅由负责人在板端手动执行）

先确认套取框行程内无人手和障碍，底盘架空、急停可用。仅保留串口桥和所需的车辆状态来源，退出其他决策或动作发布程序。先监听，再在另一终端启动测试树。各终端先加载 ROS 和当前工作空间环境。

```bash
rostopic echo /decision/cmd_servo
```

```bash
roslaunch rescue_control decision.launch tree_file:=$(rospack find rescue_control)/bt/frame_servo_test.xml
```

该树保留决策层使能检查，只包含舵机动作和日志，无底盘运动节点。正常完成一轮后停止重复执行。检查以下项目并记录实际结果。

- [ ] 未使能时无舵机下发。使能后所有消息为 `id=2`，按顺序收到 **110 → 110 → 145 → 110 → 145 → 145 → 135 → 110**，出现 `[frame_test] sequence complete`。
- [ ] 逐项比对串口桥日志、机构位置与等待时间。无卡滞、堵转、干涉。日志只证明指令与等待，实际到位由现场观察确认。
- [ ] 单独复核 110° 时的单摄框口四角、近距锚点和可套区域。135°、145° 时框口判定应无效。随后分别验证 145° 贴地围住与带块转向、135° 释放和推送。
- [ ] 正式树在首次非零运动前完成 110° 初始化，越障时无干涉。

`frame_gate.launch` 的 `valid_angle_deg` 与搜索常态同步为 110°，容差 4°、延时 0.2 s。框口节点根据最近的舵机指令判断姿态。板端原有 `frame_calibrated=true` 和四角坐标来自原框；本轮已新增独立的新框矩形图像初标配置，仍需显式加载并实测套取。改变常态角时同步核对两个 launch 和图像标定。

`field_motion_test.py` 和 `decision_sim.py` 均会驱动底盘。两脚本的 2 号舵机常态与套取参数为各自的私有 `~scatter_rest_angle_deg` 和 `~enclose_angle_deg`。机构独立验收使用上面的 XML。

## 110° 新框三边矩形初标（2026-12-14）

按负责人指定采用保守的三条直线，避开弧形前沿与两侧框条。板卡摄像头实采 1280×720，在发送 2 号舵机 110° 指令并等待后取帧；无角度传感器，实际角度未测量。原图归档如下。

![新框 110° 指令后原图](../../rescue/images/frame_rect_110_20261214.jpg)

[打开原图与三边标定叠加预览](../../rescue/images/frame_rect_110_20261214.html)。红线为上、左、右边界，底部开放。

| 顶点 | 像素坐标 x,y | 归一化 u,v |
|---|---|---|
| 左上 P1 | 250,380 | 0.1953125,0.52777778 |
| 右上 P2 | 1140,380 | 0.890625,0.52777778 |
| 右下 P3 | 1140,720 | 0.890625,1.0 |
| 左下 P4 | 250,720 | 0.1953125,1.0 |

图像左上为原点，x 向右、y 向下。采用左边 x=250、右边 x=1140、上边 y=380，底部开放；720 是图像边界坐标，表示两侧直线延伸到画面底部，不是像素索引。当前物块下缘被画面裁切，不据此修改停车锚点 `u_center/v_center`。

标定保存于 [frame_gate_rect_20261214.yaml](../../../src/rescue_control/config/frame_gate_rect_20261214.yaml)。仅新增可选配置入口，不覆盖原 launch 中板端已有值，也不调整 bbox 缩放、余量、增益或角度。`frame_calibrated=true` 表示启用这份图像几何，不代表机械套取验收通过。

合并后的文件由负责人使用下面入口显式选择新标定；已有同名节点须先停止，避免重复发布：

```bash
roslaunch rescue_control near_align.launch \
  frame_gate_calibration_file:="$(rospack find rescue_control)/config/frame_gate_rect_20261214.yaml"
```

仅框口判定，不启动图像伺服时：

```bash
roslaunch rescue_control frame_gate.launch \
  calibration_file:="$(rospack find rescue_control)/config/frame_gate_rect_20261214.yaml"
```

留空参数时仍用原几何。参数覆盖在启动时加载，修改 YAML 后需重启对应节点。新框配置采用显式加载，本轮合并不运行判定节点或新增落框动作。单块、边界块、双块及危险块的实测验收待后续完成；框口几何初标不等于停车锚点或安全落框区域已实测。
