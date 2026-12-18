# 全流程联调运行步骤

本文是技能的操作参考，不在创建技能时执行。SSH 目标、板端仓库和环境入口从本机项目连接配置发现，不在团队技能中固化机器地址或凭据。

## 1. 运行前读取

板端读取 `git status`、当前 HEAD、实际 launch、感知/雷达/定位启动命令、主树与已有节点。板端没有 rg 时直接用 grep。可读取 `perception` 命令原文作为节点清单、参数和启动项参考，但**联调启动时不执行 `perception` 启动脚本**（其串行等待启动太慢）。仅读取即可，不因为启动联调就同步覆盖代码或修改配置。

正式动作依赖：

| 组件 | 核对的输入/输出 |
|---|---|
| 串口桥 | vehicle/online、state、field_status、ACK，接收 decision 指令 |
| 相机/YOLO | camera1/image_raw、camera1/detections |
| near_align/frame_gate | decision/fine_align_feedback、frame_gate_feedback |
| 雷达、FAST-LIO、block_perception | block_perception/odom_aligned；流程一需要 blocks_camera |
| decision | 正式 bt/main.xml、树外使能守卫与日志 |

按表确认每类组件在板端的实际启动入口（launch 文件、可执行文件、节点名、必要参数和标定文件），避免重复设备或重复话题发布者。允许正式树等待控制源和场地信息，不能为了“等齐才能开节点”要求用户重复确认。框口节点在未见到搜索位舵机指令时 servo_unknown 可以是正常准备态。声明就绪时区分“节点已启动，等待用户发车”和“启动器失败/依赖断流”。

## 2. 留存与启动

每轮用唯一临时目录，不复用旧日志。记录开始时间、每个节点的启动命令和参数、正式树路径、选用的标定配置与本轮 PID。让编译后的代码与当前板端源码状态可追溯；不自动编译未审查的协作者改动后发车。

先复用或启动 ROS master，等其就绪。使用板端已有 ROS 环境加载入口。

在板端 ROS 环境下启动监控器的示例，目录和项目路径使用本轮实际值：

```bash
python3 -u monitor_trial.py \
  --project-root "$trial_project_root" \
  --trial-dir "$trial_log_dir"
```

脚本支持 `--help`，帮助模式不导入 rospy 或启动任何节点。真正运行会注册监控 ROS 节点，并在触发结束时执行 `perception stop`，仅用于已授权的试验。通过 setsid/nohup 等方式脱离 SSH 会话，监控 PID 放本轮目录，不能让停止脚本提前杀掉清理器。监控器只负责停止阶段清理，不负责启动节点。

### 直接拉起相关节点

**启动阶段不要执行 `perception` 启动脚本**。在 ROS master 就绪后，按板端实际入口直接并行/后台拉起以下相关节点，各自写入日志并记录 PID 到本轮目录：

- 雷达驱动、FAST-LIO、`block_perception`（提供 `/block_perception/odom_aligned`；流程一还需要 `blocks_camera`）。
- 单摄采集节点（只启动 `camera1` 一路）。
- YOLO 检测节点（使用板端实际模型与阈值，发布 `/camera1/detections`）。
- `near_align` 与 `frame_gate`（同一反馈话题只启动一个发布者；显式选择新框标定文件）。
- 串口桥 `serial_bridge_node`（`/dev/ttyS0` 等板端实际端口）。
- 正式决策 `decision_node`（正式 `bt/main.xml`，按板端实际 launch 参数）。

无依赖的节点可同时后台启动，不要等待一个总入口依次拉起；每类设备/话题必须只有一个发布者。启动后分别核对节点已注册、话题有数据、无重复发布者。所有启动参数以板端实际 launch/文件为准。

启动正式树前确保接管监控和记录已就绪。ROS bag 可记录：

```text
/rosout
/vehicle/online /vehicle/state /vehicle/field_status /vehicle/event /vehicle/ack
/decision/cmd_vel /decision/cmd_servo
/decision/fine_align_feedback /decision/frame_gate_feedback
/camera1/detections
/block_perception/odom_aligned /block_perception/blocks_camera
```

实际 event/ACK 话题名要查串口桥配置。日志和 bag 放临时目录，不默认写入仓库或上传远程。

新框标定：直接启动 near_align/frame_gate 时在启动参数中传入 `frame_gate_calibration_file`（或 `frame_gate.launch` 的 `calibration_file`）指定新框 YAML。不要同时运行两套 near/frame_gate；不要为了加载几何改写协作者已有参数。若板端其他入口仍在使用，不要同时启动 `perception` 启动脚本，避免重复发布者。

主树启动示例：

```bash
roslaunch rescue_control decision.launch \
  tree_file:="$(rospack find rescue_control)/bt/main.xml"
```

启动器逐步等话题出数据时，后台持续追踪进度并每分钟内更新用户；不能长时间阻塞在状态命令里不汇报。FIELD_STATUS 等待、非 HOST 的 IDLE 均不需要问一遍“完成了吗”；用户自行确认后真实消息会解除守卫。实际断流/进程退出则如实说明，并按证据处理。

## 3. 发车与在线判断

通知“节点已就绪，可以按正常方式发车”，不要求特定聊天口令。监听 HOST 与主树 ARMED，保留准确起步时间，之后 source=0/2 就结束。准备期收到 RC/停车不能当作上一轮的接管。

不要只看最终 FAILURE。对齐同一时间轴：当前动作 → 视觉建议 → 下发速度/舵机 → ACK → 里程计变化。速度正常接受时协议没有 ACK，不把没有 ACK 说成拒绝。位移来自里程计，不等于轮子一定正常执行。

正常重试由树自行处理，代理结合持续日志判断何时结束观察。发现车体被撑起、明显卡滞或持续无进展时，保留用户现场说明并及时结束，不为了等总超时继续采样。

需要代理结束时，将原因写入本轮目录的 `stop.request`；监控器会调用 `perception stop`。可恢复 ERROR 不应一概立即停整个测试；致命异常、ABORT、主树进程退出自动结束。

## 4. 停机验收

停止阶段继续使用 `perception stop`，不能只停止 decision 或结束 tail。由于启动阶段是代理直接拉起多个节点，`perception stop` 返回后还需逐个核对本轮记录的节点和启动器是否全部退出；如有残留，仅按本轮记录的 PID 做定向清理，不按模糊进程名误杀其他工作。若存在后台启动脚本，先终止本轮启动器，防止 stop 后继续启动后续节点；把本轮 launcher PID 写入 `startup.pid`，监控器会在清理前终止该启动进程（多个独立后台节点需自行记录 PID 并核实）。

`perception stop` 结束后检查：

- 本轮直接拉起的相关节点、监控器和启动器确实退出，注意 `perception stop` 可能只停止它识别的节点、没有停止 ROS master。
- bag 从 `.active` 正常落盘；日志含结束原因、接管来源和 stop 返回结果。
- 仍有残留时按本轮 PID 定向清理，避免按模糊进程名误杀其他工作。监控器不使用 pkill 清场。
- 回收证据后报告验证范围；主树尚未进入的阶段标为未验证，不自动再开第二轮。

## 5. 修复与现场证据

优先区分代码问题、参数问题与机械现场原因。负责人确认“车被撑起”后，更新本轮记录；不要继续把现场原因写成未知，也不要据此推定所有倒车都存在固件 bug。

如需改代码，按项目规范以板端当前文件为基线，说明修复设计，开展授权范围内的主机验证与增量合入。保留用户选择的策略；不能把“超时仍撞”等明确选择当成可自行撤销的 bug。构建成功不等于机械问题已解决。未经本轮明确授权，不提交推送或自动开始下一轮实车测试。
