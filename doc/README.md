# doc/ 文档目录

按项目约定，本目录统一存放以下三类文档：

- **参考资料** — 传感器手册、ROS/算法学习资料、往届方案等
- **约束文档** — 比赛规则、场地/电气/尺寸约束、话题与接口约定等
- **人机交互文档** — 操作说明、遥控与上位机交互说明、任务流程等

建议按上述分类建立子目录归档；文件名注明日期或版本，便于追溯。

## 仿真与实机

- 当前实机阶段为单摄条件下的行为树适配调试。使用[行为树实车手调手册](rescue/bt_manual_test.md)的当前调试入口。
- 仿真裁判：[系统设计](rescue/referee_system_design.md)、[操作指南](rescue/referee_operator_guide.md)。
- 实机控制：[新框标定与独立验收](rescue/frame_servo.md)、[控制包 README](../src/rescue_control/README.md)、[部署指南](rescue/deployment_guide.md)、[行为树实车手调手册](rescue/bt_manual_test.md)。
- 规则与接口：[比赛规则](rescue/rules.md)、[固件接口契约](rescue/firmware_interface_contract.md)、[串口协议 v2](commu/上位机协议_v2.md)。

## 行为树资料

- `BTCPP-4.11-文档离线版/` — BehaviorTree.CPP 4.11 官方文档离线副本（英文原文），入口见其 `README.md`。
- `btcpp/` — 行为树知识库（索引 + 提炼 + ROS 1 落地约束），查询先看 `btcpp/README.md`。

## 雷达感知资料

- `lidar/` — 雷达侧（板卡 `block_localizer`）交接文档：`HANDOVER.md`（权威接口）、`OPERATION.md`（板上操作）、`README.md`（设计文档，含早期版本）、`README_VIZ.md`（网页可视化）。
- `lidar/INTERFACE_EXTRACTION.md` — 本方提取稿：三个输出话题、字段、类别语义、使用边界与接入前提。
