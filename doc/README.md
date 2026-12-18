# doc/ 文档目录

按项目约定，本目录统一存放以下三类文档：

- **参考资料** — 传感器手册、ROS/算法学习资料、往届方案等
- **约束文档** — 比赛规则、场地/电气/尺寸约束、话题与接口约定等
- **人机交互文档** — 操作说明、遥控与上位机交互说明、任务流程等

2026-12-14 起，实机现行操作文档只保留 `rescue/bt_manual_test.md`；其他说明文档已归档到 `archive/rescue/` 并保留原相对路径，仅作历史参考。

## 现行文档

- [行为树实车手调手册](rescue/bt_manual_test.md)包含[规则地图与规划层](rescue/bt_manual_test.md#planning)及[流程三运输、推进与回场排查](rescue/bt_manual_test.md#flow3)。
- 控制包节点、话题与参数：[src/rescue_control/README.md](../src/rescue_control/README.md)。
- 规则与接口：[比赛规则](rescue/rules.md)、[固件接口契约](rescue/firmware_interface_contract.md)、[串口协议 v2](commu/上位机协议_v2.md)。
- 协作规范与项目背景：[AGENTS.md](../AGENTS.md)、[PROJECT_MEMORY.md](../PROJECT_MEMORY.md)。

## 归档文档（`doc/archive/rescue/`）

以下文档保存历史内容，不再作为当前实机操作依据；当前流程、参数与验收以手调手册和板端实际配置为准。

- [新框标定与独立测试](archive/rescue/frame_servo.md)：新框姿态、独立舵机测试与新框三边矩形初标。
- [框内判定与手动配置](archive/rescue/frame_gate_manual.md)：新框框口算法、参数与静态摆块调参。
- [流程三区域与对齐融合说明](archive/rescue/flow3_transport_manual.md)：历史运输方案与板端新增框内类别检查。
- [部署指南](archive/rescue/deployment_guide.md)、[单摄链路回归指南](archive/rescue/manual_test_guide.md)。
- [仿真裁判系统设计](archive/rescue/referee_system_design.md)、[仿真裁判操作指南](archive/rescue/referee_operator_guide.md)、[仿真任务清单](archive/rescue/sim_task_list.md)、[URDF 适配指南](archive/rescue/urdf_adaptation_guide.md)。
- 全流程实测记录：[18:12 记录](archive/rescue/test_records/full_flow_20261214_1812.md)、[22:24 记录](archive/rescue/test_records/full_flow_20261214_2224.md)。

## 行为树资料

- `BTCPP-4.11-文档离线版/` — BehaviorTree.CPP 4.11 官方文档离线副本（英文原文），入口见其 `README.md`。
- `btcpp/` — 行为树知识库（索引 + 提炼 + ROS 1 落地约束），查询先看 `btcpp/README.md`。

## 雷达感知资料

- `lidar/` — 雷达侧（板卡 `block_localizer`）交接文档：`HANDOVER.md`（权威接口）、`OPERATION.md`（板上操作）、`README.md`（设计文档，含早期版本）、`README_VIZ.md`（网页可视化）。
- `lidar/INTERFACE_EXTRACTION.md` — 本方提取稿：三个输出话题、字段、类别语义、使用边界与接入前提。

历史主分支资料已一并保留，包括 [决策重构记录](archive/rescue/board_refactor_alignment.md)、[坐标系记录](archive/rescue/coordinate_frames.md)、[流程二记录](archive/rescue/flow2_implementation_notes.md)、[流程三记录](archive/rescue/flow3_implementation_notes.md) 和[任务报告](archive/task_report_2026-09-27.md)。旧 Claude 联调技能在归档目录，仅供历史参考。
