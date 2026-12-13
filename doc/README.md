# doc/ 文档目录

按项目约定，本目录统一存放以下三类文档：

- **参考资料** — 传感器手册、ROS/算法学习资料、往届方案等
- **约束文档** — 比赛规则、场地/电气/尺寸约束、话题与接口约定等
- **人机交互文档** — 操作说明、遥控与上位机交互说明、任务流程等

建议按上述分类建立子目录归档；文件名注明日期或版本，便于追溯。

## 行为树资料

- `BTCPP-4.11-文档离线版/` — BehaviorTree.CPP 4.11 官方文档离线副本（英文原文），入口见其 `README.md`。
- `btcpp/` — 行为树知识库（索引 + 提炼 + ROS 1 落地约束），查询先看 `btcpp/README.md`。

## 雷达感知资料

- `lidar/` — 雷达侧（板卡 `block_localizer`）交接文档：`HANDOVER.md`（权威接口）、`OPERATION.md`（板上操作）、`README.md`（设计文档，含早期版本）、`README_VIZ.md`（网页可视化）。
- `lidar/INTERFACE_EXTRACTION.md` — 本方提取稿：三个输出话题、字段、类别语义、使用边界与接入前提。
- `lidar/LAUNCH_MANUAL.md` — 板端启动脚本拆解与原始 `roslaunch` 用法（各阶段命令、参数覆盖、跨机访问与常见坑）。

## 救援决策 / 行为树

- `rescue/bt_manual_test.md` — 流程零/一/二的实车手动测试步骤、验收检查表与调参指南。
- `rescue/board_refactor_alignment.md` — 板卡同伴重构的对齐与调试手册：改动速览、树结构、话题、关键参数、分层排查与验收清单。
- `rescue/flow2_implementation_notes.md` — 流程二实现笔记：固定后退搜索、框口分支、偏移/打散、硬失败与参数详解（含旧版历史章节）。
- `rescue/flow3_implementation_notes.md` — 流程三实现笔记：2 号/蓝方路线、160°→155°→100° 运输状态机、多趟循环与安全区排除。
