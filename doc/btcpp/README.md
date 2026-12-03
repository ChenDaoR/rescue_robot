# BehaviorTree.CPP 4.11 知识库

面向本项目的 BT.CPP 查询手册：把 `doc/BTCPP-4.11-文档离线版/` 的 33 篇英文原文
按"查什么"重新组织，补充 ROS 1 / Noetic 的落地约束。**原文仍是权威**，本库负责索引、
提炼、对比和避坑；每节末尾给出原文位置，需要完整示例时回原文读。

## 版本基准

| 项 | 值 |
|---|---|
| 库版本 | **4.11.0**（2026-11-08 发布，与 4.10 ABI 兼容） |
| 文档来源 | `doc/BTCPP-4.11-文档离线版/`（抓取 2026-12-01） |
| 语言标准 | **C++17**（库头文件要求，不是可选项） |
| 本项目环境 | ROS 1 / Noetic，C++ 上位机包 `rescue_control`，端侧 RK3588 |

> 网上多数教程仍是 3.x 写法（`NodeConfiguration`、`tickRoot()`、`SetBlackboard`），
> 照抄会编译不过。拿不准时以本库和 4.11 原文为准。

## 文件索引

| 文件 | 内容 | 什么时候看 |
|---|---|---|
| [01-core-model.md](01-core-model.md) | tick、状态机、节点类型、树对象与工厂 API、最小骨架 | 第一次接触 / 忘了 API 名字 |
| [02-xml-ports-blackboard.md](02-xml-ports-blackboard.md) | XML 结构、端口、类型转换、黑板作用域、子树重映射、全局黑板、XML 校验 | 写 XML、节点间传数据 |
| [03-scripting-prepost.md](03-scripting-prepost.md) | 脚本语言、前后置条件 `_skipIf`/`_onlyIf`/`_onStart`/`_while` 等 | 想少写 C++、做条件分支 |
| [04-nodes-catalog.md](04-nodes-catalog.md) | 内置控制/装饰/叶子节点字典与对照表 | 选型：该用哪个 Sequence/Fallback |
| [05-async-halt-threading.md](05-async-halt-threading.md) | 异步动作、`halt()`、线程模型、超时与重试 | 写移动/抓取/等待类动作 |
| [06-ros1-rescue-integration.md](06-ros1-rescue-integration.md) | **本项目落地**：编译、catkin 集成、ROS1 节点封装、话题映射、安全约束 | 要真正接到机器人上 |
| [07-pitfalls-recipes.md](07-pitfalls-recipes.md) | 排错表 + 12 个常用配方 | 出问题 / 要套模式 |

## 按问题查

| 我想… | 去哪 |
|---|---|
| 让一组动作按顺序执行、失败就停 | [04](04-nodes-catalog.md) Sequence |
| 一个失败就换下一个方案 | [04](04-nodes-catalog.md) Fallback |
| 条件不满足就跳过/直接失败/直接成功 | [03](03-scripting-prepost.md) 前置条件 |
| 动作做完后写个结果/错误码 | [03](03-scripting-prepost.md) 后置条件 |
| 动作要跑好几秒，不能卡住整棵树 | [05](05-async-halt-threading.md) StatefulActionNode |
| 动作被取消时要真的停下来 | [05](05-async-halt-threading.md) halt 三原则 |
| 节点间传结构体/数组/点云 | [02](02-xml-ports-blackboard.md) 端口与零拷贝 |
| 把重复行为打包复用 | [02](02-xml-ports-blackboard.md) 子树 |
| 全局状态（车辆在线、场地信息）怎么共享 | [02](02-xml-ports-blackboard.md) 全局黑板 |
| 运行中改参数、不重编译 | [02](02-xml-ports-blackboard.md) 端口重映射 |
| 在 XML 里算个表达式 | [03](03-scripting-prepost.md) 脚本 |
| 重试 N 次 / 超过 N 秒就放弃 | [07](07-pitfalls-recipes.md) 配方 1 |
| 清理动作必须执行（松舵机、停电机） | [04](04-nodes-catalog.md) Finally |
| 按状态选分支 | [04](04-nodes-catalog.md) Switch / IfThenElse |
| 单元测试里替换节点 | [07](07-pitfalls-recipes.md) 配方 10 |
| 可视化 / 在线看黑板 | [01](01-core-model.md) Groot2 |
| 接 ROS1 机器人 | [06](06-ros1-rescue-integration.md) |

## 本项目的三个硬约束（先记住）

1. **ROS 1 没有官方 BT.CPP 4.x 封装**。官方只维护 `BehaviorTree.ROS2`；
   Noetic 的 `rosdep` 只有 `behaviortree_cpp_v3`（3.8.6），**不能用**（文档与 API 都是 4.x）。
   4.11 必须源码编译，ROS 话题/服务/actionlib 的叶子节点自己包。
2. **C++17**。`rescue_control` 目前 `CMAKE_CXX_STANDARD 14`，新增决策节点必须单独
   `target_compile_features(... cxx_std_17)` 或整包升级，详见 [06](06-ros1-rescue-integration.md)。
3. **安全兜底不在树里**。`serial_bridge_node` 已有 0.2 s 无指令补零速、急停、动作中屏蔽
   `cmd_vel` 等机制，树的 tick 频率与动作设计必须配合这些不变量，详见 [06](06-ros1-rescue-integration.md)。

## 维护

- 上游升级后，先看 Release Notes 的 *Behavior changes* 段，再同步 `README.md` 与原文目录。
- 本库只写"结论 + 指路"，不复制大段原文；示例代码以能编译为准，改动请同步标注 4.11 基线。
