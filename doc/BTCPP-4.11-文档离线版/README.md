# BehaviorTree.CPP 4.11 官方文档 · 本地版

这是把 <https://www.behaviortree.dev/> 文档站 `/docs/` 下的全部内容抓取下来做成的**可离线阅读副本**，
正文保留英文原文（未翻译），另附一份中文写的《快速上手指南》。

> 想看中文讲解、想尽快跑通第一个工程，直接打开 [`快速上手指南.md`](快速上手指南.md)。
> 想查细节、查 API 语义，查本目录下的原文。

---

## 一、版本信息

| 项目 | 内容 |
| --- | --- |
| 上游项目 | BehaviorTree.CPP（作者 Davide Faconti / BehaviorTree 组织，MIT 许可） |
| 文档对应版本 | **4.11**（站点版本选择器显示 4.11，`/docs/` 即当前版） |
| 上游最新发布 | **4.11.0**，2026-11-08（与 4.10.0 二进制兼容 / ABI 兼容） |
| 文档站源码 | `github.com/BehaviorTree/btcpp_website`（master 分支 `docs/`） |
| 抓取时间 | 2026-12-01 |
| 收录规模 | 33 篇正文 + 41 个图片/资源文件（正文实际引用 28 张），分 7 个章节 |
| 未收录 | 3.8 与 4.10 两个归档版本文档、博客（beta4/beta5 等）、Groot2 与 MoveIt Studio 产品页 |
| 版权说明 | 库本体为 MIT；文档文字与图片版权归原作者，此处仅作离线阅读用途 |

**为什么要标版本**：4.x 与 3.8 在 API 上有大量不兼容改动（`NodeConfiguration` → `NodeConfig`、
`tickRoot()` → `tickWhileRunning()`、`SetBlackboard` → `Script` 等）。网上大量教程仍是 3.x 写法，
照抄会编译不过——拿不准时以本目录里标注 4.11 的原文为准，或看 [`docs/migration.md`](docs/migration.md)。

补充：抓取时上游 `master` 分支的 CMake 版本号已是 `4.11.1`（未发布），因此个别页面描述的细节可能
比已发布的 4.11.0 早一两个小提交，不影响主体内容。

### 4.10 → 4.11 主要变化（摘自官方 Release Notes）

- **新增 `Finally` 控制节点**：先跑主分支，再跑清理分支，无论主分支成功、失败、抛异常还是被 halt 都会执行清理；
  `halt_timeout_msec` 可让异步清理跑完（会阻塞父节点，别设太大）。
- **新增前置条件 `_onlyIf` / `_onStart`**：`_onlyIf` 是 `_skipIf` 的可读版（条件为真才执行），
  `_onStart` 在节点首次 tick 前跑一段脚本，适合初始化/重置黑板项。
- **XML 校验**：`writeTreeXSD()` 生成 XSD，`writeTreeSchematron()` 额外检查自定义节点是否都有
  `TreeNodesModel` 条目、`<SubTree ID>` 是否可解析、`main_tree_to_execute` 是否存在。
- **输入端口订阅**：`TreeNode::subscribeToInputPort()`，端口背后的黑板被写入时回调，不必轮询。
- **生成的 XML 带 `BTCPP_version`**：`<root BTCPP_format="4" BTCPP_version="4.11">`，供 Groot2 等工具判断可用节点。
- **行为变更（升级需注意）**：`Finally` / `_onlyIf` / `_onStart` 成为保留名；部分以前"静默接受"的写法
  现在加载期直接报错或抛异常（非法 ID、ReactiveSequence 混用多个异步子节点、脚本运算符超过 ~255 个、
  超范围 JSON 整数、超过 65535 个节点的树等）。
- 其余为 77 个 PR 的健壮性修复，不少来自 fuzzing。

---

## 二、目录

```
BTCPP-4.11-文档离线版/
├── README.md                  ← 本文件（版本说明 + 目录）
├── 快速上手指南.md              ← 中文上手指南（建议从这里开始）
├── 完整文档-单文件版.md         ← 全部 33 篇合并成一个文件，便于全文搜索/喂给 AI
└── docs/                      ← 原文，目录结构与官网一致
    ├── intro.md
    ├── learn-the-basics/
    ├── tutorial-basics/
    ├── tutorial-advanced/
    ├── guides/
    ├── nodes-library/
    ├── ros2_integration.md
    └── migration.md
```

### 一、关于

| 文件 | 内容 |
| --- | --- |
| [`docs/intro.md`](docs/intro.md) | 库的定位与核心特性、什么是行为树、与状态机的关系 |

### 二、基础概念

| 文件 | 内容 |
| --- | --- |
| [`docs/learn-the-basics/BT_basics.md`](docs/learn-the-basics/BT_basics.md) | tick 如何传播、`SUCCESS/FAILURE/RUNNING` 三态、Sequence 与 Fallback 的直观例子 |
| [`docs/learn-the-basics/main_concepts.md`](docs/learn-the-basics/main_concepts.md) | 节点 vs 树、运行时用 XML 组装、继承自定义节点、黑板与端口的关系 |
| [`docs/learn-the-basics/xml_format.md`](docs/learn-the-basics/xml_format.md) | XML 骨架、`BTCPP_format`、`TreeNodesModel`、SubTree、脚本属性 |

### 三、基础教程（01–11，按顺序读）

| 文件 | 内容 |
| --- | --- |
| [`01_first_tree`](docs/tutorial-basics/tutorial_01_first_tree.md) | 第一个行为树：继承 vs 函数注册、`createTreeFromFile`、`tickWhileRunning` |
| [`02_basic_ports`](docs/tutorial-basics/tutorial_02_basic_ports.md) | 黑板与端口：Input/Output/Bidirectional、`{key}` 语法、`getInput`/`setOutput` |
| [`03_generic_ports`](docs/tutorial-basics/tutorial_03_generic_ports.md) | 泛型端口：自定义类型 + `convertFromString`/`toStr` |
| [`04_sequence`](docs/tutorial-basics/tutorial_04_sequence.md) | 反应式与异步：`ReactiveSequence`、`StatefulActionNode`、`tickOnce` 主循环 |
| [`05_subtrees`](docs/tutorial-basics/tutorial_05_subtrees.md) | 用 SubTree 复用行为 |
| [`06_subtree_ports`](docs/tutorial-basics/tutorial_06_subtree_ports.md) | SubTree 的端口重映射 |
| [`07_multiple_xml`](docs/tutorial-basics/tutorial_07_multiple_xml.md) | 从多个 XML 文件加载行为树 |
| [`08_additional_args`](docs/tutorial-basics/tutorial_08_additional_args.md) | 给节点传构造参数 |
| [`09_scripting`](docs/tutorial-basics/tutorial_09_scripting.md) | 脚本语言入门（`Script` 节点） |
| [`10_observer`](docs/tutorial-basics/tutorial_10_observer.md) | 日志与 Observer：订阅状态转移、记录与回放 |
| [`11_groot2`](docs/tutorial-basics/tutorial_11_groot2.md) | 连接 Groot2 可视化：模型导出、`Groot2Publisher`、自定义类型转 JSON |

### 四、进阶教程（12–16）

| 文件 | 内容 |
| --- | --- |
| [`12_default_ports`](docs/tutorial-advanced/tutorial_12_default_ports.md) | 端口默认值 |
| [`13_blackboard_reference`](docs/tutorial-advanced/tutorial_13_blackboard_reference.md) | 通过引用零拷贝访问黑板（`getLockedPortContent`） |
| [`14_subtree_model`](docs/tutorial-advanced/tutorial_14_subtree_model.md) | SubTree 模型与 `autoremap` |
| [`15_replace_rules`](docs/tutorial-advanced/tutorial_15_replace_rules.md) | Mock 测试与节点替换 |
| [`16_global_blackboard`](docs/tutorial-advanced/tutorial_16_global_blackboard.md) | "全局黑板"惯用法 |

### 五、专题指南

| 文件 | 内容 |
| --- | --- |
| [`guides/scripting.md`](docs/guides/scripting.md) | 脚本语言完整语法（变量、运算符、内建函数） |
| [`guides/pre_post_conditions.md`](docs/guides/pre_post_conditions.md) | 前后置条件：`_skipIf`/`_failureIf`/`_successIf`/`_onlyIf`/`_onStart`/`_while` |
| [`guides/asynchronous_nodes.md`](docs/guides/asynchronous_nodes.md) | 异步与并发的原理、线程模型、最佳实践（长文，值得精读） |
| [`guides/ports_vs_blackboard.md`](docs/guides/ports_vs_blackboard.md) | 什么时候用端口、什么时候直接用黑板、`subscribeToInputPort` |

### 六、节点库

| 文件 | 内容 |
| --- | --- |
| [`SequenceNode`](docs/nodes-library/SequenceNode.md) | Sequence / ReactiveSequence / SequenceWithMemory |
| [`ParallelNode`](docs/nodes-library/ParallelNode.md) | 并行节点与成功阈值 |
| [`ConditionalControlNodes`](docs/nodes-library/ConditionalControlNodes.md) | IfThenElse / WhileDoElse |
| [`SwitchNode`](docs/nodes-library/SwitchNode.md) | 多分支 switch |
| [`FinallyNode`](docs/nodes-library/FinallyNode.md) | `Finally`：保证执行的清理分支（4.11 新增） |
| [`DecoratorNode`](docs/nodes-library/DecoratorNode.md) | Inverter / Retry / Timeout / ForceSuccess 等装饰器 |
| [`FallbackNode`](docs/nodes-library/FallbackNode.md) | Fallback / ReactiveFallback（选择器） |

### 七、其它

| 文件 | 内容 |
| --- | --- |
| [`ros2_integration.md`](docs/ros2_integration.md) | 与 ROS2 集成：把 Action/Service 包装成 BT 节点、nav2 用法 |
| [`migration.md`](docs/migration.md) | 从 3.8 迁移到 4.x 的完整对照表 |

---

## 三、本地化做了什么

为了让它能脱离网站直接读，处理了以下几件事，**正文文字与代码未做任何改写**：

1. 去掉 Docusaurus 的 front matter（`sidebar_position` 之类），正文从一级标题开始；
2. 提示块 `:::tip` / `:::note` / `:::info` / `:::caution` 转成引用块，并就地译为 **提示 / 注意 / 说明 / 警告**；
3. 站内互链改为本地相对路径，在编辑器/预览器里可直接点击跳转，不再依赖联网；
4. 28 张配图全部下载到对应 `docs/**/images/` 目录，图片引用保持原相对路径；
5. 每篇文末附一行「原文出处 + 抓取日期」，方便核对是否有更新；
6. 额外生成 `完整文档-单文件版.md`：33 篇按章节顺序合并，标题降一级，图片指向 `docs/`，适合全局搜索或导入知识库。

已知取舍：官网各页右侧的锚点目录、搜索框、代码高亮主题不会保留；
博客与 Groot2 / MoveIt Studio 产品页未收录（不属于 API 文档）。

## 四、怎么读

- **VSCode**：打开本文件夹，`Ctrl+Shift+V` 预览 Markdown，点击目录里的链接可跳转；代码块有语法高亮。
- **Typora / Obsidian**：直接打开文件夹作为库，前者阅读体验最好，后者全文搜索最快。
- **只想搜一个词**：用编辑器在整个文件夹里搜，或直接搜 `完整文档-单文件版.md`。

## 五、怎么更新

上游文档会随版本变动。要更新到新版本时：

1. 拉 `btcpp_website` 仓库的 `docs/` 目录（或按本目录结构重新抓页面）；
2. 确认站点侧边栏版本号，同步改本文件的「版本信息」；
3. 若上游新增/删除了页面，更新上面第二节的目录表；
4. 重跑一次提示块与链接的本地化处理即可。

升级前建议先扫一眼对应版本的 Release Notes 里的 *Behavior changes* 段落，那是唯一会让人"编译过了但行为变了"的地方。
