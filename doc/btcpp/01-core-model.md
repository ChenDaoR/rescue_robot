# 01 · 核心模型

> 原文：`docs/intro.md`、`docs/learn-the-basics/BT_basics.md`、`main_concepts.md`、
> `docs/tutorial-basics/tutorial_01_first_tree.md`、`tutorial_04_sequence.md`

## 三句话

> 节点是 C++ 写的积木，树是 XML 搭的结构，`tick` 是唯一驱动信号，
> `SUCCESS / FAILURE / RUNNING` 是节点之间唯一的语言。

## tick 与状态

- 只有主动调用 `tick`，树才会动。信号从根往下传，每个节点执行自己的 `tick()` 回调。
- 回调必须返回 `NodeStatus`：
  - `SUCCESS`：完成且成功
  - `FAILURE`：失败 / 不适用
  - `RUNNING`：已开始，需要更多时间，下次 tick 再问
- `RUNNING` 是"异步一等公民"的体现：动作不得在 `tick()` 里阻塞等结果。

节点内部还有两个非公开状态，写代码时会遇到：

| 状态 | 含义 |
|---|---|
| `IDLE` | 未开始 / 已被 halt 重置 |
| `SKIPPED` | 被前置条件跳过，**只应由前置条件返回**，自定义叶子节点不要返回它 |

> 迁移自 3.8 的代码注意：自定义 Control/Decorator 需要理解 `SKIPPED`（子节点没执行，
> 应移到下一个子节点），见 `docs/migration.md`。

## 节点类型

| 类型 | 子节点数 | 职责 |
|---|---|---|
| `ControlNode` | 1..N | 按兄弟节点结果与自身状态决定 tick 谁 |
| `DecoratorNode` | 1 | 改写子节点结果、重复 tick、或中断它 |
| `ConditionNode` | 0 | 只读判断，**不得有副作用，不得返回 RUNNING** |
| `ActionNode` | 0 | 真正干活的叶子 |

动作再分同步/异步：

- 同步（`SyncActionNode`）：一次 tick 内给出 SUCCESS/FAILURE。
- 异步（`StatefulActionNode`）：可以返回 RUNNING，被反复 tick 直到完成，且必须能被 `halt()` 快速停下。
  详见 [05](05-async-halt-threading.md)。

## 执行模型：并发，不是并行

- 树执行器**单线程**，所有 `tick()` 顺序执行。
- 任何 `tick()` 里阻塞，整棵树都被阻塞。
- `Parallel` 节点也不是多线程，只是允许多个子节点同时处于 RUNNING，仍然顺序 tick。
- 真正的"同时运行"只能来自节点内部（自己的线程、ROS 回调、actionlib），
  代价是黑板线程安全与 halt 责任，所以默认不推荐。

## 两种基本控制节点（先背下来）

`Sequence` ≈ AND，`Fallback`（Selector/Priority）≈ OR。

- Sequence：子节点 SUCCESS 就 tick 下一个；任一 FAILURE 就整体 FAILURE；
  全部 SUCCESS 才 SUCCESS。
- Fallback：子节点 FAILURE 就试下一个；任一 SUCCESS 就整体 SUCCESS；
  全部 FAILURE 才 FAILURE。

### 原文里的两个经典 bug（设计时用来自省）

1. **关门 bug**：`Sequence(OpenFridge, GrabBeer, CloseFridge)` 中若 `GrabBeer` 失败，
   `CloseFridge` 被跳过，门就开着。
   解法：把清理动作放进 `Finally`，或用 `Fallback` 包住主分支再统一收尾。
2. **装饰器语义 bug**：`Sequence(Inverter(IsDoorOpen), Retry(OpenDoor))`
   本意是"门关着就试着开 5 次"，但门已经开着时 `Inverter` 返回 FAILURE，
   整个 Sequence 直接中断。**装饰器的返回值语义要看清楚再组合。**

## 工厂（BehaviorTreeFactory）

| API | 用途 |
|---|---|
| `registerNodeType<T>("ID", args...)` | 注册继承式节点；`args...` 直接传给构造函数（部署期常量，见下） |
| `registerSimpleAction("ID", fn)` | 用函数/lambda 造同步动作，`fn(TreeNode&) -> NodeStatus` |
| `registerSimpleCondition("ID", fn)` | 同上，语义上是条件 |
| `registerSimpleDecorator("ID", fn, ports)` | 简单装饰器，`fn(NodeStatus, TreeNode&) -> NodeStatus` |
| `registerBehaviorTreeFromFile/Text(...)` | 只加载 XML 里的树定义，不实例化 |
| `createTreeFromFile/Text(...)` | 加载并实例化（单文件、单棵树时最方便） |
| `createTree("MainTree"[, blackboard])` | 先注册多个 XML，再按 ID 实例化 |
| `registerScriptingEnums<T>()` / `registerScriptingEnum("NAME", n)` | 脚本里用枚举/常量 |
| `addSubstitutionRule(...)` / `loadSubstitutionRuleFromJSON(...)` | 测试替换节点（4.1+） |
| `writeTreeNodesModelXML(factory)` | 导出 Groot2 需要的节点模型 |

XML 里写的 ID 必须与注册名**逐字一致**，否则 `createTree*` 抛 `RuntimeError ... not registered`。

### 构造参数 vs 端口 vs 黑板

判断顺序（原文 tutorial 08 的态度很明确）：

1. 部署期已知、运行期不变、不需要从 XML 配置 → **构造参数**
   `factory.registerNodeType<Action_A>("Action_A", 42, "hello")`。
2. 运行期会变、需要被其他节点写入/读取 → **端口**。
3. 想直接塞进黑板当参数用 → **不要**（"Some people use blackboards to do that. Don't."）。

个别实例需要不同参数、又不想重注册时，可注册后再用 `tree.applyVisitor()` 调用节点的
`initialize(...)`（tutorial 08 的第二种模式）。

## 树对象（Tree）

| API | 说明 |
|---|---|
| `tickOnce()` | tick 一次，返回根状态；内部**可能**多次 tick（约等于 `tickWhileRunning(0ms)`） |
| `tickExactlyOnce()` | 严格只 tick 一次（等价 3.8 的旧行为） |
| `tickWhileRunning([sleep])` | 内部循环，直到整棵树不再是 RUNNING；适合脚本/测试 |
| `sleep(ms)` | **可被树内节点唤醒的 sleep**，主循环应优先用它而不是 `std::this_thread::sleep_for` |
| `haltTree()` | 从外部中止整棵树 |
| `rootNode()` / `applyVisitor(fn)` | 遍历节点 |
| `subtrees[i]->blackboard` | 访问各子树自己的黑板 |

`Tree::sleep()` 会被节点状态变化信号打断：`TreeNode::emitStateChanged()`（tutorial 04）
/ `emitWakeUpSignal`（migration 文档的写法）。以实际头文件为准；效果是"有事发生立即重 tick"。

## 最小可运行骨架

```cpp
#include "behaviortree_cpp/bt_factory.h"

class ApproachObject : public BT::SyncActionNode
{
public:
  ApproachObject(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    std::cout << "ApproachObject: " << name() << std::endl;
    return BT::NodeStatus::SUCCESS;
  }
};

int main()
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<ApproachObject>("ApproachObject");
  factory.registerSimpleCondition("CheckBattery", [](BT::TreeNode&) {
    return BT::NodeStatus::SUCCESS;
  });

  auto tree = factory.createTreeFromFile("./tree.xml");
  tree.tickWhileRunning();
}
```

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="MainTree">
    <Sequence name="root_sequence">
      <CheckBattery/>
      <ApproachObject/>
    </Sequence>
  </BehaviorTree>
</root>
```

## 日志与可视化

- `BT::TreeObserver observer(tree);` 收集每个节点的转移/成功/失败/跳过次数，
  用 `observer.getStatistics("fullPath")` 或 UID 取值，适合断言测试。
- 节点唯一标识：`UID()`（深度优先编号）与 `fullPath()`（如 `mysub/action_subA`）。
- `BT::printTreeRecursively(tree.rootNode())` 打印结构。
- Groot2：`writeTreeNodesModelXML(factory)` 导出模型；`BT::Groot2Publisher publisher(tree);`
  连实时状态（需编译时开 `BTCPP_GROOT_INTERFACE`，实时可视化只有 PRO 版）。
  自定义类型要在 Groot2 显示，需 `#include "behaviortree_cpp/json_export.h"` +
  `BT_JSON_CONVERTER(T, var){ add_field(...); }` + `BT::RegisterJsonDefinition<T>();`。
