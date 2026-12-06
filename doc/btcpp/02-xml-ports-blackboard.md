# 02 · XML、端口与黑板

> 原文：`docs/learn-the-basics/xml_format.md`、`tutorial_02_basic_ports.md`、
> `tutorial_03_generic_ports.md`、`tutorial_05_subtrees.md`、`tutorial_06_subtree_ports.md`、
> `tutorial_07_multiple_xml.md`、`tutorial_12_default_ports.md`、`tutorial_13_blackboard_reference.md`、
> `tutorial_14_subtree_model.md`、`tutorial_16_global_blackboard.md`、
> `docs/guides/ports_vs_blackboard.md`

## XML 骨架

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="MainTree">
    <Sequence name="root_sequence">
      <SaySomething name="hello" message="Hello"/>
      <SubTree ID="GraspObject"/>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="GraspObject">
    <Sequence>
      <OpenGripper/>
      <ApproachObject/>
      <CloseGripper/>
    </Sequence>
  </BehaviorTree>

  <TreeNodesModel>
    <Action ID="SaySomething">
      <input_port name="message" type="std::string"/>
    </Action>
  </TreeNodesModel>
</root>
```

规则：

- `<root>` 必须有 `BTCPP_format="4"`，可含 1..N 个 `<BehaviorTree ID="...">`。
- 4.11 生成的 XML 还会带 `BTCPP_version="4.11"`，仅给 Groot2 等工具参考，解析器不读，可省略。
- 每个节点一个标签；**标签名 = 工厂里的注册 ID**；`name` 是实例名（可选，不要求唯一）。
- 子节点数：Control 1..N；Decorator/SubTree 恰好 1；Action/Condition 0。
- 紧凑写法 `<SaySomething message="Hi"/>` 与显式写法
  `<Action ID="SaySomething" message="Hi"/>` 等价；Groot2 需要 `<TreeNodesModel>` 才认识自定义节点。
  统一用 `<TreeNodesModel>`（`xml_format.md` 里出现过 `<TreeNodeModel>` 的写法，工具与其余页面均为复数）。

### 命名校验（4.8.4 起收紧，4.11 再加保留名）

- 树/节点 ID、端口名不得含空白、控制字符和 `< > & " ' / \ : * ? | .`。
- `Root` 不能作为 ID；C++ 端口名必须以字母开头，且不能叫 `name` / `ID`。
- 同一棵树内两个 `<SubTree>` 不能同名（即使父节点不同），否则 `Duplicate SubTree path detected`。
- 4.11 保留：节点 ID `Finally`；前置条件名 `_onlyIf`、`_onStart`。
- 写法：`Navigate.Main` → `Navigate_Main`。

### 多文件与 include

```xml
<root BTCPP_format="4">
  <include path="./subtree_A.xml"/>          <!-- 相对当前文件 -->
  <include ros_pkg="rescue_control" path="bt/subtree_A.xml"/>  <!-- ROS 包内 -->
  <BehaviorTree ID="MainTree"> ... </BehaviorTree>
</root>
```

也可以手动 `factory.registerBehaviorTreeFromFile()` 逐个加载，再 `factory.createTree("MainTree")`。
子树在实例化时自动组装。

### XML 静态校验（4.11）

```bash
bt4_generate_xsd > btcpp4.xsd
xmllint --noout --schema btcpp4.xsd my_tree.xml
bt4_generate_schematron > btcpp4.sch
```

- XSD 查结构与内置节点属性，接受任意自定义节点；`writeTreeXSD(factory)` 不带第二参数则只接受
  已注册节点（严格模式）。
- Schematron 查交叉引用：自定义节点是否在 `<TreeNodesModel>`、`<SubTree ID>` 是否存在、
  `main_tree_to_execute` 是否为有效树。C++ 端对应 `writeTreeSchematron(factory)`。
- 仓库自带 `tools/validate_xml.py`。

## 端口（Ports）

端口是节点读写黑板的**声明式接口**，也是 Groot2 和类型检查的依据。

| 端口 | 声明 | 节点侧 |
|---|---|---|
| 输入 | `InputPort<T>("name")` | `getInput<T>("name")` → `Expected<T>`；或 `getInput("name", out)` → bool |
| 输出 | `OutputPort<T>("name")` | `setOutput("name", value)` |
| 双向 | `BidirectionalPort<T>("name")` | 通常配 `getLockedPortContent()` |

```cpp
class SaySomething : public BT::SyncActionNode
{
public:
  SaySomething(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("message") };
  }

  BT::NodeStatus tick() override
  {
    auto msg = getInput<std::string>("message");
    if (!msg) throw BT::RuntimeError("missing required input [message]: ", msg.error());
    std::cout << "Robot says: " << msg.value() << std::endl;
    return BT::NodeStatus::SUCCESS;
  }
};
```

三条硬规则：

1. 有端口的节点，构造函数签名必须是 `(const std::string&, const BT::NodeConfig&)`。
2. `getInput()` 必须写在 `tick()` / `onStart()` 里，**不要**写在构造函数里——黑板运行期会变。
3. 声明类型必须和黑板里的实际类型一致，否则 `createTree*` 直接抛异常。

### XML 侧的三种取值

| 写法 | 含义 |
|---|---|
| `message="hello"` | 字面量 |
| `message="{greetings}"` | 指向黑板条目 `greetings` |
| `message="{=}"` | 指向与端口同名的黑板条目（仅默认值时使用） |
| `message="{@value}"` | 顶层/全局黑板（4.6+，见下） |

### 默认值（4.5.2+）

```cpp
static BT::PortsList providedPorts()
{
  return {
    BT::InputPort<Point2D>("input"),                                   // 必填
    BT::InputPort<Point2D>("pointA", Point2D{1, 2}, "desc"),           // 默认对象
    BT::InputPort<Point2D>("pointB", "3,4", "desc"),                   // 默认字符串，走 convertFromString
    BT::InputPort<Point2D>("pointC", "{point}", "desc"),               // 默认指向某个黑板条目
    BT::InputPort<Point2D>("pointD", "{=}", "desc"),                   // 默认指向同名条目
    BT::OutputPort<Point2D>("result", "{target}", "desc")              // 输出只能指向黑板条目
  };
}
```

## 自定义类型

需要 `BT::convertFromString<T>(StringView)` 特化；库已内置 `int/long/double/bool/NodeStatus`
等常见类型。`StringView` 兼容 `std::string` 与 `const char*`，可用库里的 `splitString`。

```cpp
namespace BT {
template <> inline Position2D convertFromString(StringView str)
{
  auto parts = splitString(str, ';');
  if (parts.size() != 2) throw RuntimeError("invalid input");
  return { convertFromString<double>(parts[0]), convertFromString<double>(parts[1]) };
}
} // namespace BT
```

`Script` 节点写字符串到黑板时也会走这个转换：`<Script code="goal:='1;2'"/>`。

## 黑板（Blackboard）

- 每棵树、每个 SubTree 各自一个黑板，父子关系与树结构一致；子树的黑板条目默认**不共享**。
- 端口用同一个 key 相连：`<ThinkWhatToSay text="{the_answer}"/>` 写，
  `<SaySomething message="{the_answer}"/>` 读。
- 直接 `config().blackboard->get/set` 是反模式：名字硬编码、无法重映射、子树里行为不可预期、
  `convertFromString` 不生效、工厂/工具无法检查数据流。**用端口。**
  例外：全局世界模型（见下）与真的越界的单例。

### 子树重映射

```xml
<SubTree ID="MoveRobot" target="{move_goal}" result="{move_result}"/>
```

- 每个子树有自己的黑板，端口名与父树的条目通过属性重映射。
- 同一子树多处复用时，可在 `<TreeNodesModel>` 里声明默认重映射：

```xml
<TreeNodesModel>
  <SubTree ID="MoveRobot">
    <input_port  name="target" default="{move_goal}"/>
    <input_port  name="frame"  default="world"/>
    <output_port name="result" default="{error_code}"/>
  </SubTree>
</TreeNodesModel>
```

之后 `<SubTree ID="MoveRobot" frame="map"/>` 只覆盖需要改的一项。

- `_autoremap="true"`：子树端口与父树条目**同名**时自动连接。
  名字以下划线 `_` 开头的条目不会自动重映射，可当作子树私有变量。

```xml
<SubTree ID="MoveRobot" _autoremap="true" frame="world"/>
```

## 全局黑板（4.6+）

```cpp
auto global_bb  = BT::Blackboard::create();
auto maintree_bb = BT::Blackboard::create(global_bb);   // 顶层黑板
auto tree = factory.createTree("MainTree", maintree_bb);

global_bb->set("value", 42);
auto v = global_bb->get<int>("value");
```

- 树内通过 `{@value}` 访问顶层黑板，无需逐层重映射；脚本里也支持 `@value`。
- 主循环里直接读写 `global_bb` 时**不加** `@`。
- 适合：机器人全局状态、外部（ROS 回调）写入的世界模型、单例对象。
  不适合：普通节点间传参。

## 零拷贝与线程安全

默认 `getInput`/`setOutput` 是**值语义**（拷贝）。大对象有两种做法：

1. 端口类型用 `std::shared_ptr<T>`：拷贝的是指针，简单但**不线程安全**。
2. 推荐（4.5.1+）：端口用裸类型，访问时加锁：

```cpp
BT::PortsList providedPorts() { return { BT::InputPort<Pointcloud>("cloud") }; }

if (auto any_locked = getLockedPortContent("cloud"))
{
  if (any_locked->empty())
    any_locked.assign(my_initial_pointcloud);        // 首次初始化
  else if (auto* cloud = any_locked->castPtr<Pointcloud>())
    /* 在 any_locked 生命周期内持锁，直接改 cloud */ ;
}
```

锁在 `any_locked` 析构时释放。不要跨锁访问黑板、不要在锁内 tick 其他节点。

## 输入端口订阅（4.11）

```cpp
class TopicListener : public BT::SyncActionNode
{
public:
  TopicListener(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {
    sub_ = subscribeToInputPort("topic", [this] {
      if (auto t = getInput<std::string>("topic")) configureSubscription(t.value());
    });
  }
  static BT::PortsList providedPorts() { return { BT::InputPort<std::string>("topic") }; }
  BT::NodeStatus tick() override;
private:
  void configureSubscription(const std::string&);
  BT::Blackboard::EntryUpdatedSubscriber sub_;
};
```

- 回调在**写黑板的那条线程**里同步执行，每写一次都触发（即使值没变）。
- 订阅时不会立刻回调，初始值仍用 `getInput` 读。
- 端口是常量（如 `topic="chatter"`）时返回空句柄；端口没值或是纯输出口会抛 `LogicError`。
- 通过 `getAnyLocked()` 原地改值后，需 `Blackboard::notifyEntryUpdated()`。
- 销毁节点前先停写者；句柄析构不会等待正在执行的回调。

## 数据流自检清单

- [ ] 每个 `getInput` 的 key 在 `providedPorts()` 里有声明。
- [ ] 生产者的类型 = 消费者的类型（含 SubTree 重映射后的类型）。
- [ ] 先读写顺序：消费者不会在生产者写入前 tick（Sequence 顺序或默认值兜底）。
- [ ] 子树端口已重映射，或用 `_autoremap`，或已在 `TreeNodesModel` 里给默认值。
- [ ] 没有在构造函数里 `getInput`。
- [ ] 大对象没有走值拷贝。
