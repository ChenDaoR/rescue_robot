# 07 · 排错表与常用配方

> 原文：`docs/tutorial-basics/tutorial_15_replace_rules.md`、`guides/pre_post_conditions.md`、
> `tutorial-advanced/tutorial_13_blackboard_reference.md`、`migration.md`，
> 以及 `快速上手指南.md` 第 7 节的坑表。

## 排错表

| 现象 | 原因 / 解法 |
|---|---|
| `createTreeFromFile` 抛 `... not registered` | XML 节点名与 `registerNodeType<T>("ID")` 不一致，或漏注册 |
| 编译报 `no matching constructor` | 有端口的节点必须写 `(const std::string&, const BT::NodeConfig&)` |
| 建树时抛类型异常 | 端口声明类型与黑板实际类型不一致（含子树重映射后） |
| `getInput` 永远拿到旧值 | 在构造函数里调用了；移到 `tick()`/`onStart()` |
| 输入端口读不到 | 上游还没写、键名写错、子树没重映射、默认值没设 |
| 端口名注册时报错 | 4.8.4+ 命名规则：不能含 `.`、空白等；不能叫 `name`/`ID`；不能以数字开头 |
| 脚本 `=` 抛异常 | `=` 要求条目已存在；创建新条目用 `:=` |
| 脚本布尔不生效 | 只认小写 `true`/`false`；或值与比较类型不符 |
| 枚举值取不到 | `magic_enum` 默认范围 `[-128,128]`；用 `registerScriptingEnum("X", n)` 兜底 |
| `_skipIf` 只生效一次 | 设计如此：只有 `_while` 每 tick 求值 |
| 条件变假但动作没停 | 用了 `_successIf`（一次性）；要用 `_while` 或 `ReactiveSequence` |
| `Precondition else="RUNNING"` 卡住 | 它在等条件变真，属预期；确认条件会变化 |
| 同步子节点让整段不可打断 | 用 `AsyncSequence` / `AsyncFallback`，或把动作改成异步 |
| 树永远 RUNNING | 见 [05](05-async-halt-threading.md) 死循环排查 |
| 回调里 sleep 卡住整棵树 | `tick()` 内禁止长阻塞；改 `StatefulActionNode` |
| halt 后动作还在跑 | `onHalted()` 没真正取消/发零速；必须幂等且快 |
| 重试时多个动作叠加 | 同上；旧动作未停就开始新动作 |
| `Parallel` 不并行 | 它只是并发 RUNNING，不是多线程 |
| `Parallel` 永远不结束 | `success_count` 大于实际子节点数，或子节点卡 RUNNING |
| 子树端口读到空 | 每个子树有自己的黑板；忘了重映射/`_autoremap`/默认值 |
| `_autoremap` 把不该共享的也共享了 | 私有条目用 `_` 开头 |
| `Duplicate SubTree path detected` | 同一棵树里两个 `<SubTree>` 用了相同 `name` |
| 注册节点 `Finally` 报重复 | 4.11 起 `Finally` 是内置 ID；换名 |
| 4.11 升级后加载报错 | 新保留名、非法 ID、ReactiveSequence 混多个异步子节点、超范围 JSON 整数等 |
| `RetryUntilSuccesful` 警告 | 旧拼写兼容但已弃用；新树用 `RetryUntilSuccessful` |
| 自定义叶子返回了 SKIPPED | SKIPPED 只属于前置条件；叶子应返回 SUCCESS/FAILURE/RUNNING |
| 大量数据每 tick 拷贝 | 用 `shared_ptr` 端口或 `getLockedPortContent()` |
| Groot2 看不到自定义类型 | 缺 `BT_JSON_CONVERTER` + `RegisterJsonDefinition<T>()` |
| Groot2 连不上 | 编译时没开 `BTCPP_GROOT_INTERFACE`；实时可视化需 PRO 版 |

## 配方

### 1. 重试 + 单次超时

```xml
<RetryUntilSuccessful num_attempts="3">
  <Timeout msec="5000">
    <MoveToGoal goal="{target}"/>
  </Timeout>
</RetryUntilSuccessful>
```

前提：`MoveToGoal::onHalted()` 真的能停住。否则第二次尝试会叠加。

### 2. 备选策略（Fallback）

```xml
<Fallback>
  <Sequence><IsDoorOpen/><PassThroughDoor/></Sequence>
  <Sequence><OpenDoor/><PassThroughDoor/></Sequence>
  <Sequence>
    <RetryUntilSuccessful num_attempts="5"><PickLock/></RetryUntilSuccessful>
    <PassThroughDoor/>
  </Sequence>
  <Sequence><SmashDoor/><PassThroughDoor/></Sequence>
</Fallback>
```

### 3. 等待 / 中止的三种条件

| 目标 | 写法 |
|---|---|
| 条件为真再开始 | `<Precondition if="c" else="RUNNING"><Child/></Precondition>` |
| 条件变假就中止，结果 SKIPPED | `<Child _while="c"/>` |
| 条件变假就中止，结果 FAILURE | `<ReactiveSequence><ScriptCondition code="c"/><Child/></ReactiveSequence>` |

### 4. 错误码分支

```xml
<MoveBase goal="{target}" rc="{error_code}"
          _onSuccess="error_code:=0"
          _onFailure="error_code:=1"/>
<Fallback>
  <Sequence><ScriptCondition code="error_code==0"/><NextStep/></Sequence>
  <Sequence><ScriptCondition code="error_code==1"/><Recover/></Sequence>
  <RecoverGeneric/>
</Fallback>
```

### 5. 状态机（Switch）

```xml
<Switch4 variable="{mission_state}"
         case_1="IDLE" case_2="SEARCH" case_3="RESCUE" case_4="RETURN">
  <Idle/> <SearchArea/> <DoRescue/> <ReturnHome/>
  <SafeStop/>
</Switch4>
```

状态由各分支的 `_onSuccess="mission_state:=..."` 推进；未知状态走 default。

### 6. 保证收尾（Finally）

```xml
<Finally>
  <Sequence>
    <EnableMotors/>
    <MoveToGoal goal="{target}"/>
  </Sequence>
  <DisableMotors/>
</Finally>
```

清理分支在主分支成功、失败、抛异常、被 halt 时都会执行。
`halt_timeout_msec` 默认 0 足够同步清理；异步清理放宽到几十毫秒即可，别设大。

### 7. 边跑边监控（ReactiveSequence）

```xml
<ReactiveSequence>
  <IsVehicleOnline/>
  <IsNotEstopped/>
  <MoveToGoal goal="{target}"/>
</ReactiveSequence>
```

任一条件失败 → halt `MoveToGoal` → 整体 FAILURE。这是本项目最推荐的根节点形态。

### 8. 一次性流程 + 持续监控

```xml
<ReactiveSequence>
  <IsBatteryOK/>
  <SequenceWithMemory>
    <GoTo location="A"/>
    <GoTo location="B"/>
    <GoTo location="C"/>
  </SequenceWithMemory>
</ReactiveSequence>
```

`SequenceWithMemory` 保证 A/B/C 各访问一次；电池条件每 tick 检查。

### 9. 并行任务（Parallel）

```xml
<Parallel success_count="2" failure_count="1">
  <BlinkLed/>
  <MonitorTemperature/>
  <DriveForward/>
</Parallel>
```

注意：子节点仍顺序 tick；只有内部异步的节点才真正同时推进。
任一失败立即整体 FAILURE 并 halt 其余。

### 10. Mock / 单元测试

```cpp
BT::BehaviorTreeFactory factory;
// ... 注册真实节点 ...
factory.addSubstitutionRule("mysub/action_*", "DummyAction");
factory.addSubstitutionRule("talk", "TestSaySomething");

BT::TestNodeConfig cfg;
cfg.async_delay  = std::chrono::milliseconds(2000);
cfg.post_script  = "msg:='substituted'";
factory.addSubstitutionRule("last_action", cfg);

factory.registerBehaviorTreeFromText(xml);
auto tree = factory.createTree("MainTree");

BT::TreeObserver observer(tree);
tree.tickWhileRunning();
assert(observer.getStatistics("last_action").success_count > 0);
```

也可以用 JSON 配置规则：`factory.loadSubstitutionRuleFromJSON(json_text);`
`fullPath` 通配符匹配，见 [01](01-core-model.md) 的 `fullPath()`。

### 11. 参数放哪

| 参数 | 放哪 |
|---|---|
| 设备名、话题名、固定阈值（部署期不变） | 构造参数 / ROS 参数服务器 |
| 运行期会变、要跨节点传递 | 端口 + 黑板 |
| 单实例特殊配置 | `initialize()` + `applyVisitor` |
| 想让 XML 作者能改 | 端口默认值 |

### 12. 全局世界模型

```cpp
auto global_bb  = BT::Blackboard::create();
auto tree_bb    = BT::Blackboard::create(global_bb);
auto tree       = factory.createTree("MainTree", tree_bb);
global_bb->set("vehicle_online", true);
```

```xml
<Guard _onlyIf="@vehicle_online"/>
<SaySomething message="{@mission_name}"/>
```

回调线程写、BT 线程读时自行加锁；单线程 `ros::spin` 无需。

## 调试顺序

1. `createTree*` 能过 → 注册名、端口类型、子树引用都对了。
2. `printTreeRecursively(tree.rootNode())` → 结构符合预期。
3. 用 `AlwaysSuccess`/`TestNode` 替换真实动作 → 逻辑通。
4. `TreeObserver` 看每个节点实际被 tick 的次数与结果。
5. Groot2 看运行轨迹与黑板值。
6. 最后才接真实 ROS 话题/串口。
