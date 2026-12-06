# 04 · 内置节点字典

> 原文：`docs/nodes-library/` 下七个页面。节点库当字典查，不必通读。
> 完整列表以 `include/behaviortree_cpp` 源码为准，这里收录文档明确描述的节点。

## 控制节点：Sequence 家族

共同语义：第一个子节点 tick 前，节点自身先变 RUNNING；子节点 SUCCESS 则继续；
最后一个成功则整体 SUCCESS。

| 类型 | 子节点 FAILURE 时 | 子节点 RUNNING 时 | 子节点间让出执行权 |
|---|:---:|:---:|:---:|
| `Sequence` | 整体重启 | 继续 tick 同一子节点 | 否 |
| `AsyncSequence` | 整体重启 | 继续 tick 同一子节点 | **是** |
| `ReactiveSequence` | 整体重启 | **从第一个子节点重启** | 否 |
| `SequenceWithMemory` | 继续 tick 同一子节点 | 继续 tick 同一子节点 | 否 |

- "重启"= 下次 tick 从第一个子节点开始；"继续"= 跳过已成功的兄弟，接着 tick 当前节点。
- `ReactiveSequence`：每次 tick 都从头检查所有子节点，条件变假会 **halt** 正在 RUNNING 的后续子节点。
  适合"边跑边监控"；注意异步子节点可能被过于频繁地 tick。
- `SequenceWithMemory`：已成功的子节点不再 tick。适合"每个点只需访问一次"的巡逻/流程。
- `AsyncSequence`：每个子节点成功后返回 RUNNING 并唤醒父节点，让 Reactive 父级在步骤之间
  重新评估条件。用于 `ReactiveSequence` 里需要"步骤间可打断"的同步动作链。

```xml
<ReactiveSequence>
  <IsEnemyVisible/>
  <AsyncSequence>
    <AimWeapon/><FireWeapon/><ReloadWeapon/>
  </AsyncSequence>
</ReactiveSequence>
<!-- 敌人消失时，AimWeapon 成功后、FireWeapon 开始前即可打断 -->
```

## 控制节点：Fallback 家族（Selector / Priority）

共同语义：子节点 FAILURE 则试下一个；任一 SUCCESS 则整体 SUCCESS；全部 FAILURE 则整体 FAILURE。

| 类型 | 子节点 RUNNING 时 | 子节点间让出执行权 |
|---|:---:|:---:|
| `Fallback` | 继续 tick 同一子节点 | 否 |
| `AsyncFallback` | 继续 tick 同一子节点 | **是** |
| `ReactiveFallback` | **从第一个子节点重启** | 否 |

`ReactiveFallback` 用于"前面的条件一旦由 FAILURE 变 SUCCESS，就打断后面正在跑的动作"。

## Parallel（并行，但不是多线程）

所有子节点在同一次 tick 里顺序执行；多个子节点可同时处于 RUNNING。

### Parallel

| 端口 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `success_count` | int | -1 | 多少个子节点成功即返回 SUCCESS；`-1` = 子节点总数 |
| `failure_count` | int | 1 | 多少个子节点失败即返回 FAILURE |

达到任一阈值即返回，**并 halt 其余仍在 RUNNING 的子节点**。支持负数索引（`-1` = 总数）。
默认 `(-1, 1)`：全成功才成功，任一失败立即失败。

### ParallelAll

| 端口 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `max_failures` | int | 1 | 失败数 **小于** 它返回 SUCCESS；**大于等于**返回 FAILURE；`-1` = 永远成功 |

与 Parallel 的区别：**永远跑完所有子节点**，不会提前 halt。适合"所有副作用都必须发生"的场景。

## 条件控制节点

### IfThenElse

- 恰好 2 或 3 个子节点：条件、then、else（可选）。
- **非反应式**：条件只求值一次；then/else 进入 RUNNING 后不再复查。
- 只有 2 个子节点且条件 FAILURE → 整体 FAILURE。

### WhileDoElse

- 恰好 2 或 3 个子节点：条件、do、else（可选）。
- **反应式**：每次 tick 都求值条件；分支切换时 halt 正在 RUNNING 的子节点。

| 特性 | IfThenElse | WhileDoElse |
|---|---|---|
| 复查条件 | 否 | 每次 tick |
| 条件变化时 halt | 不适用 | 是 |
| 场景 | 一次性分支 | 持续监控 |

## Switch2..Switch6

相当于 `switch` 语句，按黑板变量选子节点。

- 必须有 **N + 1** 个子节点：N 个 case + 最后一个 default。
- 端口：`variable`（string），`case_1`..`case_N`（string）。
- 按顺序比较，第一个匹配的 case 执行；都不匹配执行最后一个。
- 支持字符串、整数、浮点；注册过的 `ScriptingEnumsRegistry` 枚举值也可比较。
- 已匹配子节点 RUNNING 时若 `variable` 变化，**先 halt 旧子节点**再执行新分支。

```xml
<Switch3 variable="{robot_state}" case_1="IDLE" case_2="WORKING" case_3="ERROR">
  <HandleIdle/><HandleWorking/><HandleError/>
  <HandleUnknown/>   <!-- default -->
</Switch3>
```

## Finally（4.11 新增）

等价 `try/finally`：tick 第一个子节点（main），完成后 tick 第二个（cleanup）。
**恰好 2 个子节点**，加载期检查。

| 端口 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `halt_timeout_msec` | unsigned | 0 | 被 halt 时给 cleanup 多长时间收尾 |

执行与返回：

- main RUNNING → Finally RUNNING；main 结束 → tick cleanup；cleanup RUNNING → Finally 仍 RUNNING。
- cleanup 完成 → 返回 main 的状态；cleanup 失败 → FAILURE。
- main 第一次 tick 就 SKIPPED → 不执行 cleanup，返回 SKIPPED；
  main 曾在 RUNNING 后被跳过 → 执行 cleanup，返回 SKIPPED（或 cleanup 失败的 FAILURE）。
- main 抛异常 → halt main、执行 cleanup、完成后**重新抛出**异常。
- cleanup 抛异常 → 覆盖 main 的结果/异常。

halt 行为：

- `halt_timeout_msec <= 10`（默认）：cleanup 只 tick 一次；异步 cleanup 会先 `onStart()` 再立刻 `onHalted()`。
- `> 10`：每次 tick 一次、每 10 ms 再 tick，直到完成或超时；超时则 halt。
- **这个循环会阻塞发起 halt 的节点**（如 ReactiveSequence），期间整棵树都不 tick；
  嵌套 Finally 的超时会累加。保持很短。
- 只有"从 tick 它的同一线程发起 halt"才走循环；其他线程的 halt 只给 cleanup 一次 tick，并往 stderr 打提示。
- `halt()` 不抛异常；cleanup 失败/异常/超时只打印到 stderr。

## 装饰器

| 装饰器 | 语义 | 端口 |
|---|---|---|
| `Inverter` | 子节点 SUCCESS→FAILURE，FAILURE→SUCCESS；RUNNING 透传 | — |
| `ForceSuccess` | 子节点非 RUNNING 时一律 SUCCESS | — |
| `ForceFailure` | 子节点非 RUNNING 时一律 FAILURE | — |
| `Repeat` | 子节点成功则重复，最多 N 次 | `num_cycles`（int，必填；`-1` 无限） |
| `RetryUntilSuccessful` | 子节点失败则重试，最多 N 次 | `num_attempts`（int，必填；`-1` 无限） |
| `KeepRunningUntilFailure` | 子节点 FAILURE→FAILURE；SUCCESS/RUNNING→RUNNING | — |
| `Delay` | 等 `delay_msec` 后再 tick 子节点 | `delay_msec` |
| `Timeout` | 子节点 RUNNING 超过 `msec` → halt 并返回 FAILURE | `msec`（unsigned，必填） |
| `RunOnce` | 只执行一次；之后按 `then_skip` 跳过或固定返回上次结果 | `then_skip`（bool，默认 true） |
| `Precondition` | 条件通过才 tick 子节点 | `if`（必填）、`else`（NodeStatus，默认 FAILURE） |
| `SubTree` | 引用另一棵树 | 由子树端口决定 |

细节：

- `Repeat`：子节点 RUNNING 不计数；SKIPPED 会重置子节点但不计数。
- `RetryUntilSuccessful`：RUNNING 不计数；SKIPPED 重置子节点并返回 SKIPPED。
  旧拼写 `RetryUntilSuccesful`（少一个 s）仍兼容，新树别用。
- `Delay` 与 `Timeout` 是相反关系：Delay 在 tick 子节点**之前**等，Timeout 在子节点**过慢**时打断。
- `Timeout` 从**另一个线程**发起 halt，因此与 `Finally` 的 cleanup 循环交互时只给一次 tick。
- `Repeat` + `RetryUntilSuccessful` 组合可实现"每轮带超时的重试"，见 [07](07-pitfalls-recipes.md)。

### 需要手动注册的装饰器

- `ConsumeQueue<T>`：从黑板的队列里消费一个元素，空队列返回 SUCCESS。
  `factory.registerNodeType<ConsumeQueue<Pose2D>>("ConsumeQueue");`
- `SimpleDecoratorNode`：`factory.registerSimpleDecorator("ID", fn, ports)`，
  `fn` 签名 `NodeStatus(NodeStatus, TreeNode&)`，`ports` 为 `PortsList`。

## 内置叶子节点

| 节点 | 用途 |
|---|---|
| `AlwaysSuccess` / `AlwaysFailure` | 测试、占位 |
| `Script` | 执行脚本，永远 SUCCESS |
| `ScriptCondition` | 执行脚本并转成 SUCCESS/FAILURE，供 ReactiveSequence 做每 tick 条件 |
| `TestNode` | 测试用，可配置返回值/异步延迟/后置脚本（见替换规则） |
| `SubTree` | 非叶子，但常与叶子一起用 |

> 未在离线文档中单列的节点（如 `Sleep`、`Wait` 等）以源码 `include/behaviortree_cpp/` 为准。

## 选型速查

| 场景 | 选择 |
|---|---|
| 固定流程，失败即整体失败 | `Sequence` |
| 流程里每步只做一次，失败后续跑 | `SequenceWithMemory` |
| 边执行边监控前置条件 | `ReactiveSequence` |
| 步骤之间要能被父级打断 | `AsyncSequence` |
| 备选方案 | `Fallback` |
| 条件一旦成立就打断备选 | `ReactiveFallback` |
| 多任务同时进行、N 个成功即可 | `Parallel` |
| 所有任务都必须尝试完 | `ParallelAll` |
| 一次性分支 | `IfThenElse` |
| 持续监控并切换 | `WhileDoElse` |
| 按状态/枚举多路分支 | `SwitchN` |
| 无论如何都要收尾 | `Finally` |
| 失败重试 | `RetryUntilSuccessful` |
| 防止卡死 | `Timeout` + [05](05-async-halt-threading.md) |
