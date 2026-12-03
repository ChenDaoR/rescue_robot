# 05 · 异步动作、halt 与线程

> 原文：`docs/guides/asynchronous_nodes.md`、`docs/tutorial-basics/tutorial_04_sequence.md`、
> `docs/guides/ports_vs_blackboard.md`、`nodes-library/FinallyNode.md`（halt 部分）

## 并发 vs 并行

- BT.CPP 的执行器是**单线程**的，所有 `tick()` 顺序执行。
- `RUNNING` 提供了"并发"：动作先返回，树继续干别的，之后反复 tick 它检查进度。
- `Parallel` 节点也不是多线程。
- 真正的并行只能来自节点内部（自建线程、ROS 回调、actionlib），代价是线程安全与 halt 责任。

因此：**长耗时动作的正确写法是返回 RUNNING，而不是在 `tick()` 里 sleep。**

## StatefulActionNode（首选）

把异步动作拆成三个回调：

| 回调 | 调用时机 | 要求 |
|---|---|---|
| `onStart()` | 节点从 IDLE 开始 | 发请求；可立即 SUCCESS/FAILURE，或 RUNNING |
| `onRunning()` | 上一次返回 RUNNING 后每次 tick | 快速返回当前状态；**不要阻塞** |
| `onHalted()` | 被父节点中止 | 尽快停止外部动作、清理资源 |

```cpp
class MoveBase : public BT::StatefulActionNode
{
public:
  MoveBase(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() { return { BT::InputPort<Pose2D>("goal") }; }

  BT::NodeStatus onStart() override
  {
    if (!getInput("goal", goal_)) throw BT::RuntimeError("missing input [goal]");
    sendRequest(goal_);                       // 非阻塞
    deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (done_)      return BT::NodeStatus::SUCCESS;
    if (failed_)    return BT::NodeStatus::FAILURE;
    if (now() > deadline_) return BT::NodeStatus::FAILURE;
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { cancelRequest(); }

private:
  Pose2D goal_{};
  bool done_ = false, failed_ = false;
  std::chrono::steady_clock::time_point deadline_{};
};
```

配套主循环（自己控制节奏时）：

```cpp
auto status = tree.tickOnce();
while (status == BT::NodeStatus::RUNNING)
{
  tree.sleep(std::chrono::milliseconds(50));   // 用 tree.sleep，可被节点事件唤醒
  status = tree.tickOnce();
}
```

`tickWhileRunning()` 内部自带循环，适合无外部主循环的脚本；ROS 节点里一般用
`tickOnce()` + 定时器，见 [06](06-ros1-rescue-integration.md)。

## halt 的三个原则

1. **必须能停**：`onHalted()` 里取消请求、发零速、置标志位，不能只是打印日志。
2. **必须快**：父节点（ReactiveSequence/Timeout/Switch）等不起；不要在 `onHalted()` 里阻塞等待。
3. **必须幂等**：同一节点可能被反复 halt/重启（Retry、Repeat、ReactiveSequence 每 tick）。

`halt()` 由父节点向下传播。不实现或实现得太慢，会造成：
动作在后台继续跑、状态与树不一致、重试时叠加多个动作。

## 不要用 tick() 里阻塞的"伪异步"

```cpp
// 错误：冻住整棵树，而且 halt 无法中断 sleep
BT::NodeStatus tick() override
{
  std::this_thread::sleep_for(std::chrono::milliseconds(msec));
  return BT::NodeStatus::SUCCESS;
}
```

## ThreadedAction 的坑

`ThreadedAction`（3.8 里的 `AsyncActionNode`）会为 `tick()` 开线程，但：

- 线程**不会**被 `halt()` 杀掉，必须在循环里轮询 `isHaltRequested()`；
- 黑板并发访问变复杂；
- **前后置条件会被忽略**（`_skipIf`、`_onStart`、`_onSuccess` 等都不生效）。

正确姿势（原文示例）：

```cpp
BT::NodeStatus tick() override
{
  const auto deadline = now() + milliseconds(msec);
  while (!isHaltRequested() && now() < deadline)
    std::this_thread::sleep_for(milliseconds(1));
  return BT::NodeStatus::SUCCESS;
}
```

默认建议：**先用 StatefulActionNode；确实需要并行计算再考虑线程，并优先把计算放进
独立服务/进程（ROS actionlib），让节点只做非阻塞客户端。**

## 请求-应答模式的推荐结构

```
onStart()   -> 发送异步请求，记下请求 id/序号，返回 RUNNING
onRunning() -> 回调/订阅已把结果写入成员或黑板，检查后返回 SUCCESS/FAILURE
onHalted()  -> 发送取消/急停，清空待处理结果
```

关键：结果由外部回调写入，`onRunning()` 只读不阻塞。若用 ROS 1 的同步服务调用，
它本身会阻塞，只能用于"毫秒级"服务，或者放进线程/actionlib。

## 唤醒机制

- `Tree::sleep(ms)` 会被节点状态变化打断，避免"有事件但还在睡"的固定延迟。
- 节点内部检测到变化时可调用 `emitStateChanged()`（tutorial 04）/
  `emitWakeUpSignal`（migration 文档）通知执行器。具体名字以头文件为准。
- 适用：事件驱动的机器人逻辑，不想固定 50 ms 轮询。

## 线程安全清单

- [ ] 节点自己的线程只读写自己的成员，或通过 `getLockedPortContent()` 访问黑板。
- [ ] 不在持锁期间调用 `tick`/发布/等待。
- [ ] `shared_ptr` 方式不是线程安全的，异步节点优先用 `getLockedPortContent`。
- [ ] `subscribeToInputPort` 的回调在写者线程执行，回调里不要做重活、不要长时间持锁。
- [ ] 外部线程 halt（`Timeout`、`Tree::haltTree()`）与 `Finally` 的 cleanup 循环交互时，
      cleanup 只得到一次 tick，见 [04](04-nodes-catalog.md) Finally。

## 超时与重试的最小闭环

```xml
<RetryUntilSuccessful num_attempts="3">
  <Timeout msec="5000">
    <MoveToGoal goal="{target}"/>
  </Timeout>
</RetryUntilSuccessful>
```

- 每次尝试最多 5 s，超时后 `Timeout` halt 子节点并返回 FAILURE；
- 最多 3 次，全失败则整体 FAILURE；
- 子节点的 `onHalted()` 必须真的能停住动作，否则下一次尝试会叠加。

## 死循环排查

树永远 RUNNING 时，逐项检查：

1. 某个 `onRunning()` 的完成条件永远不成立（回调没到、序号不匹配、标志位没置）。
2. `ReactiveSequence` 里条件每 tick 成功，但后面的异步子节点每次都被重置。
3. `Repeat num_cycles="-1"` 或 `RetryUntilSuccessful num_attempts="-1"` 无限循环。
4. `Parallel` 的 `success_count` 永远达不到（子节点数变了）。
5. `Finally` 的 cleanup 是异步且 `halt_timeout_msec` 很大，halt 时长时间阻塞。
