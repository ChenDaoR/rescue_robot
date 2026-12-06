# 03 · 脚本语言与前后置条件

> 原文：`docs/guides/scripting.md`、`docs/guides/pre_post_conditions.md`、
> `docs/tutorial-basics/tutorial_09_scripting.md`、`nodes-library/DecoratorNode.md`（Precondition）

## 脚本语言

脚本变量就是黑板条目。内置节点 `Script` 执行一段脚本，**不改变节点状态**（总是 SUCCESS）。

```xml
<Script code=" msg:='hello world' "/>
<Script code=" A:=THE_ANSWER; B:=3.14; color:=RED "/>
```

### 赋值

| 运算符 | 行为 |
|---|---|
| `:=` | 条目不存在则**创建** |
| `=` | 条目必须已存在，否则抛异常 |
| `+= -= *= /=` | 复合赋值（`+` 也支持字符串拼接） |

多条语句用分号分隔：`A:=42; B:=24`。

### 运算符

- 算术：`+ - * /`，支持括号。
- 位运算（值必须能转成整数，否则抛异常）：`| & ^ ~`，支持十六进制 `0x7F`。
- 逻辑/比较：`&& || ! == != < <= > >=`。
- 三元：`cond ? a : b`。
- 布尔：只能小写 `true` / `false`（大小写混写无效），存黑板为 `1` / `0`；
  `val`、`val == true`、`val == 1` 三种判断都合法。

### 枚举

```cpp
enum Color { RED = 1, BLUE = 2, GREEN = 3 };
factory.registerScriptingEnums<Color>();          // magic_enum，默认只覆盖 [-128, 128]
factory.registerScriptingEnum("THE_ANSWER", 42);  // 手动常量，无范围限制
```

枚举在脚本里本质是整数；超出 magic_enum 范围的值会取不到。

### 什么时候不该用脚本

脚本只用于"让树更好读、少写简单 C++ 节点"。分支逻辑一长、要访问 ROS 或复杂类型时，
退回自定义节点。

## 前后置条件

所有节点都支持，**不需要改 C++**。它们本质是给节点附加的脚本。

### 前置条件

| 名称 | 行为 | 求值时机 |
|---|---|---|
| `_failureIf` | 条件为真 → 跳过并返回 FAILURE | 仅 IDLE（一次） |
| `_successIf` | 条件为真 → 跳过并返回 SUCCESS | 仅 IDLE（一次） |
| `_skipIf` | 条件为真 → 跳过 | 仅 IDLE（一次） |
| `_while` | 为假时：IDLE 则跳过；RUNNING 则 halt 并返回 SKIPPED | **每次 tick** |
| `_onlyIf` | 条件为假 → 跳过（= `_skipIf="!cond"`，4.11） | 仅 IDLE（一次） |
| `_onStart` | 不是条件：节点开始前执行脚本（4.11） | 仅 IDLE（一次） |

求值顺序：`_failureIf` → `_successIf` → `_skipIf` → `_while` → `_onlyIf` → `_onStart`；
第一个命中的决定结果。`_onStart` 排最后，所以只有前面都没返回状态时才执行。

要点：

- 除 `_while` 外都**只在 IDLE → 其他状态那一次**求值，节点 RUNNING 期间不复查。
- `_skipIf` 与 `_onlyIf` 同时存在时，两者都必须放行才执行。
- `_onStart` 在**每次从 IDLE 开始**时执行（halt 后、Retry/Repeat 的每一轮、
  ReactiveSequence 里 RUNNING 之前的子节点每 tick 都会重来），不是"每棵树一次"。
- `_onStart` 不影响状态；它写在 `_skipIf` 之后，所以 `_skipIf` 看不到它写入的值。
- `ThreadedAction` 会**忽略**全部前后置条件。

### 后置条件

| 名称 | 触发时机 |
|---|---|
| `_onSuccess` | 返回 SUCCESS |
| `_onFailure` | 返回 FAILURE |
| `_post` | 返回 SUCCESS 或 FAILURE |
| `_onHalted` | RUNNING 时被 halt |

```xml
<MoveBase goal="{target}"
          _onStart="arrived := false"
          _onSuccess="arrived := true; result := OK"
          _onFailure="result := ERROR"/>
```

## 条件分支的四种写法（按需选）

| 需求 | 写法 | 说明 |
|---|---|---|
| 条件满足才执行；不满足就当失败/成功 | `_onlyIf` / `_skipIf` / `_failureIf` / `_successIf` | 只判断一次 |
| 条件不满足时**等待**，满足后执行 | `<Precondition if="cond" else="RUNNING"><Child/></Precondition>` | 未开始时反复检查；子节点 RUNNING 后不再检查 |
| 条件变假时**中止**正在跑的动作 | `Child _while="cond"` | 每次 tick 检查，halt + SKIPPED |
| 同上，但希望表现为 FAILURE | `<ReactiveSequence><ScriptCondition code="cond"/><Child/></ReactiveSequence>` | 条件失败 → halt 子节点 → 整体 FAILURE |

`Precondition` 装饰器：

| 端口 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `if` | string | 必填 | 脚本条件 |
| `else` | NodeStatus | FAILURE | 条件为假时返回的状态 |

注意：子节点一旦返回 RUNNING，`if` 就不再复查（与 `_while` 的区别）。

## 两个官方设计模式

### 错误码分支

BT 只有 SUCCESS/FAILURE，但动作往往需要返回具体原因。做法：输出端口写错误码，
再用前置条件/`Switch` 分支。

```xml
<MoveBase goal="{target}" ret_code="{error_code}"
          _onSuccess="error_code:=0"
          _onFailure="error_code:=1"/>
<Fallback>
  <Sequence>
    <ScriptCondition code="error_code == 0"/>
    <NextStep/>
  </Sequence>
  <Sequence>
    <ScriptCondition code="error_code == 1"/>
    <Recover/>
  </Sequence>
</Fallback>
```

### 状态与声明式树

用黑板里的状态枚举决定分支，可把"当前处于什么阶段"显式化：

```xml
<Switch3 variable="{state}" case_1="DO_LANDING" case_2="LANDED" case_3="ABORT">
  <Land _onSuccess="state := LANDED"/>
  <Idle/>
  <SafeStop/>
</Switch3>
```

好处：同一节点/子树可以搬到树的其他位置而不改逻辑，更"声明式"。
