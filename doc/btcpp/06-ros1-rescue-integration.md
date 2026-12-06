# 06 · ROS 1 / Noetic 落地指南（本项目）

> 官方原文只覆盖 ROS 2（`docs/ros2_integration.md`）。这一页是针对
> `rescue_control`（ROS 1 Noetic / C++ / RK3588）的落地建议，不是上游文档。

## 先确认三个环境事实

| 事实 | 影响 |
|---|---|
| Noetic 的 `rosdep` 只有 `ros-noetic-behaviortree-cpp-v3`（3.8.6） | **不能用**：本库与离线文档都是 4.x，API 不兼容 |
| 官方只维护 `BehaviorTree.ROS2`（`RosActionNode` / `RosServiceNode`） | ROS 1 没有现成封装，叶子节点自己写 |
| BT.CPP 4.11 要求 **C++17** | `rescue_control` 现在 `CMAKE_CXX_STANDARD 14`，新目标必须单独升级 |

ROS 2 的封装思路仍可借鉴：Action/Service 的异步接口天然匹配 `RUNNING` + `halt()`。
ROS 1 里对应的是 **actionlib**（首选）和话题回调（次选）；同步 `ros::service::call` 只适合毫秒级服务。

## 编译安装 BT.CPP 4.11

安装到用户目录，主机和板卡都不需要 root（已验证于 2026-12-02，主机 Ubuntu 20.04 / GCC 9 / CMake 3.16.3）：

```bash
sudo apt install libzmq3-dev libsqlite3-dev    # Groot2 / SQLite 日志；可关掉

# 主机需要代理时：
export https_proxy=http://127.0.0.1:7897
git clone --branch 4.11.0 --depth 1 \
  https://github.com/BehaviorTree/BehaviorTree.CPP.git ~/opt/btcpp-src

cmake -S ~/opt/btcpp-src -B ~/opt/btcpp-build \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=$HOME/opt/btcpp-4.11 \
      -DBTCPP_EXAMPLES=OFF -DBUILD_TESTING=OFF
cmake --build ~/opt/btcpp-build --parallel "$(nproc)"
cmake --install ~/opt/btcpp-build
```

- 不连 Groot2、不需要日志时，加 `-DBTCPP_GROOT_INTERFACE=OFF -DBTCPP_SQLITE_LOGGING=OFF`，
  可省 ZeroMQ/SQLite 依赖（板卡没装这两个 dev 包时用这个）。
- 安装前缀 **`$HOME/opt/btcpp-4.11`**：`rescue_control/CMakeLists.txt` 已默认从
  `$ENV{HOME}/opt/btcpp-4.11` 找包，也可用 `-DBTCPP_PREFIX=/path` 覆盖。
  板卡上 `HOME=/home/cat`，同一套命令与 CMake 配置直接可用。
- **不要**同时 apt 装 v3，避免头文件/库混淆；两者包名不同（`behaviortree_cpp_v3`），但仍建议只用一套。
- 端侧 RK3588（aarch64 / Ubuntu 20.04，GCC 9、CMake 3.16）满足要求，可直接在板上编译；
  也可在主机交叉编译后拷 `~/opt/btcpp-4.11`。

验证：

```bash
source /opt/ros/noetic/setup.bash
source ~/ROS/rescue_robot/devel/setup.bash
rosrun rescue_control bt_smoke_test
# 期望：BehaviorTree.CPP version: 4.11.0 / tree status: SUCCESS
```

替代方案：把源码放 `src/third_party/BehaviorTree.CPP/`，加 `CATKIN_IGNORE`，
在 `CMakeLists.txt` 里 `add_subdirectory()`，链接 `BT::behaviortree_cpp`。
好处是版本随仓库锁定；坏处是每次 `catkin build` 都会编译它。

## catkin 集成（单包，符合项目约定）

`src/rescue_control/CMakeLists.txt` 增加：

```cmake
find_package(behaviortree_cpp REQUIRED)

add_executable(decision_node
  src/decision_node.cpp
  src/bt_nodes/move_action.cpp
  # ...
)
set_target_properties(decision_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_link_libraries(decision_node
  ${catkin_LIBRARIES}
  BT::behaviortree_cpp
)
```

- 用 `set_target_properties(... CXX_STANDARD 17)` 覆盖整包的 14；只给需要 BT 的目标升级，
  避免动其他节点的 ABI/编译选项。
- `CMakeLists.txt` 已把 `$ENV{HOME}/opt/btcpp-4.11` 加入 `CMAKE_PREFIX_PATH`；
  装在别处时用 `catkin build rescue_control --cmake-args -DBTCPP_PREFIX=/path`。
- `package.xml` 加运行依赖（源码安装的库不是 rosdep 包，写注释说明来源即可）。

## 运行时结构

```
ros::NodeHandle / BehaviorTreeFactory / Tree
        │
        ├── ROS 回调（订阅 /vehicle/*、/camera*/detections 等）→ 缓存或全局黑板
        ├── 定时器（建议 20–50 Hz）→ tree.tickOnce()
        └── 叶子节点 → 发布 /decision/*
```

推荐职责划分：

- **决策节点只发 `/decision/*`**，绝不直接开串口；串口协议、重发、超时停车仍由
  `serial_bridge_node` 负责（已有安全兜底）。
- 姿态/检测等输入由订阅回调写入缓存，BT 叶子节点在 tick 时读取；不要在每个叶子节点里
  重复订阅同一话题。
- 主循环两种写法：
  - **单线程（推荐起步）**：`ros::spin()` + `ros::Timer` 回调里 `tree.tickOnce()`。
    所有回调与 tick 同线程，叶子节点访问缓存**不需要锁**。
  - **多线程**：`ros::AsyncSpinner(n)`，tick 放主线程 `ros::Rate` 循环。
    此时共享数据必须用 `std::mutex` 或黑板的 `getLockedPortContent()`；
    `subscribeToInputPort` 的回调在写者线程执行，注意不要做重活。

不要混用：`AsyncSpinner` + "假设单线程"的节点，是最常见的数据竞争来源。

## ROS 1 叶子节点封装模板

### 话题型动作（持续速度、舵机）

用 `StatefulActionNode`；`onRunning()` 里按 tick 频率重发，保证不触发串口桥的 0.2 s 超时。

```cpp
class CmdVelAction : public BT::StatefulActionNode
{
public:
  CmdVelAction(const std::string& name, const BT::NodeConfig& config,
               ros::NodeHandle& nh)
    : BT::StatefulActionNode(name, config)
  {
    pub_ = nh.advertise<geometry_msgs::Twist>("/decision/cmd_vel", 10);
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<double>("linear_x"),
             BT::InputPort<double>("angular_z"),
             BT::InputPort<int>("duration_ms") };
  }

  BT::NodeStatus onStart() override
  {
    getInput("linear_x", vx_);
    getInput("angular_z", wz_);
    int ms = 0; getInput("duration_ms", ms);
    deadline_ = ros::Time::now() + ros::Duration(ms / 1000.0);
    publish();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    publish();                                   // 每次 tick 重发
    return ros::Time::now() >= deadline_ ? BT::NodeStatus::SUCCESS
                                         : BT::NodeStatus::RUNNING;
  }

  void onHalted() override { publishZero(); }

private:
  void publish()     { geometry_msgs::Twist t; t.linear.x = vx_; t.angular.z = wz_; pub_.publish(t); }
  void publishZero() { geometry_msgs::Twist t; pub_.publish(t); }

  ros::Publisher pub_;
  double vx_ = 0, wz_ = 0;
  ros::Time deadline_;
};
```

### 开环定点 / 定时速度（等 MOVE_DONE）

`cmd_move`、`cmd_vel_time` 发出后串口桥进入"动作中"，此期间**屏蔽 `cmd_vel`**。
所以对应动作必须：

1. 记录请求的序号（若桥回传 `seq`）或按 `cmd_type` 匹配；
2. 在 `onRunning()` 里检查 `/vehicle/move_done` 的 `result`（0 正常 / 3 被打断）；
3. 超时兜底（桥自己也有"预估时长 + 3 s"）；
4. `onHalted()` 里不要再发 `cmd_vel` 去"抢"，先确认动作已结束或直接急停。

不要在树里同时发起 `cmd_move` 和 `cmd_vel`——桥会屏蔽后者，导致动作语义不明。

### 服务型动作

- `ros::service::call` 是**阻塞**的，只用于毫秒级服务，并且不要在 `AsyncSpinner` 下随意调用。
- 长操作优先 actionlib：`SimpleActionClient` 的 `sendGoal()` 非阻塞，回调里记录结果，
  `onRunning()` 返回对应状态，`onHalted()` 调 `cancelGoal()`。

## 话题与动作映射

| BT 叶子动作 | 发布 | 等待/反馈 |
|---|---|---|
| 持续速度 | `/decision/cmd_vel`（Twist，m/s、rad/s） | 无 ACK；依赖桥的 50 Hz 重发 |
| 定时速度 | `/decision/cmd_vel_time`（TimedVelCommand） | `/vehicle/ack`，`/vehicle/move_done` |
| 开环定点 | `/decision/cmd_move`（MoveCommand，cm） | `/vehicle/ack`，`/vehicle/move_done` |
| 舵机 | `/decision/cmd_servo`（ServoCommand，0..270°） | `/vehicle/ack` |
| 急停 | `/decision/estop`（Bool，true 才发） | `/vehicle/event`（code=2） |
| 条件：车辆在线 | 订阅 `/vehicle/online`（latched） | — |
| 条件：控制源/故障 | 订阅 `/vehicle/state` | — |
| 条件：出生点/红蓝方 | 订阅 `/vehicle/field_status`（latched） | — |
| 条件：检测到目标 | 订阅 `/cameraN/detections` | — |

坐标约定：话题侧统一 **ROS base_link**（+x 前、+y 左），`cmd_vel` 用 m/s、rad/s，
`MoveCommand` 用 cm。串口桥内部换算车体系，BT 侧不要重复换算。

## 必须配合的安全不变量

这些是 `serial_bridge_node` 已有的行为，树的设计不能破坏它们：

1. **0.2 s 超时补零速**：`cmd_vel` 超过 0.2 s 没有新消息，桥会补零速并停发。
   → 持续运动节点必须每个 tick 重发；主循环 tick 频率建议 **≥ 20 Hz**，
   或在节点内部用 50 Hz 定时器独立重发。
2. **动作中屏蔽 cmd_vel**：`cmd_move` / `cmd_vel_time` 未结束前，桥不转发 `cmd_vel`。
   → 不要把两种指令混在并行分支里；串行动作要等 `MOVE_DONE`。
3. **急停优先**：任何恢复/重试分支之前，先确认 `/vehicle/online` 且无急停事件。
   建议在树根放一个 `ReactiveSequence(IsVehicleOnline, IsNotEstopped, <主任务>)`，
   或在 BT 外部加看门狗，离线即 `haltTree()` 并发急停。
4. **串口是唯一执行通道**：决策节点退出/崩溃时桥会补零速；不要把电机控制绕到别处。
5. **`/vehicle/field_status` 是 latched**：只在开始时可靠，之后可能不再更新；
   BT 里用一次 `Sequence` 读取即可，不要指望每 tick 变化。

## 黑板作为世界模型（建议）

用全局黑板（4.6+）或顶层黑板存"树外写的状态"，子树用 `{@key}` 直接读：

| 键 | 类型 | 写入者 |
|---|---|---|
| `vehicle_online` | bool | `/vehicle/online` 订阅回调 |
| `vehicle_state` | VehicleState（共享指针或拷贝） | `/vehicle/state` 回调 |
| `field_status` | FieldStatus | `/vehicle/field_status` 回调 |
| `detections_camera1/2` | `std::shared_ptr<Detection2DArray>` | 检测话题回调 |
| `estop_requested` | bool | 外部/按键 |
| `mission_state` | enum → 整数 | 树内脚本或后置条件 |

- 大对象（检测数组、图像）用 `shared_ptr` 或 `getLockedPortContent()`，避免每 tick 拷贝。
- 回调写入与 tick 读取不在同一线程时，必须加锁；单线程 `ros::spin` 则天然安全。
- 枚举要 `registerScriptingEnums<T>()` 才能在 `Switch`/脚本里按名字比较。

## 测试与调试

| 目标 | 做法 |
|---|---|
| 无实车验证下行链路 | `virtual_mcu.py` 起 PTY，`serial_bridge_node` 接 PTY，BT 正常发 `/decision/*` |
| 对照现有行为序列 | 先跑 `decision_sim.py`，再用 BT 复现同一话题序列，逐项对比 |
| 单元测试 | `TreeObserver` 断言次数 + `addSubstitutionRule` 替换节点（见 [07](07-pitfalls-recipes.md)） |
| 可视化 | `BT::Groot2Publisher publisher(tree);`（编译时开 `BTCPP_GROOT_INTERFACE`） |
| XML 静态检查 | `bt4_generate_xsd` + `xmllint`（见 [02](02-xml-ports-blackboard.md)） |
| 结构打印 | `BT::printTreeRecursively(tree.rootNode())` |

## 包内目录建议（不拆新包）

```
src/rescue_control/
├── include/rescue_control/bt_nodes/     # 叶子节点头文件
├── src/bt_nodes/                        # 叶子节点实现
├── src/decision_node.cpp                # 组装工厂、加载树、tick 主循环
├── bt/                                  # 行为树 XML（main + 子树）
├── launch/decision.launch               # 参数：树文件、tick 频率
└── test/                                # Python/rostest 或 C++ gtest
```

launch 里用 `$(find rescue_control)/bt/main.xml` 定位树文件；需要 Groot2 时把
`writeTreeNodesModelXML` 的输出存到 `bt/models.xml`。
