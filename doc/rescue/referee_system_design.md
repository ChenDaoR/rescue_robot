# 仿真裁判系统设计

实现位于 `src/rescue_sim` 单包内，资源（world/SDF/URDF/mesh）与逻辑（裁判、环境控制、rqt 面板）同包。

## 1. 目标与范围

为算法开发提供可复现、可交互的仿真运行环境：

- 裁判状态机：调试/就绪/比赛/结束，180 秒计时。
- 实时计分：普通物资 5、核心物资 10、伤员 15；错区 −10；机器人进对方区 −5/次；出界按类型扣分。
- 终止条件：时间到、全部救援目标进安全区、危险目标进安全区/出界、未解锁先转运核心或伤员。
- 通用环境动态控制：运行时增删/移动任意模型、整组删除、抽走/恢复减速带、随机重摆目标、完整重置场景、暂停/恢复物理。
- rqt 面板交互；每场比赛生成 JSON 事件流水与报告。

本阶段不包含激光雷达/相机/感知/导航；不支持双机接触 10 秒分离、载物数量限制、机械臂抓取判定（代码中保留扩展点）。

## 2. 包内结构

```
src/rescue_sim/
├── worlds/rescue_field.world   # 静态场地：地垫、围栏、出发区、红蓝安全区、中心垫
├── models/                     # 运行时 spawn 的 SDF 模板
├── config/
│   ├── field_zones.yaml        # 场界、安全区子区域、出发区、阈值
│   ├── models.yaml             # 模板 -> 分组 / static / 默认 z
│   ├── scene.yaml              # 目标数量与布局、减速带布局
│   └── match.yaml              # 时长、分值、扣分、去抖、自动放回
├── src/rescue_sim/
│   ├── geometry.py             # 分区判定（纯 Python）
│   ├── debounce.py             # 状态去抖（纯 Python）
│   ├── scoring.py              # 计分账本（纯 Python）
│   ├── state_machine.py        # 裁判核心（纯 Python）
│   ├── scene_manager.py        # 场景生成（纯 Python）
│   ├── referee_node.py         # ROS 入口
│   ├── env_controller.py       # Gazebo 唯一写入方
│   ├── report.py               # JSON/JSONL 报告
│   └── rqt_referee.py          # rqt 插件
├── msg/  srv/                  # 接口定义
├── scripts/                    # 四个可执行入口
├── launch/                     # arena / referee / rqt / demo
└── test/                       # 纯 Python 单元测试
```

`geometry`、`debounce`、`scoring`、`state_machine`、`scene_manager` 不 `import rospy`，可直接单元测试。

## 3. 坐标与场地几何

world 系，地垫中心为原点，x 向东、y 向北。红区在北（y≈+1.32），蓝区在南；红区物资区在西、伤员区在东，蓝区中心对称。矩形统一写作 `[xmin, xmax, ymin, ymax]`，定义见 `config/field_zones.yaml`。

目标判定顺序：

1. 出界：`z < min_z` 或 `|x| > 1.50 + 0.04` 或 `|y| > 1.50 + 0.04`。
2. 安全区墙带：目标进入安全区外廓、`z > 0.05` 且落在后墙/侧墙/中央隔板带内 → `*_WRONG`。
3. 子区：落在 `supply` 或 `injured` 矩形 → `RED_SUPPLY` / `RED_INJURED` 等。
4. 其他 → `FREE`。

中心点判定，所有阈值可配置。机器人进入对方区使用外廓矩形加 `robot_inflation` 膨胀。

## 4. 裁判状态机

比赛状态：`IDLE → READY → RUNNING → FINISHED`。

- `start_match(reset_scene=true)`：先调用环境控制器重建场景，再清空账本与跟踪器；`auto_start` 决定 READY 或 RUNNING。
- 物理暂停是独立标志，不是比赛状态；暂停时仿真时间停走，计时与去抖自然冻结。
- 目标位置枚举：`FREE`、`RED_SUPPLY`、`RED_INJURED`、`RED_WRONG`、`BLUE_*`、`OUT_OF_FIELD`、`MISSING`。
- 每个目标记录 `settled`（已得分，撞出不扣分）、`penalized`（错区只扣一次）、`out_of_field_episode`（出界不重复扣分）。

每 tick（默认 10 Hz）顺序：

1. 仅 RUNNING 判定；数据超过 `stale_state_timeout` 时保持上次结果。
2. 机器人进对方区：0.3 s 去抖，上升沿扣 −5/次。
3. 目标分类 + 0.5 s 去抖，只处理确认变化。
4. 按 `supply` → `core/injured` → `hazard` → 出界排序应用，保证解锁先于核心/伤员结算。
5. 危险目标进任一安全区/出界 → 结束；未解锁时核心/伤员进本方区 → 结束；错区 → −10；正确 → 计分（物资进本方物资区即解锁）。
6. 终止检查。
7. 时间到或手动结算时，对尚未提交的位置做一次无去抖的最终结算，避免最后一刻漏算。

计分语义（单机双区）：目标在哪个安全区就记给哪个队；进入对方安全区视为裁判已放到正确区域，计入对方且不受本方解锁限制；我方机器人只对"进入对方区"扣本方分。

## 5. Gazebo 交互

环境控制器是唯一 Gazebo 写入方，裁判节点只读 `/referee/model_states` 并调用 `/env/command` 请求放回目标。

| 能力 | 接口 |
|---|---|
| 生成 / 删除 | `/gazebo/spawn_sdf_model`、`/gazebo/spawn_urdf_model`、`/gazebo/delete_model` |
| 移动 / 查询 | `/gazebo/set_model_state`、`/gazebo/get_model_state` |
| 物理 | `/gazebo/pause_physics`、`/gazebo/unpause_physics` |
| 状态 | `/gazebo/model_states`（经 `topic_tools/throttle` 降到 20 Hz 到 `/referee/model_states`） |

要点：

- 目标和减速带已从 world 抽出，由场景管理器在启动/重置时 spawn；每根减速带是独立模型，可单独抽走或整组恢复。
- static 模型的 `move` 自动转为 delete + spawn。
- 重置场景不使用 `/gazebo/reset_simulation`，只做 delete + spawn + 机器人归位，Gazebo 进程不重启。
- 环境控制器等待使用墙钟，避免物理暂停时 `rospy.sleep` 永挂。

## 6. 接口

### 消息

- `/referee/state`（`rescue_sim/RefereeState`）：状态、计时、比分、epoch/revision、目标列表。
- `/referee/events`（`rescue_sim/MatchEvent`）：MATCH_START、TARGET_SETTLED、WRONG_AREA、OUT_OF_FIELD、ROBOT_OPPONENT_ZONE、PREREQUISITE_VIOLATION、HAZARD_IN_ZONE、HAZARD_OUT_OF_FIELD、TIME_UP、ALL_TARGETS_PLACED、SCENE_RESET、TARGET_RETURNED、MATCH_END。
- `/env/catalog`（`std_msgs/String`，latched JSON）：`scene_epoch`、`catalog_revision`、`physics_paused`、`models[]`。

### 服务

`/env/command`（`rescue_sim/EnvCommand`）：

| command | 说明 |
|---|---|
| `spawn` / `delete` / `move` | 按模板/模型名操作单个模型 |
| `delete_group` | 按 `targets` / `speed_bumps` / `obstacles` / `extras` 整组删除 |
| `reset_scene` | 清空并重建，`scene_epoch++` |
| `randomize_targets` | 重摆目标，`catalog_revision++` |
| `remove_obstacles` / `restore_obstacles` | 抽走 / 恢复全部减速带 |
| `pause` / `resume` | 物理暂停/继续 |

`/referee/start_match`（`StartMatch`）：team、start_zone、duration、random_seed、reset_scene、auto_start。
`/referee/control_match`（`ControlMatch`）：`start` / `stop` / `evaluate` / `reset_score`。

一致性：`scene_epoch` 只在 `reset_scene` 时自增，裁判看到变化即清空账本；`catalog_revision` 在增删移动时自增，裁判只重新同步目标目录，保留计分。

## 7. 配置

- `field_zones.yaml`：场界、出发区、红蓝安全区外廓与子区、墙带、中心区。
- `models.yaml`：SDF 模板目录、分组、static、默认 z。
- `scene.yaml`：目标数量（8/4/4/4）、布局（grid/random）、网格间距与抖动、减速带布局。
- `match.yaml`：时长、分值、扣分、去抖阈值、tick 频率、分数下限、自动放回开关、报告目录。

违规自动放回是配置项：

```yaml
match:
  auto_return:
    scored_ejected: true   # 已得分被撞出 -> 放回原安全区
    wrong_area: true       # 放错 -> 放回中心区
    out_of_field: true     # 出界 -> 放回中心区
```

## 8. 报告

每场一个目录 `~/.ros/rescue_referee/<match_id>/`：

- `events.jsonl`：逐条事件。
- `report.json`：比分、结束原因、目标最终状态、事件全量。

`rosrun rescue_sim referee_report` 打印最近一场报告。

## 9. 已知限制

- 目标中心点判定，边界争议通过配置微调；未使用足迹/接触判定。
- 双机接触 10 秒分离、载物数量限制、机械臂抓取判定未实现，代码中保留扩展点。
- 队伍颜色只是逻辑属性，URDF 不按队伍改色。
