# 裁判系统操作指南

## 1. 构建

```bash
source /opt/ros/noetic/setup.bash
catkin build rescue_sim
source devel/setup.bash
```

## 2. 启动

一键启动完整仿真 + rqt 面板：

```bash
roslaunch rescue_sim demo.launch
```

只启动仿真（无面板）：

```bash
roslaunch rescue_sim arena.launch gui:=false
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `team` | red | 我方颜色 |
| `start_zone` | 1 | 出发区 1–4 |
| `seed` | 0 | 场景初始随机种子 |
| `duration` | 180.0 | 比赛时长（秒） |
| `auto_start` | false | 场景生成后是否自动开赛 |
| `gui` | true | Gazebo 图形界面 |
| `paused` | false | 启动时暂停物理 |

面板单独启动（仿真已在运行时）：

```bash
roslaunch rescue_sim rqt.launch
```

若面板未出现在 rqt 插件列表：

```bash
rqt --force-discover
rqt --clear-config
```

## 3. 面板操作

- **比赛控制**：选择 Team、Start Zone、Seed、Duration；`New Match` 会在不重启 Gazebo 的前提下重建场景并开赛；`Start` 从 READY 发车；`Finish` 立即结算；`Pause Physics` / `Resume Physics` 控制物理。
- **比分与事件**：实时显示红蓝双方与我方/对方得分；事件日志按时间追加。
- **目标列表**：名称、类型、位置枚举、是否已得分/已扣分、分数、坐标；点击行会把模型名填入环境控制的 Model 栏。
- **环境控制**：
  - `Spawn`：按模板与位姿生成模型，可一次生成多个。
  - `Delete` / `Move Here`：按模型名删除或移动；static 模型移动会自动重建。
  - `Delete Group`：删除 `targets` / `speed_bumps` / `obstacles` / `extras` 整组。
  - `Remove Bumps` / `Restore Bumps`：抽走 / 恢复全部减速带。
  - `Randomize Targets`：按当前 Seed 重摆目标（比赛中会弹窗确认）。
  - `Reset Scene`：完整重建场景并清空本场计分（会结束当前比赛）。

比赛中执行 `Move Here`、`Delete Group`、`Randomize Targets`、`Reset Scene` 会弹窗确认，操作写入事件日志。

## 4. 命令行操作

开赛（重建场景）：

```bash
rosservice call /referee/start_match "{team: 'red', start_zone: 1, duration: 180.0, random_seed: 7, reset_scene: true, auto_start: true}"
```

发车 / 结算 / 重置比分：

```bash
rosservice call /referee/control_match "{command: 'start', reason: 'manual'}"
rosservice call /referee/control_match "{command: 'stop', reason: 'manual'}"
rosservice call /referee/control_match "{command: 'reset_score', reason: ''}"
```

抽走 / 恢复减速带：

```bash
rosservice call /env/command "{command: 'remove_obstacles'}"
rosservice call /env/command "{command: 'restore_obstacles'}"
```

随机重摆目标：

```bash
rosservice call /env/command "{command: 'randomize_targets', params_json: '{\"seed\": 7}'}"
```

生成/移动/删除任意模型：

```bash
rosservice call /env/command "{command: 'spawn', model_type: 'obstacle_cube', model_name: 'test_obstacle', group: 'obstacles', pose: {position: {x: 0.0, y: 0.5, z: 0.05}, orientation: {w: 1.0}}}"
rosservice call /env/command "{command: 'move', model_name: 'test_obstacle', pose: {position: {x: 0.2, y: 0.5, z: 0.05}, orientation: {w: 1.0}}}"
rosservice call /env/command "{command: 'delete', model_name: 'test_obstacle'}"
```

查看状态与目录：

```bash
rostopic echo -n1 /referee/state
rostopic echo -n1 /env/catalog
rostopic echo /referee/events
```

## 5. 调试技巧

用 `set_model_state` 把目标瞬移到指定区域即可触发判定（等待超过 0.5 s 去抖）：

```bash
rosservice call /gazebo/set_model_state "{model_state: {model_name: 'target_supply_1', pose: {position: {x: -0.15, y: 1.32, z: 0.03}, orientation: {w: 1.0}}, twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}, reference_frame: 'world'}}"
```

参考坐标：

| 区域 | x | y |
|---|---|---|
| 红区物资区中心 | −0.1575 | 1.32 |
| 红区伤员区中心 | 0.1575 | 1.32 |
| 蓝区物资区中心 | 0.1575 | −1.32 |
| 蓝区伤员区中心 | −0.1575 | −1.32 |
| 出界（示例） | 1.70 | 0.0 |

单元测试（不需要 Gazebo）：

```bash
catkin build rescue_sim
python3 -m unittest discover -s src/rescue_sim/test -v
```

## 6. 报告

```bash
rosrun rescue_sim referee_report
```

报告目录 `~/.ros/rescue_referee/<match_id>/`，包含 `events.jsonl` 与 `report.json`。

## 7. 常见问题

- **`/referee/state` 不更新**：物理处于暂停状态时仿真时间停走，裁判定时器随之冻结；先执行 `/env/command {command: 'resume'}` 或点击 `Resume Physics`。
- **面板文字显示为方块**：系统缺少中文字体，本项目 UI 已统一使用英文；如需中文界面，安装 `fonts-noto-cjk` 后可将界面文本改回中文。
- **`rescue_world.launch` 看不到目标和减速带**：目标和减速带已改为由环境控制器运行时生成；完整场景请用 `arena.launch` / `demo.launch`。
- **旧机器人残留**：完整重置会把 `rescue_bot` 移回出发区并清零速度；若需彻底重建机器人，可在 `params_json` 中传 `respawn_robot: true`。
