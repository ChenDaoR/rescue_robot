# rescue_robot

工训赛智能救援机器人项目的 ROS Noetic 工作空间。

## 项目约定

- 使用 **catkin tools** 管理工作空间（`catkin build`），不使用 `catkin_make`。
- `doc/` 目录存放参考资料、约束文档、人机交互文档等，详见 [doc/README.md](doc/README.md)。
- 构建产物（`build/`、`devel/`、`logs/` 等）已在 `.gitignore` 中忽略，不要提交。

## 目录结构

```
rescue_robot/
├── src/          # catkin 包源码
├── doc/          # 参考资料、约束文档、人机交互文档
├── build/        # 构建产物（已忽略）
├── devel/        # 构建产物（已忽略）
└── logs/         # 构建日志（已忽略）
```

## 快速开始

```bash
source /opt/ros/noetic/setup.bash
catkin build              # 构建工作空间
source devel/setup.bash   # 进入工作空间环境

roslaunch rescue_sim demo.launch            # 完整仿真 + rqt 裁判面板
roslaunch rescue_sim arena.launch gui:=false  # 无头完整仿真
roslaunch rescue_sim rescue_world.launch    # 仅静态赛场世界
```

仿真裁判、环境动态控制与 rqt 面板的说明见
[doc/rescue/referee_system_design.md](doc/rescue/referee_system_design.md) 与
[doc/rescue/referee_operator_guide.md](doc/rescue/referee_operator_guide.md)。

单元测试（不需要 Gazebo）：

```bash
python3 -m unittest discover -s src/rescue_sim/test -v
```
