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
roslaunch rescue_sim rescue_world.launch   # 打开赛场仿真世界（Gazebo）
```
