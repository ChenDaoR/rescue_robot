# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

工训赛智能救援机器人项目 — ROS Noetic 工作空间，使用 catkin tools 管理。`src/` 目前尚无功能包，架构将随开发逐步形成。

## 项目约定

- 使用 catkin tools（`catkin build`）管理工作空间，**不要**使用 `catkin_make`。
- `doc/` 目录存放参考资料、约束文档、人机交互文档（分类说明见 `doc/README.md`）；相关文档统一放这里，不要散落在根目录。
- `build/`、`devel/`、`install/`、`logs/`、`.catkin_tools/` 已被 `.gitignore` 忽略，不要提交。

## 常用命令

```bash
source /opt/ros/noetic/setup.bash    # 每个新终端都需要
catkin build                         # 构建全部包
catkin build <pkg>                   # 构建单个包
source devel/setup.bash              # 加载工作空间环境（建议加入 .bashrc）

catkin create pkg <pkg_name> --catkin --deps <依赖列表>   # 新建功能包
catkin list                          # 列出工作空间中的包

catkin test <pkg>                    # 运行某包的测试
catkin catkin_test_results           # 查看测试结果

roslaunch rescue_sim rescue_world.launch   # 打开赛场仿真世界（Gazebo）
```
