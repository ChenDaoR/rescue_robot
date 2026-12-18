# rescue_robot

工训赛智能救援机器人项目。开发环境为 WSL2 Ubuntu 20.04、ROS Noetic 和 catkin tools，实机部署在野火 LubanCat-4（RK3588）。

## 当前实机进度

项目负责人已完成 `camera1` 单摄链路的实车调试与测试。远端物块定位、近距校准和框口判定共用该相机的 YOLO 检测。下一步直接进入[行为树适配调试](doc/rescue/bt_manual_test.md)，以板卡当前代码和参数为准。

## 接手工程

- [AGENTS.md](AGENTS.md) 记录编码代理协作规则、板卡操作红线和接口契约。
- 项目技能 [rescue-full-flow-debug](.agents/skills/rescue-full-flow-debug/SKILL.md) 封装人机全流程联调，可用 `$rescue-full-flow-debug` 指定使用。
- [PROJECT_MEMORY.md](PROJECT_MEMORY.md) 保存 Claude Desktop / Claude Code 迁移来的工程背景、技术决策和历史排查记录。
- [doc/README.md](doc/README.md) 是仿真、实机、协议和雷达资料的索引。

## 工作空间

- `src/rescue_sim` 提供 Gazebo 赛场、裁判系统和 rqt 面板。
- `src/rescue_planning` 提供固定规则地图、目标禁选及底盘运动轨迹约束。
- `src/rescue_control` 提供 USB 相机、RKNN 检测、串口桥和行为树决策层。节点、话题和参数见 [控制包 README](src/rescue_control/README.md)。
- `build/`、`devel/`、`install/`、`logs/` 和 `.catkin_tools/` 由本机 catkin tools 管理，已在 Git 中忽略。

## WSL 构建与验证

构建控制包需要 `usb_cam` 0.3.7 和 BehaviorTree.CPP 4.11.0。控制包默认从 `~/opt/btcpp-4.11` 查找行为树库，可用 CMake 参数 `BTCPP_PREFIX` 指定安装前缀。主机缺少 RKNN/RGA 库时会跳过 `yolo11_detector`。

从仓库根目录执行。新工作空间可先运行 `catkin init`。已有工作空间可用 `catkin config` 查看当前配置。如果 `Extending` 指向另一层 catkin 工作空间，构建前也要加载该工作空间的 `setup.bash`。迁移时的 WSL 配置使用 `/home/feng/ROS/INSTALL/devel` 作为底层工作空间。

```bash
source /opt/ros/noetic/setup.bash
catkin build
source devel/setup.bash
python3 -m unittest discover -s src/rescue_sim/test -v
```

## WSL 仿真

```bash
roslaunch rescue_sim demo.launch            # 完整仿真 + rqt 裁判面板
roslaunch rescue_sim arena.launch gui:=false  # 无头完整仿真
roslaunch rescue_sim rescue_world.launch    # 仅静态赛场世界
```

仿真裁判、环境动态控制与 rqt 面板的说明见
[doc/archive/rescue/referee_system_design.md](doc/archive/rescue/referee_system_design.md) 与
[doc/archive/rescue/referee_operator_guide.md](doc/archive/rescue/referee_operator_guide.md)。

## 板卡操作

板卡上的 launch、YAML 和参数文件以板端为准。编码代理可在板端同步文件、检查环境和编译，节点启动及实车测试默认由项目负责人手动执行；负责人明确授权代理人机联调时，按项目技能启动并监听用户发车，结束调用 `perception stop`。部署与实车验证流程见 [部署指南](doc/archive/rescue/deployment_guide.md) 和 [行为树实车手调手册](doc/rescue/bt_manual_test.md)。
