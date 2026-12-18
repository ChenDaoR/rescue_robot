# URDF 模型适配指南

> 用途：记录从 SolidWorks/sw2urdf 导出的 CAD 模型如何适配到 rescue_sim 仿真的标准流程
> 适用：工训赛救援机器人项目的 URDF 模型迭代
> 创建日期：2026-10-28

## 1. 资源包目录规范

### 1.1 目录结构

每个 CAD 模型版本存放在独立目录：

```
src/rescue_sim/urdf/
├── rescue_bot_1_v1/              # 第 1 版第 1 次迭代
│   ├── robot.urdf                # sw2urdf 导出的原始 URDF
│   ├── meshes/                   # 31 个 STL 网格文件
│   │   ├── part_001_370.stl
│   │   ├── part_002_part.stl
│   │   └── ...
│   ├── parts.json                # 零件清单（名字、尺寸、坐标）
│   ├── export_report.json        # 导出报告
│   └── user_model.json           # 用户模型参数
├── rescue_bot_1_v2/              # 第 1 版第 2 次迭代（如有）
├── rescue_bot_2_v1/              # 第 2 版第 1 次迭代（如有）
└── rescue_bot_omni.urdf.xacro    # 主 URDF（从资源包提取或生成）
```

### 1.2 命名约定

| 项目 | 约定 | 示例 |
|---|---|---|
| 资源包目录 | `rescue_bot_<版本>_v<迭代>` | `rescue_bot_1_v1` |
| 主 URDF | `rescue_bot_<类型>.urdf.xacro` | `rescue_bot_omni.urdf.xacro` |
| robot.yaml | 单一来源，含 CAD 实测值 | `config/robot.yaml` |

### 1.3 资源包内容

**必需文件**（sw2urdf 导出）：
- `robot.urdf` — 原始模型，保留作为参考
- `meshes/*.stl` — 所有零件网格
- `parts.json` — 零件清单，用于核对尺寸和坐标

**可选文件**：
- `export_report.json` — 导出状态（status: ok/warning）
- `user_model.json` — 用户配置

**放置要求**：
- 资源包目录完整保留，不删除任何文件
- mesh 文件路径在 URDF 中使用相对路径 `meshes/xxx.stl`
- 坐标系统一为 `z_up_x_forward`（sw2urdf 默认）

## 2. 模型适配流程

### 步骤 1：资源包导入与验证

**目的**：确认资源包完整，网格文件全部到位。

```bash
# 1. 验证资源包结构
ls src/rescue_sim/urdf/rescue_bot_1_v1/
# 应看到：robot.urdf, meshes/, parts.json, ...

# 2. 检查 mesh 文件数
ls src/rescue_sim/urdf/rescue_bot_1_v1/meshes/ | wc -l
# 应与 parts.json 中的零件数一致

# 3. 验证 mesh 文件完整性
for f in $(grep "mesh filename=" src/rescue_sim/urdf/rescue_bot_1_v1/robot.urdf | sed 's/.*filename="//;s/".*//' | sort -u); do
  [ -f "src/rescue_sim/urdf/rescue_bot_1_v1/$f" ] && echo "OK: $f" || echo "MISSING: $f"
done
```

**完成判据**：
- ✓ 所有 mesh 文件存在
- ✓ parts.json 可读
- ✓ robot.urdf 语法正确

### 步骤 2：URDF 语法与 SDF 转换验证

**目的**：在物理仿真前检查语法和结构问题。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash

# 展开 xacro（如果是普通 URDF，则是复制）
xacro src/rescue_sim/urdf/rescue_bot_1_v1/robot.urdf > /tmp/robot_check.urdf

# 转换为 SDF（Gazebo 前置检查）
gz sdf -p /tmp/robot_check.urdf > /tmp/robot_check.sdf && echo "SDF OK"
```

**预期结果**：
- xacro 无语法错误
- SDF 转换成功，无警告

### 步骤 3：几何参数提取与核对

**目的**：从 robot.urdf 或 parts.json 提取关键几何参数，填入 `config/robot.yaml`。

**需要提取的参数**（以三轮全向为例）：

| 参数 | 提取方法 | CAD 实测来源 |
|---|---|---|
| 轮半径 R | 从轮子 mesh 尺寸推算，或量测 STL | 轮子直径 ÷ 2 |
| 轮位半径 L | 从 joint origin 的 xy 坐标计算 | √(x² + y²)，三轮均值 |
| 安装角 θᵢ | 从 joint origin 的 xy 角度 | atan2(y, x) × 180/π |
| 轮轴高度 z | 从 joint origin 的 z 坐标 | z_joint（通常为负） |
| 底盘尺寸 | 从底盘 mesh 包围盒计算 | bbox size |
| 底盘质量 | 从 inertial mass | CAD 质量属性 |

**计算示例**：

```python
import math, xml.etree.ElementTree as ET

t = ET.parse('/tmp/robot_check.urdf')
for j in t.findall('.//joint'):
    name = j.get('name')
    if 'wheel' in name:
        xyz = j.find('origin').get('xyz')
        x, y, z = [float(v) for v in xyz.split()]
        L = math.sqrt(x*x + y*y)
        theta = math.degrees(math.atan2(y, x))
        print(f"{name}: L={L:.4f}m, θ={theta:.1f}°, z={z:.4f}m")
```

**更新 robot.yaml**：

```yaml
omni:
  wheel_radius: 0.035            # R, m
  wheel_ring_radius: 0.112       # L, m
  wheel_angles_deg: [-60.6, 180.0, 60.6]   # CAD 实测
  # ...
```

**完成判据**：
- ✓ 所有几何参数填入 robot.yaml
- ✓ 三轮安装角相隔 120°（或符合设计）
- ✓ 轮心高度 = -R（轮子贴地）

### 步骤 4：坐标系与 root link 修复

**目的**：解决 KDL 不支持 root link 带惯量的问题。

**问题**：robot_state_publisher 会警告：
```
The root link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.
```

**解决方案**：在主 URDF（xacro）开头添加 `base_footprint` 无惯量 link：

```xml
<robot name="rescue_bot_omni" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- 其他 xacro:property 定义 -->
  
  <!-- ================= 机身 ================= -->
  <link name="base_footprint"/>  <!-- 无惯量的根 link -->

  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.085" rpy="0 0 0"/>  <!-- base_link 离地高度 -->
  </joint>

  <!-- base_link 及其他 link -->
</robot>
```

**完成判据**：
- ✓ robot_state_publisher 无 KDL 警告
- ✓ TF 树：base_footprint → base_link → wheels

### 步骤 5：TF 树验证

**目的**：验证所有 link 的位置和姿态，确保 TF 链路连通。

```bash
# 启动 ROS + RSP + JSP
roscore &
rosparam set robot_description -t /tmp/robot_check.urdf
rosrun robot_state_publisher robot_state_publisher &
rosrun joint_state_publisher joint_state_publisher &
sleep 3

# 验证每个 link
for link in base_link wheel_1_link wheel_2_link wheel_3_link; do
  echo "=== base_footprint -> $link ==="
  timeout 3 rosrun tf tf_echo base_footprint $link 2>&1 | sed -n '/Translation/,+1p' | head -2
done
```

**预期结果**：
- base_link 在 (0, 0, base_link_height)
- 轮子位置符合 L 和 θ 的设计
- 轮心高度 = -R（在 base_footprint 系下）

### 步骤 6：Gazebo 物理仿真验证

**目的**：验证惯性、碰撞、质量合理，模型稳定站立。

```bash
# 启动 Gazebo 世界
roslaunch rescue_sim rescue_world.launch gui:=false &

# 生成机器人模型
rosrun gazebo_ros spawn_model -urdf -file /tmp/robot_check.urdf -model test_bot -z 0.1
sleep 5

# 检查位姿
rosservice call /gazebo/get_model_state "{model_name: test_bot}" | sed -n '/pose:/,/twist:/p'
```

**预期结果**：
- 模型生成成功
- z 稳定在轮半径附近（轮子着地）
- roll/pitch ≈ 0（不倾斜）
- twist 极小（不漂移）

**完成判据**：
- ✓ 模型稳定站立
- ✓ 无穿地
- ✓ 无倾斜或漂移

### 步骤 7：契约文档同步更新

**目的**：确保运动学公式、参数表与 CAD 模型一致。

**需要更新的章节**（见 `doc/rescue/firmware_interface_contract.md`）：

| 章节 | 更新内容 |
|---|---|
| §4.3 轮序号与符号 | 安装角 θᵢ |
| §5.1 几何 | R、L、安装角 |
| §5.2 逆运动学 | 矩阵 J |
| §5.3 正运动学 | 公式 |
| §5.5 自检用例 | 用 CAD 参数重算 |
| §6 参数表 | θ、R、L |
| §10 TBD 清单 | 关闭 T-03（安装角复核） |

**示例**（新安装角 θ = -60.6°/180°/+60.6°）：

原公式（θ = 0°/120°/240°）：
```
J = [  0       1     L ]
    [ -√3/2   -1/2   L ]
    [ +√3/2   -1/2   L ]
```

新公式（θ = -60.6°/180°/+60.6°）：
```
J = [+0.871   +0.491   L]
    [ 0.000   −1.000   L]
    [−0.871   +0.491   L]
```

自检用例也要更新：
| 指令 | 期望轮速 |
|---|---|
| `vx=0.2, vy=0, ω=0` | `u₁=+0.174, u₂=0, u₃=−0.174` |

**完成判据**：
- ✓ 契约所有公式与 CAD 参数一致
- ✓ 自检用例数值正确
- ✓ TBD 清单状态更新

## 3. 常见问题与解决

### Q1：base_link 碰撞体要不要加？

**背景**：CAD 导出的 base_link 通常只有 visual，没有 collision。

**两种方案**：
1. **不加 collision**（推荐用于早期迭代）：
   - 优点：简化模型，加快仿真速度
   - 缺点：底盘无法与其他物体交互（避障、抓取测试受限）
   - 适用：验证运动学和控制器时

2. **加简化碰撞体**（推荐用于完整仿真）：
   - 优点：底盘有物理交互能力
   - 缺点：需要设计碰撞几何
   - 做法：添加盒或凸包作为 collision
   ```xml
   <link name="base_link">
     <visual>...</visual>
     <collision>
       <origin xyz="0 0 0" rpy="0 0 0"/>
       <geometry><box size="0.2 0.22 0.13"/></geometry>
     </collision>
     <inertial>...</inertial>
   </link>
   ```

**你的选择**：当前版本 base_link 不加 collision，后续需要时再补。

### Q2：轮子角度与契约默认不符怎么办？

**背景**：CAD 实测角度可能与设计约定不符（如 -60.6°/180°/+60.6° vs 0°/120°/240°）。

**处理方法**：
1. **以 CAD 为主**（当前选择）：
   - robot.yaml 中填入 CAD 实测值
   - 契约文档更新为新角度
   - 运动学公式重算

2. **改 CAD 重新导出**（不推荐）：
   - 机械组需要重新装配
   - 浪费时间，且实机与模型不一致

**你的选择**：以 CAD 为主，契约文档已更新。

### Q3：如何处理多个模型版本？

**建议**：
- 每个版本独立目录：`urdf/rescue_bot_1_v1`, `urdf/rescue_bot_1_v2`
- 主 URDF（xacro）始终指向最新版本
- 旧版本保留，便于对比和回滚
- robot.yaml 中记录版本号（可选）

## 4. 模型迭代检查清单

每次新模型或模型更新，按以下清单验证：

- [ ] 资源包完整（mesh、parts.json、robot.urdf）
- [ ] xacro 展开成功，无语法错误
- [ ] SDF 转换成功，无警告
- [ ] 关节类型正确（continuous/revolute/fixed）
- [ ] 惯量定义完整（所有 link 有 inertial）
- [ ] base_footprint 已添加（消除 KDL 警告）
- [ ] 几何参数填入 robot.yaml（R、L、θ、z）
- [ ] TF 树验证通过（base_footprint→base_link→wheels）
- [ ] Gazebo 生成成功，稳定站立，无穿地
- [ ] 契约文档同步更新（运动学公式、参数表）

## 5. 当前模型信息

### rescue_bot_1_v1（第一版）

**资源包位置**：`src/rescue_sim/urdf/rescue_bot_1_v1/`

**零件数**：31 个（含 3 轮、2 摄像头、套取装置等）

**几何参数**：
- 轮半径 R = 35 mm
- 轮位半径 L = 112 mm
- 安装角 θ = -60.6° / 180° / +60.6°
- 轮轴高度 z = -50 mm（base_link 系）
- 底盘尺寸 197 × 220 mm
- 底盘质量 0.40 kg

**关节**：
- w1/w2/w3: continuous（三轮）
- c1/c2: revolute（摄像头）
- t: revolute（套取装置）

**验证状态**：
- ✓ 语法和 SDF 转换通过
- ✓ TF 树正确
- ✓ Gazebo 生成稳定

**已知问题**：
- base_link 无 collision（设计决定，后续可补）
- 无 friction（暂不添加，后续出现问题再补）

**契约版本**：v0.2-draft（已更新安装角）

---

## 附录 A：常用命令

```bash
# 构建工作空间
source /opt/ros/noetic/setup.bash
catkin build rescue_sim

# 展开 xacro
xacro src/rescue_sim/urdf/rescue_bot_omni.urdf.xacro > /tmp/robot.urdf

# SDF 转换
gz sdf -p /tmp/robot.urdf > /tmp/robot.sdf

# TF 验证
roscore &
rosparam set robot_description -t /tmp/robot.urdf
rosrun robot_state_publisher robot_state_publisher &
rosrun joint_state_publisher joint_state_publisher &
rosrun tf tf_echo base_footprint wheel_1_link

# Gazebo 生成
roslaunch rescue_sim rescue_world.launch gui:=false &
rosrun gazebo_ros spawn_model -urdf -file /tmp/robot.urdf -model test -z 0.1
rosservice call /gazebo/get_model_state "{model_name: test}"
```

## 附录 B：关键文件路径

| 文件 | 用途 |
|---|---|
| `src/rescue_sim/urdf/rescue_bot_omni.urdf.xacro` | 主 URDF（xacro 模板） |
| `src/rescue_sim/config/robot.yaml` | 参数单一来源 |
| `src/rescue_sim/urdf/rescue_bot_1_v1/` | 第一版 CAD 资源包 |
| `doc/rescue/firmware_interface_contract.md` | 接口契约（§5 运动学公式） |
| `doc/archive/rescue/sim_task_list.md` | 任务列表（T1/T2/T4） |
| `doc/archive/rescue/urdf_adaptation_guide.md` | 本文档 |
