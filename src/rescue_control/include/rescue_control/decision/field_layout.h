#pragma once

#include <optional>
#include <string>

namespace rescue_control
{

struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// 流程三执行目标在 odom_aligned 地图系，另附场地坐标供调试：
// 上电时刻机器人位姿为 (0, 0, 0)，地图 +x = 上电相机光轴。
// 实车相机与底盘同向、雷达/IMU 斜装约 45°，所以地图 +x 也是上电底盘朝向；
// odom 的 yaw 是雷达 yaw，不能用它当车头朝向。
struct SafeZonePlan
{
  bool valid = false;
  std::string reason;

  Pose2D spawn_world;
  Pose2D stage_world;
  Pose2D push_end_world;
  double map_yaw_world = 0.0;  // 地图 +x 在场地系中的方向

  Pose2D stage;      // 安全区入口正前方的对位点
  Pose2D push_end;   // 名义推进终点参考；实际推进仍从对齐后位置计固定距离
  double entry_yaw_map = 0.0;  // 底盘在 odom_aligned 地图系中的入口朝向
  Pose2D center_return;  // 中心区本方一侧，车头朝向场地中心
  bool supply_area = true;  // 面向安全区：左物资，右伤员
  double left_offset = 0.0;  // 安全区局部系左正，m

  // 本方安全区外廓在地图系下的 AABB，已按 margin 外扩。
  // 搜索/选目标用它排除已经运进安全区的物块。
  double zone_x_min = 0.0;
  double zone_x_max = 0.0;
  double zone_y_min = 0.0;
  double zone_y_max = 0.0;
};

// 出发区世界位姿（场地系：+x 东、+y 北，yaw 逆时针为正）。
// 1 西北 / 2 东北 / 3 西南 / 4 东南。
bool startWorldPose(int spawn_id, Pose2D& out);

// 场地系到地图系的旋转角。规划和运输共用此转换。
double fieldToMapYaw(const Pose2D& spawn, double start_chassis_map_yaw,
                     double map_rotation_rad);

// 将场地中心换算到以出生点为原点的里程计地图。
std::optional<Pose2D> fieldCenterInMap(int spawn_id, double start_chassis_map_yaw,
                                     double map_rotation_rad);

// 生成流程三路线。
//   spawn_id    : 1..4
//   safe_zone   : 1 红 / 2 蓝
//   target_class: 0 material / 1 danger / 2 core / 3 casualty
//   stage_distance: 对位点到安全区入口沿入口方向的距离，m
//   push_distance : 对位点沿入口方向推进的距离，m
//   sub_area_offset: 距安全区中心线的横向距离，m（取绝对值，<=0.30）；
//                    类别决定半区：物资/核心在左，伤员在右。
//   zone_margin   : 安全区 AABB 外扩量，m
//   start_chassis_map_yaw: 上电（SLAM 启动）时底盘在 odom_aligned 里的 yaw（rad）。
//                     odom_aligned 的 +x 就是上电相机/底盘朝向，正常≈0。
//                     不要传 odom(body) 的 initialYaw：那是雷达 yaw，差一个安装角。
//   map_rotation_rad: 规划结果在地图系再逆时针旋转的角度（rad）。
//                     用来标定实际场地/摆放相对“出发点朝向中心”的旋转；
//                     它同时旋转位置和朝向，不能用来单独修航向。
//   center_return_offset: 若提供，计算本方一侧距场地中心指定距离的回场点，m。
// 调用方可为伤员传入独立距离；danger 返回无效。
SafeZonePlan planSafeZoneRoute(int spawn_id, int safe_zone, int target_class,
                               double stage_distance, double push_distance,
                               double sub_area_offset, double zone_margin,
                               double start_chassis_map_yaw,
                               double map_rotation_rad,
                               std::optional<double> center_return_offset =
                                   std::nullopt);

}  // namespace rescue_control
