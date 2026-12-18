#include <rescue_control/decision/field_layout.h>

#include <algorithm>
#include <cmath>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

// 场地图纸尺寸（单位 m）。安全区外廓 660x360，前缘入口在内侧 1.14 m。
constexpr double kZoneEntryY = 1.14;
constexpr double kZoneBackY = 1.50;
constexpr double kZoneHalfWidth = 0.33;

double wrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

Pose2D worldToMap(const Pose2D& start, double map_yaw_world,
                  const Pose2D& world)
{
  const double dx = world.x - start.x;
  const double dy = world.y - start.y;
  const double c = std::cos(-map_yaw_world);
  const double s = std::sin(-map_yaw_world);
  Pose2D map;
  map.x = c * dx - s * dy;
  map.y = s * dx + c * dy;
  map.yaw = wrapPi(world.yaw - map_yaw_world);
  return map;
}

}  // namespace

double fieldToMapYaw(const Pose2D& spawn, double start_chassis_map_yaw,
                     double map_rotation_rad)
{
  return start_chassis_map_yaw + map_rotation_rad - spawn.yaw;
}

bool startWorldPose(int spawn_id, Pose2D& out)
{
  switch (spawn_id)
  {
    case 1:  // 西北，朝中心
      out = {-1.30, 1.30, -45.0 * kDegToRad};
      return true;
    case 2:  // 东北，朝中心
      out = {1.30, 1.30, -135.0 * kDegToRad};
      return true;
    case 3:  // 西南，朝中心
      out = {-1.30, -1.30, 45.0 * kDegToRad};
      return true;
    case 4:  // 东南，朝中心
      out = {1.30, -1.30, 135.0 * kDegToRad};
      return true;
    default:
      return false;
  }
}

std::optional<Pose2D> fieldCenterInMap(int spawn_id, double start_chassis_map_yaw,
                                     double map_rotation_rad)
{
  Pose2D start;
  if (!startWorldPose(spawn_id, start) || !std::isfinite(start_chassis_map_yaw) ||
      !std::isfinite(map_rotation_rad))
  {
    return std::nullopt;
  }
  return worldToMap(start, -fieldToMapYaw(start, start_chassis_map_yaw, map_rotation_rad),
                    Pose2D{});
}

SafeZonePlan planSafeZoneRoute(int spawn_id, int safe_zone, int target_class,
                               double stage_distance, double push_distance,
                               double sub_area_offset, double zone_margin,
                               double start_chassis_map_yaw,
                               double map_rotation_rad,
                               std::optional<double> center_return_offset)
{
  SafeZonePlan plan;

  Pose2D start;
  if (!startWorldPose(spawn_id, start))
  {
    plan.reason = "invalid spawn_id";
    return plan;
  }
  if (safe_zone != 1 && safe_zone != 2)
  {
    plan.reason = "invalid safe_zone";
    return plan;
  }
  if (center_return_offset &&
      (!std::isfinite(*center_return_offset) || *center_return_offset < 0.0 ||
       *center_return_offset >= kZoneEntryY))
  {
    plan.reason = "invalid center return offset";
    return plan;
  }
  if (!std::isfinite(stage_distance) || !std::isfinite(push_distance) ||
      !std::isfinite(sub_area_offset) || !std::isfinite(zone_margin) ||
      !std::isfinite(start_chassis_map_yaw) ||
      !std::isfinite(map_rotation_rad) || stage_distance <= 0.0 ||
      push_distance <= 0.0 || std::fabs(sub_area_offset) > 0.30 ||
      zone_margin < 0.0)
  {
    plan.reason = "invalid route distance";
    return plan;
  }

  // odom_aligned 的 +x 就是上电相机光轴；实车相机与底盘同向、雷达斜装，
  // 所以 +x 也是上电底盘朝向。上电底盘在 map 里的 yaw 正常是 0。
  // 世界（场地）→地图的旋转 = 出发点底盘朝向 - 上电底盘在 map 的 yaw。
  // map_rotation_rad 用来标定实际场地/摆放相对这个假设的整体旋转。
  const double map_yaw_world =
      -fieldToMapYaw(start, start_chassis_map_yaw, map_rotation_rad);

  if (target_class != 0 && target_class != 2 && target_class != 3)
  {
    plan.reason = target_class == 1 ? "danger target is not transportable"
                                    : "unknown target class";
    return plan;
  }

  // 红方在北侧（y>0），蓝方在南侧（y<0）。
  const double zone_sign = (safe_zone == 2) ? -1.0 : 1.0;

  // 安全区局部系：n 朝区内，l 为面向入口时的左侧。
  // 类别决定半区；兼容旧有符号值，但其符号不再允许跨半区投送。
  const double left_offset = (target_class == 3 ? -1.0 : 1.0) *
                             std::fabs(sub_area_offset);
  const double nx = 0.0;
  const double ny = zone_sign;
  const double lx = -ny;
  const double ly = nx;

  const double entry_y = zone_sign * kZoneEntryY;
  const double entry_yaw_world = zone_sign * 90.0 * kDegToRad;
  const auto zonePoint = [&](double forward, double left) {
    return Pose2D{nx * forward + lx * left,
                  entry_y + ny * forward + ly * left, entry_yaw_world};
  };
  plan.spawn_world = start;
  plan.map_yaw_world = map_yaw_world;
  plan.stage_world = zonePoint(-stage_distance, left_offset);
  plan.push_end_world = zonePoint(-stage_distance + push_distance, left_offset);
  plan.stage = worldToMap(start, map_yaw_world, plan.stage_world);
  plan.push_end = worldToMap(start, map_yaw_world, plan.push_end_world);
  plan.entry_yaw_map = plan.stage.yaw;
  plan.supply_area = target_class != 3;
  plan.left_offset = left_offset;
  if (center_return_offset)
  {
    plan.center_return = worldToMap(
        start, map_yaw_world,
        {0.0, zone_sign * *center_return_offset, -entry_yaw_world});
  }

  // 本方安全区外廓；前缘在外侧，后缘靠围栏。
  const double y0 = zone_sign * kZoneEntryY;
  const double y1 = zone_sign * kZoneBackY;
  const double ymin = std::min(y0, y1);
  const double ymax = std::max(y0, y1);
  const double xs[2] = {-kZoneHalfWidth, kZoneHalfWidth};
  const double ys[2] = {ymin, ymax};

  double x_min = 1e9;
  double x_max = -1e9;
  double y_min = 1e9;
  double y_max = -1e9;
  for (double x : xs)
  {
    for (double y : ys)
    {
      const Pose2D corner_map =
          worldToMap(start, map_yaw_world, {x, y, 0.0});
      x_min = std::min(x_min, corner_map.x);
      x_max = std::max(x_max, corner_map.x);
      y_min = std::min(y_min, corner_map.y);
      y_max = std::max(y_max, corner_map.y);
    }
  }
  plan.zone_x_min = x_min - zone_margin;
  plan.zone_x_max = x_max + zone_margin;
  plan.zone_y_min = y_min - zone_margin;
  plan.zone_y_max = y_max + zone_margin;

  plan.valid = true;
  return plan;
}

}  // namespace rescue_control
