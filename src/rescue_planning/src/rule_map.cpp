#include <rescue_planning/rule_map.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace rescue_planning
{
namespace
{
// 正值在矩形外，负值为矩形内距最近边的距离。
double distance(Point p, const Rectangle& r)
{
  // 四角区域和安全区外缘紧贴场地边界；按朝场内的边计算脱离距离。
  // 否则位于角区深处时，向外墙走也可能被误判为脱离。
  const double dx = r.spawn == 1 || r.spawn == 3 ? p.x-r.xmax :
                    r.spawn == 2 || r.spawn == 4 ? r.xmin-p.x :
                    std::max(r.xmin-p.x, p.x-r.xmax);
  const double dy = r.spawn == 1 || r.spawn == 2 || r.zone == 1 ? r.ymin-p.y :
                    r.spawn == 3 || r.spawn == 4 || r.zone == 2 ? p.y-r.ymax :
                    std::max(r.ymin-p.y, p.y-r.ymax);
  return std::hypot(std::max(0.0, dx), std::max(0.0, dy)) +
         std::min(0.0, std::max(dx, dy));
}
}

RuleMap::RuleMap(const RuleConfig& c) : config_(c)
{
  const double h = c.half_field, w = c.zone_half_width, e = c.zone_entry;
  const double i = c.corner_inner;
  regions_ = {{-w,w,e,h,"red_safe_zone",0,1},
              {-w,w,-h,-e,"blue_safe_zone",0,2},
              {-h,-i,i,h,"corner_1",1,0},
              {i,h,i,h,"corner_2",2,0},
              {-h,-i,-h,-i,"corner_3",3,0},
              {i,h,-h,-i,"corner_4",4,0}};
  regions_.insert(regions_.end(), c.extra_regions.begin(), c.extra_regions.end());
}

bool RuleMap::valid() const
{
  const auto& c = config_;
  if (!(c.half_field > c.zone_entry && c.zone_entry > 0 &&
        c.half_field > c.corner_inner && c.corner_inner > c.zone_half_width &&
        c.zone_half_width > 0 && c.robot_radius > 0 && c.margin >= 0 &&
        c.target_margin >= 0 && c.horizon > 0 && c.braking_deceleration > 0))
    return false;
  for (const auto& r : regions_)
    if (!(std::isfinite(r.xmin) && std::isfinite(r.xmax) &&
          std::isfinite(r.ymin) && std::isfinite(r.ymax) &&
          r.xmin < r.xmax && r.ymin < r.ymax))
      return false;
  return std::isfinite(c.robot_radius + c.margin + c.target_margin +
                       c.horizon + c.braking_deceleration);
}

bool RuleMap::targetAllowed(Point p) const
{
  return clearance(p, MotionMode::Normal, 0, 0) > config_.target_margin;
}

double RuleMap::clearance(Point p, MotionMode mode, int spawn, int zone) const
{
  if (!std::isfinite(p.x) || !std::isfinite(p.y))
    return -std::numeric_limits<double>::infinity();
  double result = config_.half_field - std::max(std::abs(p.x), std::abs(p.y));
  for (const auto& region : regions_)
  {
    if (mode == MotionMode::Departure && region.spawn != 0 && region.spawn == spawn)
      continue;
    if ((mode == MotionMode::Push || mode == MotionMode::Retreat) &&
        region.zone != 0 && region.zone == zone)
      continue;
    result = std::min(result, distance(p, region));
  }
  return result;
}

MotionResult RuleMap::constrain(Point p, Point v, double radius,
                               MotionMode mode, int spawn, int zone, double angular_velocity) const
{
  if (!valid() || !std::isfinite(p.x) || !std::isfinite(p.y) ||
      !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(radius) ||
      !std::isfinite(angular_velocity) || radius <= 0)
    return {0.0, "invalid geometry"};
  const double required = radius + config_.margin;
  const double speed = std::hypot(v.x,v.y);
  // 退离任务只允许离开本方入口；保留原来的自转、横向推进命令。
  if (mode == MotionMode::Retreat && zone != 0 &&
      v.y * (zone == 1 ? 1.0 : -1.0) > 1e-6)
    return {0.0, "retreat points toward safe zone"};

  // 出生点本就在边界膨胀带内。越障原地纠偏不改变圆形轮廓，
  // 必须允许它在自身出生区内转正，否则停车后无法继续出发。
  const bool departure_rotation = mode == MotionMode::Departure && speed < 1e-8 &&
      std::abs(p.x) < config_.half_field && std::abs(p.y) < config_.half_field &&
      std::any_of(regions_.begin(), regions_.end(), [&](const Rectangle& r) {
        return r.spawn != 0 && r.spawn == spawn && distance(p, r) <= 0.0;
      });

  // 对每一个限制分别检查，已侵入时只允许净脱离，避免穿过另一个区域。
  std::string limiting_region;
  const auto safe = [&](double scale) {
    const double travel = speed * scale * config_.horizon +
                          std::pow(speed * scale, 2) / (2 * config_.braking_deceleration);
    if (!std::isfinite(travel) || travel > 10) return false;
    const int samples = std::max(1, static_cast<int>(std::ceil(travel / 0.01)));
    const auto check = [&](const auto& clearance_at) {
      const double initial = clearance_at(p);
      const bool escape_only = initial <= required;
      double previous = initial;
      for (int k = 1; k <= samples; ++k)
      {
        const double d = travel * k / samples;
        Point next = p;
        if (speed > 1e-8)
        {
          // 车体系速度随车头一起转动，沿圆弧预测；地图系速度传入零角速度。
          const double theta = angular_velocity*d/speed;
          const double a = std::abs(theta) > 1e-6 ? std::sin(theta)/theta : 1.0;
          const double b = std::abs(theta) > 1e-6 ? (1-std::cos(theta))/theta : 0.0;
          next.x += d*(a*v.x-b*v.y)/speed;
          next.y += d*(b*v.x+a*v.y)/speed;
        }
        const double current = clearance_at(next);
        if (escape_only)
        {
          if (current + 1e-8 < previous) return false;
        }
        else if (current <= required + 1e-8)
        {
          return false;
        }
        previous = current;
      }
      return !escape_only || previous > initial + 1e-8;
    };
    if (!departure_rotation && !check([&](Point q) {
          return config_.half_field - std::max(std::fabs(q.x),std::fabs(q.y));
        })) { limiting_region = "field_boundary"; return false; }
    for (const auto& r : regions_)
    {
      if (mode == MotionMode::Departure && r.spawn && r.spawn == spawn) continue;
      if ((mode == MotionMode::Push || mode == MotionMode::Retreat) &&
          r.zone && r.zone == zone) continue;
      if (!check([&](Point q) { return distance(q,r); }))
      {
        limiting_region = r.name;
        return false;
      }
    }
    return true;
  };
  if (safe(1.0)) return {1.0, ""};
  const std::string reason = "restricted by " + limiting_region;
  if (speed < 1e-8) return {0.0, reason};
  double lo = 0, hi = 1;
  for (int k = 0; k < 12; ++k)
  {
    const double mid = (lo + hi) / 2;
    if (safe(mid)) lo = mid; else hi = mid;
  }
  return {lo >= 0.02 ? lo : 0.0, reason};
}
}  // namespace rescue_planning
