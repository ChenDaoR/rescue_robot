#pragma once

#include <string>
#include <vector>

namespace rescue_planning
{
enum class MotionMode { Normal, Departure, Push, Retreat };
struct Point { double x = 0.0, y = 0.0; };
struct Rectangle
{
  double xmin, xmax, ymin, ymax;
  std::string name;
  int spawn = 0;
  int zone = 0;
};
struct RuleConfig
{
  double half_field = 1.50;
  double zone_half_width = 0.33;
  double zone_entry = 1.14;
  double corner_inner = 0.73;
  double robot_radius = 0.18;
  double margin = 0.03;
  double target_margin = 0.05;
  double horizon = 0.40;
  double braking_deceleration = 1.0;
  std::vector<Rectangle> extra_regions;
};
struct MotionResult
{
  double scale = 0.0;
  std::string reason;
};

// 场地系几何接口。以后可在此基础上加入路径规划和动态地图层。
class RuleMap
{
public:
  explicit RuleMap(const RuleConfig& config = {});
  bool valid() const;
  bool targetAllowed(Point point) const;
  double clearance(Point point, MotionMode mode, int spawn, int zone) const;
  MotionResult constrain(Point position, Point velocity, double radius,
                         MotionMode mode, int spawn, int zone,
                         double angular_velocity = 0.0) const;
  const RuleConfig& config() const { return config_; }
  const std::vector<Rectangle>& regions() const { return regions_; }

private:
  RuleConfig config_;
  std::vector<Rectangle> regions_;
};
}  // namespace rescue_planning
