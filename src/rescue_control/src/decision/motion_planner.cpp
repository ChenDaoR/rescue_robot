#include <rescue_control/decision/motion_planner.h>
#include <std_msgs/String.h>
#include <cmath>
#include <stdexcept>

namespace rescue_control
{
void MotionPlanner::init(ros::NodeHandle& nh, ros::NodeHandle& pnh, WorldModel& world,
                         double rotation, double hfov)
{
  world_ = &world;
  rescue_planning::RuleConfig cfg;
  bool enabled;
  pnh.param("planning_enabled", enabled, false);
  pnh.param("planning_robot_radius", cfg.robot_radius, cfg.robot_radius);
  pnh.param("planning_margin", cfg.margin, cfg.margin);
  pnh.param("planning_target_margin", cfg.target_margin, cfg.target_margin);
  pnh.param("planning_corner_inner", cfg.corner_inner, cfg.corner_inner);
  pnh.param("planning_horizon", cfg.horizon, cfg.horizon);
  pnh.param("planning_braking_deceleration", cfg.braking_deceleration, cfg.braking_deceleration);
  pnh.param("planning_resolution", resolution_, resolution_);
  pnh.param("planning_frame", frame_, frame_);
  pnh.param("odom_timeout", odom_timeout_, odom_timeout_);
  // 每四个数字描述一个额外的场地矩形，适用于触发点和新增固定障碍。
  std::vector<double> extra;
  if (pnh.hasParam("planning_extra_rectangles") &&
      !pnh.getParam("planning_extra_rectangles", extra))
    throw std::runtime_error("planning_extra_rectangles must be a numeric array");
  if (extra.size() % 4 != 0) throw std::runtime_error("planning_extra_rectangles must be groups of four");
  for (size_t i = 0; i < extra.size(); i += 4)
    cfg.extra_regions.push_back({extra[i],extra[i+1],extra[i+2],extra[i+3],
                                 "extra_" + std::to_string(i/4)});
  double u = 0.5, v = 0.8;
  nh.param("/near_align/u_center", u, u);
  nh.param("/near_align/v_center", v, v);
  world.configureRules(cfg, enabled, rotation, hfov, u, v);
  // 相机外参沿用流程三的雷达/IMU 车体系定义。
  double x = 0, y = 0, camera_yaw = world.chassisYawOffset()*180/M_PI;
  nh.param("/block_perception/camera_offset_x_m", x, x);
  nh.param("/block_perception/camera_offset_y_m", y, y);
  nh.param("/block_perception/camera_yaw_deg", camera_yaw, camera_yaw);
  double pitch = 32.04, fy = 634, cx = 675, cy = 360;
  nh.param("/near_align/cam_pitch_deg", pitch, pitch);
  nh.param("/near_align/cam_fy_px", fy, fy);
  nh.param("/near_align/cam_cx_px", cx, cx);
  nh.param("/near_align/cam_cy_px", cy, cy);
  const double offset = world.chassisYawOffset();
  world.configureCamera(std::cos(offset)*x+std::sin(offset)*y,
                        -std::sin(offset)*x+std::cos(offset)*y,
                        camera_yaw*M_PI/180-offset, pitch*M_PI/180, fy, cx, cy);
  if (!world.ruleMap().valid() || !std::isfinite(resolution_) ||
      resolution_ < 0.005 || resolution_ > 0.1)
    throw std::runtime_error("invalid rule map configuration");
  vel_ = nh.advertise<geometry_msgs::Twist>("/decision/cmd_vel", 1);
  pose_ = nh.advertise<PoseCommand>("/decision/cmd_pose", 1);
  map_ = nh.advertise<nav_msgs::OccupancyGrid>("/planning/rule_map", 1, true);
  targets_ = nh.advertise<Detection2DArray>("/planning/target_detections", 1);
  state_ = nh.advertise<std_msgs::String>("/planning/status", 1, true);
  ROS_INFO("[planning] enabled=%d radius=%.3f margin=%.3f target_margin=%.3f corner_inner=%.3f",
           enabled, cfg.robot_radius, cfg.margin, cfg.target_margin, cfg.corner_inner);
}

double MotionPlanner::constrain(double vx, double vy, double wz,
                                rescue_planning::MotionMode mode, bool body_velocity)
{
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) return 0;
  if (!world_->rulesEnabled() || (vx == 0 && vy == 0 && wz == 0)) return 1;
  Pose2D spawn;
  double alpha;
  if (!world_->odomFresh(odom_timeout_) || !world_->fieldTransform(spawn, alpha) ||
      (world_->field().safe_zone != 1 && world_->field().safe_zone != 2))
  {
    ROS_WARN_THROTTLE(0.5, "[planning] missing field transform or fresh odometry");
    return 0;
  }
  const auto& odom = world_->odom();
  const auto p = world_->toField(odom.x, odom.y);
  const rescue_planning::Point v{std::cos(alpha)*vx + std::sin(alpha)*vy,
                                -std::sin(alpha)*vx + std::cos(alpha)*vy};
  const auto result = world_->ruleMap().constrain(p, v,
      world_->ruleMap().config().robot_radius, mode,
      world_->field().spawn_id, world_->field().safe_zone, body_velocity ? wz : 0.0);
  if (result.scale < 0.999)
    ROS_WARN_THROTTLE(0.5, "[planning] %s field=(%.3f,%.3f) velocity=(%.3f,%.3f) scale=%.3f mode=%d",
                      result.reason.c_str(), p.x,p.y,v.x,v.y,result.scale,static_cast<int>(mode));
  return result.scale;
}

bool MotionPlanner::publish(const geometry_msgs::Twist& request,
                            rescue_planning::MotionMode mode)
{
  const double yaw = world_->chassisYaw();
  const double scale = constrain(std::cos(yaw)*request.linear.x - std::sin(yaw)*request.linear.y,
                                 std::sin(yaw)*request.linear.x + std::cos(yaw)*request.linear.y,
                                 request.angular.z, mode, true);
  geometry_msgs::Twist cmd;
  if (scale > 0)
  {
    cmd.linear.x = scale*request.linear.x;
    cmd.linear.y = scale*request.linear.y;
    // 车体系速度旋转会改变未来轨迹，等比例缩放角速度。
    cmd.angular.z = scale*request.angular.z;
  }
  vel_.publish(cmd);
  blocked_ = scale == 0;
  std_msgs::String status;
  status.data = blocked_ ? "BLOCKED" : (scale < 0.999 ? "LIMITED" : "RUNNING");
  state_.publish(status);
  return !blocked_;
}

bool MotionPlanner::publish(const PoseCommand& request, rescue_planning::MotionMode mode)
{
  const double scale = std::isfinite(request.yaw)
      ? constrain(request.vx_w, request.vy_w, request.wz, mode, false) : 0;
  if (scale > 0)
  {
    auto cmd = request;
    cmd.vx_w *= scale;
    cmd.vy_w *= scale;
    cmd.wz *= scale;
    pose_.publish(cmd);
  }
  else vel_.publish(geometry_msgs::Twist{});
  blocked_ = scale == 0;
  std_msgs::String status;
  status.data = blocked_ ? "BLOCKED" : (scale < 0.999 ? "LIMITED" : "RUNNING");
  state_.publish(status);
  return !blocked_;
}

void MotionPlanner::publishTargets()
{
  if (targets_) targets_.publish(world_->filteredTargets());
}

void MotionPlanner::publishMap()
{
  Pose2D spawn;
  double alpha;
  if (!world_->rulesEnabled() || !world_->fieldTransform(spawn, alpha)) return;
  const auto& rules = world_->ruleMap();
  const double h = rules.config().half_field;
  nav_msgs::OccupancyGrid map;
  map.header.stamp = ros::Time::now();
  map.header.frame_id = frame_;
  map.info.resolution = resolution_;
  map.info.width = map.info.height = static_cast<uint32_t>(std::ceil(2*h/resolution_));
  const double dx = -h-spawn.x, dy = -h-spawn.y;
  map.info.origin.position.x = std::cos(alpha)*dx - std::sin(alpha)*dy;
  map.info.origin.position.y = std::sin(alpha)*dx + std::cos(alpha)*dy;
  map.info.origin.orientation.z = std::sin(alpha/2);
  map.info.origin.orientation.w = std::cos(alpha/2);
  for (unsigned y=0; y<map.info.height; ++y)
    for (unsigned x=0; x<map.info.width; ++x)
    {
      const double d = rules.clearance({-h+(x+0.5)*resolution_, -h+(y+0.5)*resolution_},
                                       rescue_planning::MotionMode::Normal,0,0);
      map.data.push_back(d <= 0 ? 100 : (d <= rules.config().robot_radius+rules.config().margin ? 80 : 0));
    }
  map_.publish(map);
}
}
