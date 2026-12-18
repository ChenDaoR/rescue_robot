#pragma once
#include <geometry_msgs/Twist.h>
#include <nav_msgs/OccupancyGrid.h>
#include <rescue_control/PoseCommand.h>
#include <rescue_control/decision/world_model.h>
#include <ros/ros.h>

namespace rescue_control
{
// 同进程任务入口：行为节点提供期望运动，规划模块独占底盘话题发布权。
class MotionPlanner
{
public:
  void init(ros::NodeHandle& nh, ros::NodeHandle& pnh, WorldModel& world,
            double map_rotation, double hfov);
  bool publish(const geometry_msgs::Twist& request,
               rescue_planning::MotionMode mode = rescue_planning::MotionMode::Normal);
  bool publish(const PoseCommand& request,
               rescue_planning::MotionMode mode = rescue_planning::MotionMode::Normal);
  void publishMap();
  void publishTargets();
  bool lastBlocked() const { return blocked_; }
private:
  double constrain(double vx, double vy, double wz, rescue_planning::MotionMode mode,
                   bool body_velocity);
  WorldModel* world_ = nullptr;
  ros::Publisher vel_, pose_, map_, state_, targets_;
  bool blocked_ = false;
  double odom_timeout_ = 0.5;
  double resolution_ = 0.02;
  std::string frame_ = "camera_init";
};
}
