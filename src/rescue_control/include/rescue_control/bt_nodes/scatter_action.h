#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二的打散动作（从旧 AdaptiveCaptureSearch 抽出，行为与实车调好的一致）：
//   后退一小段 -> 框降到中间角 145° -> 前推一小段 -> 原地自转一周 ->
//   框抬回 110° -> SUCCESS。
// 打散完成后由外层让本轮失败，再回到 SearchForTarget 重新找目标。
class ScatterAction : public BT::StatefulActionNode
{
public:
  ScatterAction(const std::string& name, const BT::NodeConfig& config,
                MotionPlanner* motion_planner, ros::Publisher* servo_pub,
                const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kBackoff,
    kBackoffSettle,
    kMidSettle,
    kPush,
    kPushSettle,
    kSpin,
    kRestSettle,
    kDone
  };

  void publish(double vx, double wz);
  void publishZero();
  void sendServo(double angle_deg);
  double movedSince(double x0, double y0) const;
  BT::NodeStatus finish(bool success, const std::string& reason);

  MotionPlanner* motion_planner_;
  ros::Publisher* servo_pub_;
  const WorldModel* world_;

  int servo_id_ = 2;
  double odom_timeout_ = 0.5;
  double backoff_speed_ = 0.15;
  double backoff_distance_ = 0.10;
  double backoff_settle_ = 0.2;
  double push_speed_ = 0.30;
  double push_distance_ = 0.10;
  double push_settle_ = 0.2;
  double mid_angle_deg_ = 145.0;
  double mid_settle_ = 0.5;
  double turn_deg_ = 360.0;
  double turn_wz_ = 1.0;
  int turn_dir_ = 1;
  double turn_timeout_ = 8.0;
  double rest_angle_deg_ = 110.0;
  double rest_settle_ = 0.5;
  double timeout_ = 30.0;

  Phase phase_ = Phase::kBackoff;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point spin_start_;
  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  bool have_move_start_ = false;
  double spin_last_yaw_ = 0.0;
  double spin_accum_rad_ = 0.0;
};

}  // namespace rescue_control
