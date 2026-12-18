#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二的定向撞击打散：
//   后退一小段 -> 借 near_align 的图像误差原地转正 -> 框落 145° ->
//   沿车头直行推出 bump_distance（不含退开回程）-> 退出后退 -> 抬框 110° ->
//   后退直到 /decision/frame_gate_feedback 的框取范围内没有物块
//   （inside_target_count + partial_target_count + inside_other_count 为 0）即完成；
//   发现目标后的第一次撞击，或抬框后仍检测到框内有物块（没打散）时，
//   不再查询框口，按 clear_fixed_backoff 固定后退。
// 框口清空或固定后退完成后结束，由外层 ForceFailure 让本轮失败，回到 SearchForTarget 重新判定。
// 对准源是 fine_align_feedback 的 err_u：near_align 每 20 Hz 发布，只认目标类
// 检测，不受框口 state（other_block / pair_tight）影响，框内有别的块时也能用。
class BumpTarget : public BT::StatefulActionNode
{
public:
  BumpTarget(const std::string& name, const BT::NodeConfig& config,
             MotionPlanner* motion_planner, ros::Publisher* servo_pub,
             WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitFeedback,
    kBackoff,
    kBackoffSettle,
    kAlign,
    kServoSettle,
    kBump,
    kBumpSettle,
    kExitBackoff,
    kRestServoSettle,
    kClearBackoff,
    kDone
  };

  void publish(double vx, double wz);
  void publishZero();
  void sendServo(double angle_deg);
  double movedSince(double x0, double y0) const;
  BT::NodeStatus finish(bool success, const std::string& reason);

  MotionPlanner* motion_planner_;
  ros::Publisher* servo_pub_;
  WorldModel* world_;

  int servo_id_ = 2;
  double odom_timeout_ = 0.5;
  double angle_deg_ = 145.0;
  double servo_settle_ = 0.2;
  double feedback_timeout_ = 0.3;
  double wait_timeout_ = 1.0;
  double min_confidence_ = 0.3;
  double align_tol_ = 0.05;
  double align_gain_ = 2.0;
  double align_max_wz_ = 0.6;
  double align_timeout_ = 4.0;
  double backoff_distance_ = 0.12;
  double backoff_speed_ = 0.15;
  double backoff_settle_ = 0.1;
  double bump_distance_ = 0.20;
  double bump_speed_ = 0.35;
  double bump_yaw_gain_ = 2.0;
  double bump_max_wz_ = 0.4;
  double bump_settle_ = 0.1;
  double exit_backoff_distance_ = 0.03;
  double exit_backoff_speed_ = 0.15;
  double timeout_ = 35.0;

  double rest_angle_deg_ = 110.0;
  double rest_settle_ = 0.4;
  double clear_backoff_speed_ = 0.20;
  double clear_backoff_max_ = 0.08;
  double clear_fixed_backoff_ = 0.08;
  double clear_dwell_ = 0.15;
  int max_attempts_ = 3;

  Phase phase_ = Phase::kWaitFeedback;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point clear_since_;
  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double yaw0_ = 0.0;
  // 对准时锁定初始 err_v：转向只会让 bbox 横向移动，纵向突变说明
  // 跟踪目标换成了另一块，这一帧就不参与对准。
  double ref_v_ = 0.0;
  bool have_ref_ = false;
  double bumped_m_ = 0.0;
  // 撞不动检测：车顶住块时里程计不再增长，不能一直推到总超时。
  std::chrono::steady_clock::time_point stall_time_;
  double last_progress_ = 0.0;
  // 本次前进前已经退开的距离：前进总里程 = 退开回程 + 有效推进距离。
  double bump_runup_ = 0.0;
  double bump_forward_target_ = 0.0;
  // 框口判定范围连续为空计时，用于避免单帧抖动提前结束。
  bool have_clear_ = false;
  // 发现目标后的第一次撞击，或抬框后仍检测到框内有物块（没打散）时，
  // 后续按固定距离后退，不再用框口限制后退。
  bool first_bump_attempt_ = false;
  bool clear_use_fixed_ = false;
};

}  // namespace rescue_control
