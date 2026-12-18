#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二的自适应套取搜索：
//   - 框内恰好 1 块 -> 确认窗口内稳定出现、且没有出现两块 -> 成功，交给 FineAlign；
//   - 框内 2 块且间隙足够 -> 沿“远离另一块”的方向微调一小步；
//   - 其余情况（贴死/压框/多块/其他物块）-> 打散循环：
//       先后退一小段 -> 框降到中间角 145° -> 再前进一小段 ->
//       原地自转一周 -> 框抬回 110°；
//   循环直到框内只剩一个目标块，或达到次数/超时上限。
// 本节点同时控制底盘和舵机，是流程二里的一个完整技能；内部按步执行、可单独加载测试。
class AdaptiveCaptureSearch : public BT::StatefulActionNode
{
public:
  AdaptiveCaptureSearch(const std::string& name, const BT::NodeConfig& config,
                        MotionPlanner* motion_planner, ros::Publisher* servo_pub,
                        const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kHoldServo,
    kWaitFeedback,
    kCheck,
    kMicroMove,
    kMicroSettle,
    kConfirmSuitable,
    kScatterBackoff,
    kScatterBackoffSettle,
    kScatterMidSettle,
    kPush,
    kPushSettle,
    kScatterSpin,
    kScatterRestSettle,
    kDone
  };

  enum class Decision
  {
    kSuitable,
    kMicro,
    kScatter,
    kWait,
    kFail
  };

  void publish(double vx, double vy, double wz = 0.0);
  void publishZero();
  void sendServo(double angle_deg);
  double movedSince(double x0, double y0) const;
  BT::NodeStatus finish(bool success, const std::string& reason);
  Decision decide(const FrameGateInfo& gate, std::string& reason) const;

  MotionPlanner* motion_planner_;
  ros::Publisher* servo_pub_;
  const WorldModel* world_;

  double feedback_timeout_ = 0.4;
  double wait_timeout_ = 3.0;
  double odom_timeout_ = 0.5;
  int servo_id_ = 2;
  double hold_angle_deg_ = 110.0;
  double hold_settle_ = 0.3;
  double micro_speed_ = 0.04;
  double micro_step_distance_ = 0.02;
  int micro_max_steps_ = 3;
  double micro_settle_ = 0.3;
  double suitable_dwell_ = 0.2;
  int confirm_min_hits_ = 2;
  double backoff_speed_ = 0.10;
  double backoff_distance_ = 0.10;
  double backoff_settle_ = 0.2;
  double push_speed_ = 0.12;
  double push_distance_ = 0.06;
  double push_settle_ = 0.2;
  double scatter_mid_angle_deg_ = 145.0;
  double scatter_mid_settle_ = 0.5;
  double scatter_turn_deg_ = 360.0;
  double scatter_turn_wz_ = 1.0;
  int scatter_turn_dir_ = 1;
  double scatter_turn_timeout_ = 8.0;
  double scatter_rest_angle_deg_ = 110.0;
  double scatter_rest_settle_ = 0.5;
  int max_cycles_ = 3;
  double timeout_ = 30.0;

  Phase phase_ = Phase::kHoldServo;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point servo_settle_start_;
  std::chrono::steady_clock::time_point spin_start_time_;

  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double dir_x_ = 0.0;
  double dir_y_ = 0.0;
  double spin_last_yaw_ = 0.0;
  double spin_accum_rad_ = 0.0;
  int micro_steps_ = 0;
  int cycles_ = 0;
  bool saw_feedback_ = false;

  // suitable 确认窗口：窗口内统计命中数，出现两块/其他物块立即判失败。
  std::chrono::steady_clock::time_point confirm_start_;
  std::chrono::steady_clock::time_point confirm_last_rx_{};
  bool confirm_have_rx_ = false;
  int confirm_hits_ = 0;
  bool confirm_rejected_ = false;
  bool allow_suitable_ = true;
};

}  // namespace rescue_control
