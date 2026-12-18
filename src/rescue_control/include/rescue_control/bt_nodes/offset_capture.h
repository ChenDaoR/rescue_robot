#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 两块有间隙时的偏移套取：按框口反馈给出的 adjust_vx/vy 方向，
// 每次走一小步并停稳复查，最多 max_steps 步。
//   - 任意一步后框口变为 suitable -> 返回 SUCCESS（交给落框前确认）；
//   - 方向不可用、不再 separable、或步数用完 -> 返回 FAILURE（转打散）。
// 本节点只做横向/纵向小位移，不做视觉闭环。
class OffsetCapture : public BT::StatefulActionNode
{
public:
  OffsetCapture(const std::string& name, const BT::NodeConfig& config,
                MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitFeedback,
    kCheck,
    kMove,
    kSettle,
    kDone
  };

  void publish(double vx, double vy);
  void publishZero();
  double movedSince(double x0, double y0) const;
  BT::NodeStatus finish(bool success, const std::string& reason);

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  double feedback_timeout_ = 0.4;
  double wait_timeout_ = 1.0;
  double odom_timeout_ = 0.5;
  double speed_ = 0.15;
  double step_distance_ = 0.05;
  int max_steps_ = 5;
  int required_class_ = -1;
  double settle_ = 0.3;
  double timeout_ = 15.0;

  Phase phase_ = Phase::kWaitFeedback;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double dir_x_ = 0.0;
  double dir_y_ = 0.0;
  int steps_ = 0;
};

}  // namespace rescue_control
