#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>
#include <cstdint>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 落框后的鲁棒性微转。
// 145° 框住后观察相机图像近端区域：若还有其他物块，朝这些物块
// 质心的相反方向自转一个固定小角度，避免框边蹭到邻块把车撑起；
// 视野里没有其他物块（或检测/里程计不可用）时直接跳过。
// 套取已经完成，本节点只做尽力而为的修正，任何异常都不让流程二失败。
class PostEncloseTurn : public BT::StatefulActionNode
{
public:
  PostEncloseTurn(const std::string& name, const BT::NodeConfig& config,
                  MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitFresh,
    kObserve,
    kTurn,
    kSettle,
    kDone
  };

  void publish(double wz);
  void publishZero();
  BT::NodeStatus skip(const std::string& reason);

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  bool enable_ = true;
  double detect_timeout_ = 0.3;
  double wait_timeout_ = 1.0;
  double window_ = 0.5;
  int min_hits_ = 2;
  double min_score_ = 0.5;
  int class_mask_ = 15;
  double center_u_ = 0.5;
  double center_v_ = 0.77;
  double min_v_ = 0.52;
  double direction_deadband_ = 0.02;
  double turn_deg_ = 6.0;
  double turn_wz_ = 0.25;
  double settle_ = 0.2;
  double timeout_ = 3.0;
  double odom_timeout_ = 0.5;

  Phase phase_ = Phase::kWaitFresh;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point observe_start_;
  std::chrono::steady_clock::time_point turn_start_;
  std::chrono::steady_clock::time_point settle_start_;
  std::chrono::steady_clock::time_point last_log_;

  uint64_t last_seq_ = 0;
  int other_hits_ = 0;
  double other_u_sum_ = 0.0;
  int turn_dir_ = 1;
  double turn_last_yaw_ = 0.0;
  double turn_accum_rad_ = 0.0;
};

}  // namespace rescue_control
