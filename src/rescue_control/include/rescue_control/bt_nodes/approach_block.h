#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 追一个地图点直到停在 standoff 距离，并让目标位于车头 +x 方向。
// 目标点由 SelectTarget 写入黑板；靠近过程中用同类检测按位置门限关联并
// 做 EMA 刷新，短暂丢失靠里程计推算，超过 lock_timeout 才失败。
// 舵机保持 110° 常态，接近过程中可以用框自然推动物块。
class ApproachBlock : public BT::StatefulActionNode
{
public:
  ApproachBlock(const std::string& name, const BT::NodeConfig& config,
                MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingOdom,
    kRunning,
    kDone
  };

  void publish(double vx, double wz);
  void publishZero();
  void beginRun(const std::chrono::steady_clock::time_point& now);
  bool refreshTargetFromDetections(const std::chrono::steady_clock::time_point& now);
  void targetInBody(double& body_x, double& body_y) const;

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  double target_x_ = 0.0;
  double target_y_ = 0.0;
  int target_class_ = -1;
  double speed_ = 0.12;
  double gain_ = 1.0;
  double max_wz_ = 0.6;
  double standoff_ = 0.55;
  double align_tol_rad_ = 0.0872665;  // 5 deg, replaced by the port value
  double align_dwell_ = 0.2;
  double lock_gate_ = 0.15;
  double lock_timeout_ = 1.5;
  double odom_timeout_ = 0.5;
  double blocks_timeout_ = 0.4;
  double timeout_ = 20.0;
  double ema_alpha_ = 0.3;

  Phase phase_ = Phase::kWaitingOdom;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point last_seen_;
  bool locked_logged_ = false;
  bool aligning_ = false;
  std::chrono::steady_clock::time_point align_since_{};
};

}  // namespace rescue_control
