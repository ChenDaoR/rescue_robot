#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 越障出发：低速直行 + 里程计航向闭环，过坎期间视觉不参与。
//
// 三轮全向过减速带时经常单轮先上，底盘会偏航；固定 vx 开环会越走越偏。
// 本节点用 odom_aligned 的 yaw 做 PD 保持起步航向：
//   - 小偏差：边走边修；
//   - 偏差超过 stop_threshold：先停车，让三轮落地，再原地转正后继续；
//   - 到达 distance 后做最后一次原地对准，满足 exit_tol 才返回成功，
//     避免歪着车头把控制权交给流程一。
// 里程计缺失/中断立即停车失败。
class DriveStraightYawHold : public BT::StatefulActionNode
{
public:
  DriveStraightYawHold(const std::string& name, const BT::NodeConfig& config,
                       MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingOdom,
    kDriving,
    kFinalAlign,
    kDone
  };

  // 直行阶段内部的修正模式。
  enum class DriveMode
  {
    kDrive,   // 边走边修
    kBrake,   // 发现大偏差，先停车
    kRotate,  // 原地转正
    kSettle   // 转正后停稳再走
  };

  void publish(double vx, double wz);
  void publishZero();
  void beginRun(const std::chrono::steady_clock::time_point& now);
  void updateYawRate();
  double yawError() const;
  double finalYawError() const;
  double driveDirection() const;
  double traveled() const;
  double pdWz(double error, double limit) const;
  const char* modeName(DriveMode mode) const;

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  double speed_ = 0.25;
  bool reverse_ = false;
  double distance_ = 0.7;
  double odom_timeout_ = 0.5;
  double timeout_ = 20.0;
  double yaw_kp_ = 2.0;
  double yaw_kd_ = 0.10;
  double yaw_rate_alpha_ = 0.3;
  double max_wz_ = 0.5;
  double deadband_rad_ = 0.014;       // 0.8 deg
  double stop_threshold_rad_ = 0.14;  // 8 deg
  double rotate_max_wz_ = 0.4;
  double stop_settle_ = 0.15;
  double exit_tol_rad_ = 0.052;       // 3 deg
  double align_timeout_ = 5.0;

  Phase phase_ = Phase::kWaitingOdom;
  DriveMode mode_ = DriveMode::kDrive;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point mode_since_;
  std::chrono::steady_clock::time_point align_start_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
  double start_yaw_ = 0.0;

  double yaw_rate_ = 0.0;
  double prev_yaw_ = 0.0;
  bool has_prev_yaw_ = false;
  std::chrono::steady_clock::time_point last_odom_rx_{};
  bool final_aligned_ = false;
};

}  // namespace rescue_control
