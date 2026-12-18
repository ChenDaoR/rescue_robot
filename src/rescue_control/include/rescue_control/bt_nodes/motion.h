#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/field_layout.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 按固定速度/角速度持续指定时间，期间每个 tick 重发指令。
// 完成、中止或参数非法时都会补发零速。
class CmdVelFor : public BT::StatefulActionNode
{
public:
  CmdVelFor(const std::string& name, const BT::NodeConfig& config,
            MotionPlanner* motion_planner);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void publish(double vx, double wz);
  void publishZero();

  MotionPlanner* motion_planner_;
  double vx_ = 0.0;
  double wz_ = 0.0;
  std::chrono::steady_clock::time_point deadline_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  bool started_ = false;
};

// 按里程计直线位移停车：从 onStart 记录的位姿起算，
// 位移达到 distance 米后补零速并返回 SUCCESS。
// 里程计缺失/超时/失联都会直接停车；不做位姿闭环，只做距离截止。
class CmdVelUntilDistance : public BT::StatefulActionNode
{
public:
  CmdVelUntilDistance(const std::string& name, const BT::NodeConfig& config,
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
  double traveled() const;

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  double vx_ = 0.0;
  double wz_ = 0.0;
  double distance_ = 0.0;
  double odom_timeout_ = 0.5;
  double timeout_ = 20.0;

  Phase phase_ = Phase::kWaitingOdom;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
};

// 供流程零、一联跑使用。按绝对地图位置收敛到场地中心。
class DriveToFieldCenter : public BT::StatefulActionNode
{
public:
  DriveToFieldCenter(const std::string& name, const BT::NodeConfig& config,
                     MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  BT::NodeStatus fail(const char* reason);

  MotionPlanner* motion_planner_;
  const WorldModel* world_;
  Pose2D goal_;
  double max_speed_ = 0.25;
  double pos_tol_ = 0.05;
  double timeout_ = 12.0;
  double odom_timeout_ = 0.5;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
};

}  // namespace rescue_control
