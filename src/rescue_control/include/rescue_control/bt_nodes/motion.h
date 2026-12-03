#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

namespace rescue_control
{

// 按固定速度/角速度持续指定时间，期间每个 tick 重发指令。
// 完成、中止或参数非法时都会补发零速。
class CmdVelFor : public BT::StatefulActionNode
{
public:
  CmdVelFor(const std::string& name, const BT::NodeConfig& config,
            ros::Publisher* cmd_vel_pub);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void publish(double vx, double wz);
  void publishZero();

  ros::Publisher* cmd_vel_pub_;
  double vx_ = 0.0;
  double wz_ = 0.0;
  std::chrono::steady_clock::time_point deadline_;
};

}  // namespace rescue_control
