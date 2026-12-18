#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

namespace rescue_control
{

// 向 /decision/cmd_servo 发一条舵机角度指令，等待 settle 秒后返回 SUCCESS。
// 只负责"下发 + 等待"，不做角度闭环（下位机没有角度反馈）。
class ServoSet : public BT::StatefulActionNode
{
public:
  ServoSet(const std::string& name, const BT::NodeConfig& config,
           ros::Publisher* servo_pub);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  ros::Publisher* servo_pub_;
  int id_ = 2;
  double angle_deg_ = 110.0;
  double settle_ = 1.0;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point deadline_;
  bool started_ = false;
  bool waiting_ = false;
};

}  // namespace rescue_control
