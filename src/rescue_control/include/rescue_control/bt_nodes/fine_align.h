#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 消费近距校准节点的 FineAlignFeedback：
// - 反馈必须持续新鲜，里程计必须可用；
// - 建议速度按端口限幅后下发；
// - ready_to_enclose 立即零速，再等 stop_settle 后返回 SUCCESS。
// 校准算法在独立节点里，本节点只做执行与安全兜底。
class FineAlign : public BT::StatefulActionNode
{
public:
  FineAlign(const std::string& name, const BT::NodeConfig& config,
            ros::Publisher* cmd_vel_pub, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingFeedback,
    kRunning,
    kStopping,
    kDone
  };

  void publish(double vx, double vy, double wz);
  void publishZero();

  ros::Publisher* cmd_vel_pub_;
  const WorldModel* world_;

  double feedback_timeout_ = 0.3;
  double wait_timeout_ = 3.0;
  double timeout_ = 15.0;
  double vx_max_ = 0.08;
  double vy_max_ = 0.08;
  double wz_max_ = 0.5;
  double min_confidence_ = 0.0;
  double stop_settle_ = 0.2;
  double odom_timeout_ = 0.5;

  Phase phase_ = Phase::kWaitingFeedback;
  bool saw_feedback_ = false;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point stop_start_;
};

}  // namespace rescue_control
