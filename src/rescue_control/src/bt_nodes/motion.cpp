#include <rescue_control/bt_nodes/motion.h>

#include <geometry_msgs/Twist.h>

#include <cmath>

namespace rescue_control
{

CmdVelFor::CmdVelFor(const std::string& name, const BT::NodeConfig& config,
                     ros::Publisher* cmd_vel_pub)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
{}

BT::PortsList CmdVelFor::providedPorts()
{
  return { BT::InputPort<double>("vx", 0.0, "linear velocity, m/s"),
           BT::InputPort<double>("wz", 0.0, "angular velocity, rad/s"),
           BT::InputPort<double>("duration", 3.0, "duration, seconds") };
}

BT::NodeStatus CmdVelFor::onStart()
{
  double duration = 0.0;
  if (!getInput("vx", vx_) || !getInput("wz", wz_) ||
      !getInput("duration", duration))
  {
    ROS_ERROR("[CmdVelFor] missing input port");
    publishZero();
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(duration) || duration <= 0.0)
  {
    publishZero();
    return BT::NodeStatus::SUCCESS;
  }

  deadline_ = std::chrono::steady_clock::now() +
              std::chrono::milliseconds(static_cast<long>(duration * 1000.0));
  publish(vx_, wz_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CmdVelFor::onRunning()
{
  if (std::chrono::steady_clock::now() >= deadline_)
  {
    publishZero();
    return BT::NodeStatus::SUCCESS;
  }
  publish(vx_, wz_);
  return BT::NodeStatus::RUNNING;
}

void CmdVelFor::onHalted()
{
  publishZero();
}

void CmdVelFor::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  cmd_vel_pub_->publish(msg);
}

void CmdVelFor::publishZero()
{
  publish(0.0, 0.0);
}

}  // namespace rescue_control
