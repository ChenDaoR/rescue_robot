#include <rescue_control/bt_nodes/log.h>

#include <ros/ros.h>

namespace rescue_control
{

BT::NodeStatus LogMessage::tick()
{
  std::string message;
  if (!getInput("message", message))
  {
    ROS_ERROR("[LogMessage:%s] missing input [message]", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  ROS_INFO("[%s] %s", name().c_str(), message.c_str());
  return BT::NodeStatus::SUCCESS;
}

}  // namespace rescue_control
