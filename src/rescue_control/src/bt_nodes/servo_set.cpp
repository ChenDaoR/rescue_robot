#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/servo_set.h>

#include <rescue_control/ServoCommand.h>

#include <cmath>

namespace rescue_control
{

namespace
{

double secondsSince(const std::chrono::steady_clock::time_point& t)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t)
      .count();
}

}  // namespace

ServoSet::ServoSet(const std::string& name, const BT::NodeConfig& config,
                   ros::Publisher* servo_pub)
  : BT::StatefulActionNode(name, config)
  , servo_pub_(servo_pub)
{}

BT::PortsList ServoSet::providedPorts()
{
  return { BT::InputPort<int>("id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("angle_deg", 110.0, "target angle, degrees"),
           BT::InputPort<double>("settle", 1.0,
                                 "wait after sending, seconds") };
}

BT::NodeStatus ServoSet::onStart()
{
  if (!getInput("id", id_) || !getInput("angle_deg", angle_deg_) ||
      !getInput("settle", settle_))
  {
    ROS_ERROR("[ServoSet:%s] missing input port", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(angle_deg_) || !std::isfinite(settle_))
  {
    ROS_ERROR("[ServoSet:%s] non-finite parameter (angle=%f settle=%f)",
              name().c_str(), angle_deg_, settle_);
    return BT::NodeStatus::FAILURE;
  }
  if (id_ != 1 && id_ != 2)
  {
    ROS_ERROR("[ServoSet:%s] invalid servo id %d (1 or 2)", name().c_str(), id_);
    return BT::NodeStatus::FAILURE;
  }
  if (!servoAngleAllowed(id_, angle_deg_))
  {
    ROS_ERROR("[ServoSet:%s] angle %.1f deg outside allowed range",
              name().c_str(), angle_deg_);
    return BT::NodeStatus::FAILURE;
  }
  if (settle_ < 0.0)
  {
    ROS_WARN("[ServoSet:%s] negative settle %.2f s, using 0", name().c_str(),
             settle_);
    settle_ = 0.0;
  }

  rescue_control::ServoCommand msg;
  msg.id = static_cast<uint8_t>(id_);
  msg.angle_deg = static_cast<float>(angle_deg_);
  servo_pub_->publish(msg);

  ROS_INFO("[ServoSet:%s] command servo %d -> %.1f deg, settle %.2f s",
           name().c_str(), id_, angle_deg_, settle_);

  start_time_ = std::chrono::steady_clock::now();
  deadline_ = start_time_ +
              std::chrono::milliseconds(static_cast<long>(settle_ * 1000.0));
  started_ = true;
  waiting_ = settle_ > 0.0;

  if (!waiting_)
  {
    started_ = false;
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ServoSet::onRunning()
{
  if (!waiting_)
  {
    return BT::NodeStatus::SUCCESS;
  }
  if (std::chrono::steady_clock::now() >= deadline_)
  {
    waiting_ = false;
    started_ = false;
    ROS_INFO("[ServoSet:%s] settle done after %.2f s", name().c_str(),
             secondsSince(start_time_));
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void ServoSet::onHalted()
{
  if (started_)
  {
    started_ = false;
    waiting_ = false;
    ROS_WARN("[ServoSet:%s] halted while settling; command was already sent",
             name().c_str());
  }
}

}  // namespace rescue_control
