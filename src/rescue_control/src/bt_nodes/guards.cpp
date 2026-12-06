#include <rescue_control/bt_nodes/guards.h>

#include <ros/ros.h>

namespace rescue_control
{

VehicleOnline::VehicleOnline(const std::string& name, const BT::NodeConfig& config,
                             const WorldModel* world)
  : BT::ConditionNode(name, config)
  , world_(world)
{}

BT::NodeStatus VehicleOnline::tick()
{
  return world_->online() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

HostControlActive::HostControlActive(const std::string& name,
                                     const BT::NodeConfig& config,
                                     const WorldModel* world)
  : BT::ConditionNode(name, config)
  , world_(world)
{}

BT::NodeStatus HostControlActive::tick()
{
  return world_->source() == 1 ? BT::NodeStatus::SUCCESS
                               : BT::NodeStatus::FAILURE;
}

NotEmergedStop::NotEmergedStop(const std::string& name,
                               const BT::NodeConfig& config,
                               const WorldModel* world)
  : BT::ConditionNode(name, config)
  , world_(world)
{}

BT::NodeStatus NotEmergedStop::tick()
{
  return world_->estopped() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

FieldStatusKnown::FieldStatusKnown(const std::string& name,
                                   const BT::NodeConfig& config,
                                   const WorldModel* world)
  : BT::ConditionNode(name, config)
  , world_(world)
{}

BT::NodeStatus FieldStatusKnown::tick()
{
  return world_->fieldKnown() ? BT::NodeStatus::SUCCESS
                              : BT::NodeStatus::FAILURE;
}

BT::NodeStatus IdleAction::tick()
{
  if (!logged_)
  {
    logged_ = true;
    ROS_INFO("[Idle:%s] no active flow, standing by", name().c_str());
  }
  return BT::NodeStatus::SUCCESS;
}

}  // namespace rescue_control
