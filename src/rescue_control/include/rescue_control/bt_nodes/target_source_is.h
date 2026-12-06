#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <string>

namespace rescue_control
{

// 条件节点：判断 SearchForTarget 写出的 target_source 是否等于 expected。
// 用于在 near（直接 FineAlign）和 far（ApproachBlock + FineAlign）之间选择。
class TargetSourceIs : public BT::SyncActionNode
{
public:
  TargetSourceIs(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("target_source",
                                        "near or far, from SearchForTarget"),
             BT::InputPort<std::string>("expected", "near",
                                        "value to compare against") };
  }

  BT::NodeStatus tick() override
  {
    std::string source;
    std::string expected;
    if (!getInput("target_source", source) ||
        !getInput("expected", expected))
    {
      ROS_ERROR("[TargetSourceIs:%s] missing input port", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (source == expected)
    {
      ROS_INFO("[TargetSourceIs:%s] source=%s", name().c_str(),
               source.c_str());
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }
};

}  // namespace rescue_control
