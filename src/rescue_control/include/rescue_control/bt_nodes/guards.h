#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

class VehicleOnline : public BT::ConditionNode
{
public:
  VehicleOnline(const std::string& name, const BT::NodeConfig& config,
                const WorldModel* world);

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

class HostControlActive : public BT::ConditionNode
{
public:
  HostControlActive(const std::string& name, const BT::NodeConfig& config,
                    const WorldModel* world);

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

class NotEmergedStop : public BT::ConditionNode
{
public:
  NotEmergedStop(const std::string& name, const BT::NodeConfig& config,
                 const WorldModel* world);

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

class FieldStatusKnown : public BT::ConditionNode
{
public:
  FieldStatusKnown(const std::string& name, const BT::NodeConfig& config,
                   const WorldModel* world);

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

// 任务逻辑的占位节点：本阶段不产生任何动作。
class IdleAction : public BT::SyncActionNode
{
public:
  IdleAction(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {}

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override { return BT::NodeStatus::SUCCESS; }
};

}  // namespace rescue_control
