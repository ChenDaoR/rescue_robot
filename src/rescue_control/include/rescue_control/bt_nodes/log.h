#pragma once

#include <string>

#include <behaviortree_cpp/bt_factory.h>

namespace rescue_control
{

// 流程打点：tick 时以 INFO 打印 message 端口内容，然后返回 SUCCESS。
// 放在 Sequence 里时每次流程执行只 tick 一次；中止后流程重跑会再次打印。
class LogMessage : public BT::SyncActionNode
{
public:
  LogMessage(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("message", "", "log text") };
  }

  BT::NodeStatus tick() override;
};

}  // namespace rescue_control
