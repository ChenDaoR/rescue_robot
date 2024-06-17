#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

namespace rescue_control
{

// 单子节点循环重试：
//   - 子节点 SUCCESS -> 结束并返回 SUCCESS；
//   - 子节点 FAILURE -> 若 hard_fail 输入为 true，停止并返回 FAILURE；
//     否则把子节点复位后继续下一轮。
// 流程二用它表达“捕获失败无限重试，但 SearchForTarget 的 360° 无目标
// 作为硬失败终止整棵树”。
class RetryUnlessHardFail : public BT::DecoratorNode
{
public:
  RetryUnlessHardFail(const std::string& name, const BT::NodeConfig& config);

  static BT::PortsList providedPorts();
  void halt() override;

private:
  BT::NodeStatus tick() override;
  int attempts_ = 0;
};

}  // namespace rescue_control
