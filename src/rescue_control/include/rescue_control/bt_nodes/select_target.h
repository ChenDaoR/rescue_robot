#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 从最新相机系检测中选一个可套取的目标，换算成 odom_aligned 地图点写到黑板。
// 选择顺序：孤立（isolation_radius 内邻居少）→ 距离近 → 置信度高。
// 纯计算节点，不发速度；每次 tick 重新评估一次。
class SelectTarget : public BT::SyncActionNode
{
public:
  SelectTarget(const std::string& name, const BT::NodeConfig& config,
               const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

}  // namespace rescue_control
