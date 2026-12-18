#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 套取前的最终框口复核（放在 FineAlign 之后、抬框下落之前）。
// 在一个观察窗口内统计框口判定：只要出现过“框内/压边目标 > max_targets”
// （例如相邻物块的检测时隐时现），立即失败，交给外层重试重新找目标，
// 避免一次把超量物块框进去。首轮 max_targets=1，后续轮次允许多块。
// 窗口内至少命中 min_suitable 次 suitable 才放行。
// 本节点只读 WorldModel，不发任何运动指令。
class FrameGateGuard : public BT::StatefulActionNode
{
public:
  FrameGateGuard(const std::string& name, const BT::NodeConfig& config,
                 WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  WorldModel* world_;

  double feedback_timeout_ = 0.4;
  double window_ = 0.5;
  int min_suitable_ = 2;
  int required_class_ = -1;
  int max_targets_ = 1;
  double timeout_ = 3.0;

  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_rx_seen_{};
  bool have_rx_ = false;
  int suitable_hits_ = 0;
  uint64_t last_counted_detection_ = 0;
  std::chrono::steady_clock::time_point last_suitable_{};
  bool have_suitable_ = false;
};

}  // namespace rescue_control
