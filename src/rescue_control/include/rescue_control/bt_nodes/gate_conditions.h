#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二框口判定的两个条件节点：读取最新 FrameGateFeedback。
// 最多等待 wait_timeout 获取一帧新鲜反馈；新鲜但不满足条件就立即失败，
// 让 Fallback 继续尝试下一个分支（偏移或打散）。
class GateCondition : public BT::StatefulActionNode
{
public:
  GateCondition(const std::string& name, const BT::NodeConfig& config,
                const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

protected:
  virtual bool matches(const FrameGateInfo& gate) const = 0;
  virtual const char* label() const = 0;
  int maxTargets() const { return max_targets_; }

private:
  const WorldModel* world_;
  double feedback_timeout_ = 0.4;
  double wait_timeout_ = 0.5;
  int required_class_ = -1;
  int max_targets_ = 1;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point last_log_;
};

class GateSuitable : public GateCondition
{
public:
  GateSuitable(const std::string& name, const BT::NodeConfig& config,
               const WorldModel* world)
    : GateCondition(name, config, world)
  {}

  static BT::PortsList providedPorts()
  {
    return GateCondition::providedPorts();
  }

protected:
  bool matches(const FrameGateInfo& gate) const override
  {
    const int in_frame = static_cast<int>(gate.inside_target_count) +
                         static_cast<int>(gate.partial_target_count);
    return gate.suitable && in_frame >= 1 && in_frame <= maxTargets();
  }
  const char* label() const override { return "GateSuitable"; }
};

class GateSeparable : public GateCondition
{
public:
  GateSeparable(const std::string& name, const BT::NodeConfig& config,
                const WorldModel* world)
    : GateCondition(name, config, world)
  {}

  static BT::PortsList providedPorts()
  {
    return GateCondition::providedPorts();
  }

protected:
  bool matches(const FrameGateInfo& gate) const override
  {
    return gate.separable;
  }
  const char* label() const override { return "GateSeparable"; }
};

}  // namespace rescue_control
