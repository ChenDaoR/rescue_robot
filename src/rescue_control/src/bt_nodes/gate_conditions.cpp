#include <rescue_control/bt_nodes/gate_conditions.h>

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

GateCondition::GateCondition(const std::string& name,
                             const BT::NodeConfig& config,
                             const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , world_(world)
{}

BT::PortsList GateCondition::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.4,
                                 "max accepted frame gate feedback age, s"),
           BT::InputPort<double>("wait_timeout", 0.5,
                                 "max wait for a fresh frame gate sample, s"),
           BT::InputPort<int>("required_class", -1,
                              "required keeper class, -1 allows any"),
           BT::InputPort<int>("max_targets", 1,
                              "max in-frame target count for suitable") };
}

BT::NodeStatus GateCondition::onStart()
{
  if (!getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("wait_timeout", wait_timeout_) ||
      !getInput("required_class", required_class_) ||
      !getInput("max_targets", max_targets_))
  {
    ROS_ERROR("[%s:%s] missing input port", label(), name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (!std::isfinite(feedback_timeout_) || feedback_timeout_ <= 0.0 ||
      !std::isfinite(wait_timeout_) || wait_timeout_ <= 0.0)
  {
    ROS_ERROR("[%s:%s] invalid parameter", label(), name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (max_targets_ < 1)
  {
    ROS_WARN("[%s:%s] invalid max_targets %d, using 1", label(),
             name().c_str(), max_targets_);
    max_targets_ = 1;
  }

  start_time_ = std::chrono::steady_clock::now();
  wait_start_ = start_time_;
  last_log_ = start_time_;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GateCondition::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (world_->frameGateFresh(feedback_timeout_))
  {
    const FrameGateInfo& gate = world_->frameGate();
    if (!gate.valid)
    {
      ROS_WARN("[%s:%s] frame gate invalid (state=%s); condition failed",
               label(), name().c_str(), gate.state.c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (!gate.frame_known)
    {
      ROS_WARN("[%s:%s] frame polygon not calibrated", label(),
               name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (!gate.forbidden_blocked && matches(gate) &&
        (required_class_ < 0 || gate.keeper_class_id == required_class_))
    {
      ROS_INFO("[%s:%s] true: state=%s inside=%d partial=%d other=%d "
               "keeper_class=%d max_targets=%d gap=%+.3f",
               label(), name().c_str(), gate.state.c_str(),
               static_cast<int>(gate.inside_target_count),
               static_cast<int>(gate.partial_target_count),
               static_cast<int>(gate.inside_other_count),
               static_cast<int>(gate.keeper_class_id), max_targets_,
               gate.pair_gap);
      return BT::NodeStatus::SUCCESS;
    }
    ROS_INFO("[%s:%s] false: state=%s inside=%d partial=%d other=%d "
             "keeper_class=%d max_targets=%d gap=%+.3f",
             label(), name().c_str(), gate.state.c_str(),
             static_cast<int>(gate.inside_target_count),
             static_cast<int>(gate.partial_target_count),
             static_cast<int>(gate.inside_other_count),
             static_cast<int>(gate.keeper_class_id), max_targets_,
             gate.pair_gap);
    return BT::NodeStatus::FAILURE;
  }

  if (secondsSince(wait_start_) >= wait_timeout_)
  {
    ROS_WARN("[%s:%s] no fresh frame gate feedback within %.2f s",
             label(), name().c_str(), wait_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  if (secondsSince(last_log_) >= 0.5)
  {
    last_log_ = now;
    ROS_INFO("[%s:%s] waiting for fresh frame gate feedback (%.2f s)",
             label(), name().c_str(), secondsSince(wait_start_));
  }
  return BT::NodeStatus::RUNNING;
}

void GateCondition::onHalted()
{
  ROS_WARN("[%s:%s] halted", label(), name().c_str());
}

}  // namespace rescue_control
