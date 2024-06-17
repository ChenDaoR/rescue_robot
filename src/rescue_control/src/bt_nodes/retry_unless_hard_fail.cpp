#include <rescue_control/bt_nodes/retry_unless_hard_fail.h>

namespace rescue_control
{

RetryUnlessHardFail::RetryUnlessHardFail(const std::string& name,
                                         const BT::NodeConfig& config)
  : BT::DecoratorNode(name, config)
{}

BT::PortsList RetryUnlessHardFail::providedPorts()
{
  return { BT::InputPort<bool>(
      "hard_fail", false,
      "when true after a child failure, stop retrying and fail") };
}

BT::NodeStatus RetryUnlessHardFail::tick()
{
  if (status() == BT::NodeStatus::IDLE)
  {
    setStatus(BT::NodeStatus::RUNNING);
    attempts_ = 0;
    ROS_INFO("[RetryUnlessHardFail:%s] start", name().c_str());
  }

  const BT::NodeStatus child_status = child()->executeTick();
  if (child_status == BT::NodeStatus::SUCCESS)
  {
    resetChild();
    ROS_INFO("[RetryUnlessHardFail:%s] child succeeded after %d failed "
             "attempt(s)", name().c_str(), attempts_);
    return BT::NodeStatus::SUCCESS;
  }

  if (child_status == BT::NodeStatus::FAILURE)
  {
    bool hard_fail = false;
    if (!getInput("hard_fail", hard_fail))
    {
      hard_fail = false;
    }
    resetChild();
    if (hard_fail)
    {
      ROS_ERROR("[RetryUnlessHardFail:%s] hard failure, stop retrying after "
                "%d failed attempt(s)", name().c_str(), attempts_ + 1);
      return BT::NodeStatus::FAILURE;
    }
    ++attempts_;
    ROS_WARN("[RetryUnlessHardFail:%s] child failed; retry #%d",
             name().c_str(), attempts_ + 1);
    return BT::NodeStatus::RUNNING;
  }

  return BT::NodeStatus::RUNNING;
}

void RetryUnlessHardFail::halt()
{
  BT::DecoratorNode::halt();
  ROS_WARN("[RetryUnlessHardFail:%s] halted after %d failed attempt(s)",
           name().c_str(), attempts_);
}

}  // namespace rescue_control
