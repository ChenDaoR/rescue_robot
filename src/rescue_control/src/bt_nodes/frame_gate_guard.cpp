#include <rescue_control/bt_nodes/frame_gate_guard.h>

#include <cmath>
#include <string>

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

FrameGateGuard::FrameGateGuard(const std::string& name,
                               const BT::NodeConfig& config,
                               const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , world_(world)
{}

BT::PortsList FrameGateGuard::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.4,
                                 "max accepted frame gate feedback age, s"),
           BT::InputPort<double>("window", 0.5,
                                 "observation window before deciding, s"),
           BT::InputPort<int>("min_suitable", 2,
                              "min suitable samples needed inside the window"),
           BT::InputPort<int>("required_class", -1,
                              "require this keeper class in distinct detections; "
                              "-1 uses the standard confirmation"),
           BT::InputPort<double>("timeout", 3.0,
                                 "overall wait for frame gate feedback, s") };
}

BT::NodeStatus FrameGateGuard::onStart()
{
  if (!getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("window", window_) ||
      !getInput("min_suitable", min_suitable_) ||
      !getInput("required_class", required_class_) ||
      !getInput("timeout", timeout_))
  {
    ROS_ERROR("[FrameGateGuard:%s] missing input port", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (!std::isfinite(feedback_timeout_) || feedback_timeout_ <= 0.0 ||
      !std::isfinite(window_) || window_ <= 0.0 ||
      !std::isfinite(timeout_) || timeout_ <= 0.0)
  {
    ROS_ERROR("[FrameGateGuard:%s] invalid parameter", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (min_suitable_ < 1)
  {
    ROS_WARN("[FrameGateGuard:%s] invalid min_suitable %d, using 1",
             name().c_str(), min_suitable_);
    min_suitable_ = 1;
  }

  start_time_ = std::chrono::steady_clock::now();
  last_rx_seen_ = {};
  have_rx_ = false;
  suitable_hits_ = 0;
  last_counted_detection_ = 0;
  last_suitable_ = {};
  have_suitable_ = false;

  ROS_INFO("[FrameGateGuard:%s] verify single target before enclose: "
           "window=%.2f s min_suitable=%d timeout=%.1f s",
           name().c_str(), window_, min_suitable_, timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FrameGateGuard::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (secondsSince(start_time_) >= timeout_)
  {
    ROS_WARN("[FrameGateGuard:%s] no frame gate feedback within %.1f s",
             name().c_str(), timeout_);
    return BT::NodeStatus::FAILURE;
  }

  if (!world_->frameGateFresh(feedback_timeout_))
  {
    return BT::NodeStatus::RUNNING;
  }

  const FrameGateInfo& gate = world_->frameGate();
  const int in_frame = static_cast<int>(gate.inside_target_count) +
                       static_cast<int>(gate.partial_target_count);
  const bool strict = required_class_ >= 0;
  const bool strict_single = gate.valid && gate.frame_known && gate.suitable &&
      !gate.forbidden_blocked && in_frame == 1 &&
      gate.inside_other_count == 0 && gate.keeper_class_id == required_class_ &&
      gate.detection_seq != 0;
  if (!have_rx_ || gate.last_rx != last_rx_seen_)
  {
    have_rx_ = true;
    last_rx_seen_ = gate.last_rx;

    if (gate.valid)
    {
      if (!gate.frame_known)
      {
        ROS_WARN("[FrameGateGuard:%s] frame polygon not calibrated",
                 name().c_str());
        return BT::NodeStatus::FAILURE;
      }
      if (gate.forbidden_blocked || in_frame >= 2 ||
          gate.inside_other_count > 0)
      {
        ROS_WARN("[FrameGateGuard:%s] refuse to enclose: in_frame=%d "
                 "(inside=%d partial=%d) other=%d forbidden=%d",
                 name().c_str(), in_frame,
                 static_cast<int>(gate.inside_target_count),
                 static_cast<int>(gate.partial_target_count),
                 static_cast<int>(gate.inside_other_count),
                 gate.forbidden_blocked ? 1 : 0);
        return BT::NodeStatus::FAILURE;
      }
      const bool new_suitable = strict
          ? strict_single && gate.detection_seq != last_counted_detection_
          : gate.suitable;
      if (new_suitable)
      {
        last_counted_detection_ = gate.detection_seq;
        ++suitable_hits_;
        have_suitable_ = true;
        last_suitable_ = now;
        ROS_INFO("[FrameGateGuard:%s] suitable hit %d/%d (inside=%d "
                 "partial=%d)", name().c_str(), suitable_hits_, min_suitable_,
                 static_cast<int>(gate.inside_target_count),
                 static_cast<int>(gate.partial_target_count));
      }
    }
  }

  if (secondsSince(start_time_) < window_)
  {
    return BT::NodeStatus::RUNNING;
  }

  if (suitable_hits_ >= min_suitable_ && have_suitable_ &&
      (!strict || strict_single) &&
      secondsSince(last_suitable_) <= feedback_timeout_)
  {
    ROS_INFO("[FrameGateGuard:%s] confirmed single target: %d/%d suitable "
             "hits in %.2f s", name().c_str(), suitable_hits_, min_suitable_,
             secondsSince(start_time_));
    return BT::NodeStatus::SUCCESS;
  }

  ROS_WARN("[FrameGateGuard:%s] no stable single target in %.2f s "
           "(suitable hits=%d/%d)", name().c_str(), secondsSince(start_time_),
           suitable_hits_, min_suitable_);
  return BT::NodeStatus::FAILURE;
}

void FrameGateGuard::onHalted()
{
  ROS_WARN("[FrameGateGuard:%s] halted", name().c_str());
}

}  // namespace rescue_control
