#include <rescue_control/bt_nodes/offset_capture.h>

#include <geometry_msgs/Twist.h>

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

OffsetCapture::OffsetCapture(const std::string& name,
                             const BT::NodeConfig& config,
                             MotionPlanner* motion_planner,
                             const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList OffsetCapture::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.4,
                                 "max accepted frame gate feedback age, s"),
           BT::InputPort<double>("wait_timeout", 1.0,
                                 "max wait for fresh frame gate feedback, s"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s"),
           BT::InputPort<double>("speed", 0.15,
                                 "offset move speed, m/s"),
           BT::InputPort<double>("step_distance", 0.05,
                                 "distance per offset step, m"),
           BT::InputPort<int>("max_steps", 5,
                              "maximum offset steps before giving up"),
           BT::InputPort<int>("required_class", -1,
                              "required keeper class, -1 allows any"),
           BT::InputPort<double>("settle", 0.3,
                                 "settle after each offset step, s"),
           BT::InputPort<double>("timeout", 15.0,
                                 "overall offset timeout, s") };
}

BT::NodeStatus OffsetCapture::onStart()
{
  if (!getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("wait_timeout", wait_timeout_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("speed", speed_) ||
      !getInput("step_distance", step_distance_) ||
      !getInput("max_steps", max_steps_) ||
      !getInput("required_class", required_class_) ||
      !getInput("settle", settle_) ||
      !getInput("timeout", timeout_))
  {
    ROS_ERROR("[OffsetCapture:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(feedback_timeout_) || !std::isfinite(wait_timeout_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(speed_) ||
      !std::isfinite(step_distance_) || !std::isfinite(settle_) ||
      !std::isfinite(timeout_) || feedback_timeout_ <= 0.0 ||
      wait_timeout_ <= 0.0 || odom_timeout_ <= 0.0 || speed_ <= 0.0 ||
      step_distance_ <= 0.0 || settle_ < 0.0 || timeout_ <= 0.0)
  {
    ROS_ERROR("[OffsetCapture:%s] invalid parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (max_steps_ < 0)
  {
    ROS_WARN("[OffsetCapture:%s] invalid max_steps %d, using 0",
             name().c_str(), max_steps_);
    max_steps_ = 0;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  phase_ = Phase::kWaitFeedback;
  steps_ = 0;
  dir_x_ = 0.0;
  dir_y_ = 0.0;
  publishZero();

  ROS_INFO("[OffsetCapture:%s] params: speed=%.3f m/s step=%.3f m max=%d "
           "settle=%.2f s timeout=%.1f s", name().c_str(), speed_,
           step_distance_, max_steps_, settle_, timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus OffsetCapture::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    return finish(false, "timeout");
  }

  const bool fresh = world_->frameGateFresh(feedback_timeout_);
  const FrameGateInfo& gate = world_->frameGate();
  const bool keeper_matches =
      required_class_ < 0 || gate.keeper_class_id == required_class_;

  switch (phase_)
  {
    case Phase::kWaitFeedback:
      publishZero();
      if (fresh)
      {
        phase_ = Phase::kCheck;
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(wait_start_) > wait_timeout_)
      {
        return finish(false, "no frame gate feedback");
      }
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[OffsetCapture:%s] waiting for frame gate feedback (%.1f s)",
                 name().c_str(), secondsSince(wait_start_));
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kCheck:
    {
      publishZero();
      if (!fresh)
      {
        return finish(false, "frame gate feedback stale");
      }
      if (!gate.valid)
      {
        return finish(false, "frame gate invalid (state=" + gate.state + ")");
      }
      if (!gate.frame_known)
      {
        return finish(false, "frame polygon not calibrated");
      }
      if (!keeper_matches)
      {
        return finish(false, "keeper does not match the required class");
      }
      if (gate.suitable)
      {
        return finish(true, "suitable after offset");
      }
      if (gate.separable && steps_ < max_steps_)
      {
        dir_x_ = gate.adjust_vx;
        dir_y_ = gate.adjust_vy;
        const double norm = std::hypot(dir_x_, dir_y_);
        if (norm < 0.2)
        {
          return finish(false, "offset direction unavailable");
        }
        dir_x_ /= norm;
        dir_y_ /= norm;
        ++steps_;
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        phase_ = Phase::kMove;
        ROS_INFO("[OffsetCapture:%s] step #%d/%d: state=%s inside=%d "
                 "partial=%d other=%d gap=%+.3f dir=(%.2f, %.2f)",
                 name().c_str(), steps_, max_steps_, gate.state.c_str(),
                 static_cast<int>(gate.inside_target_count),
                 static_cast<int>(gate.partial_target_count),
                 static_cast<int>(gate.inside_other_count), gate.pair_gap,
                 dir_x_, dir_y_);
        return BT::NodeStatus::RUNNING;
      }
      if (steps_ >= max_steps_)
      {
        return finish(false, "offset steps exhausted");
      }
      return finish(false, "not separable (state=" + gate.state + ")");
    }

    case Phase::kMove:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during offset move");
      }
      if (fresh && gate.valid && gate.suitable && keeper_matches)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kSettle;
        ROS_INFO("[OffsetCapture:%s] suitable during offset move; stop and "
                 "re-check", name().c_str());
        return BT::NodeStatus::RUNNING;
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= step_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kSettle;
        ROS_INFO("[OffsetCapture:%s] step #%d done: %.3f / %.3f m",
                 name().c_str(), steps_, moved, step_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(speed_ * dir_x_, speed_ * dir_y_);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[OffsetCapture:%s] moving %.3f / %.3f m, cmd=(%.3f, %.3f)",
                 name().c_str(), moved, step_distance_, speed_ * dir_x_,
                 speed_ * dir_y_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kSettle:
      publishZero();
      if (secondsSince(phase_start_) >= settle_)
      {
        phase_ = Phase::kCheck;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void OffsetCapture::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[OffsetCapture:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void OffsetCapture::publish(double vx, double vy)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  motion_planner_->publish(msg);
}

void OffsetCapture::publishZero()
{
  publish(0.0, 0.0);
}

double OffsetCapture::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

BT::NodeStatus OffsetCapture::finish(bool success, const std::string& reason)
{
  publishZero();
  phase_ = Phase::kDone;
  if (success)
  {
    ROS_INFO("[OffsetCapture:%s] success: %s (%d steps)", name().c_str(),
             reason.c_str(), steps_);
    return BT::NodeStatus::SUCCESS;
  }
  ROS_WARN("[OffsetCapture:%s] failure: %s (%d steps)", name().c_str(),
           reason.c_str(), steps_);
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
