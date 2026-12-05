#include <rescue_control/bt_nodes/fine_align.h>

#include <geometry_msgs/Twist.h>

#include <algorithm>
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

FineAlign::FineAlign(const std::string& name, const BT::NodeConfig& config,
                     ros::Publisher* cmd_vel_pub, const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
  , world_(world)
{}

BT::PortsList FineAlign::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.3,
                                 "max accepted feedback age, seconds"),
           BT::InputPort<double>("wait_timeout", 3.0,
                                 "max wait for the first feedback, seconds"),
           BT::InputPort<double>("timeout", 15.0,
                                 "overall fine-align timeout, seconds"),
           BT::InputPort<double>("vx_max", 0.08,
                                 "forward velocity clamp, m/s"),
           BT::InputPort<double>("vy_max", 0.08,
                                 "lateral velocity clamp, m/s"),
           BT::InputPort<double>("wz_max", 0.5,
                                 "angular velocity clamp, rad/s"),
           BT::InputPort<double>("min_confidence", 0.0,
                                 "minimum feedback confidence for ready"),
           BT::InputPort<double>("stop_settle", 0.2,
                                 "zero-speed settle before success, seconds"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds") };
}

BT::NodeStatus FineAlign::onStart()
{
  if (!getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("wait_timeout", wait_timeout_) ||
      !getInput("timeout", timeout_) ||
      !getInput("vx_max", vx_max_) ||
      !getInput("vy_max", vy_max_) ||
      !getInput("wz_max", wz_max_) ||
      !getInput("min_confidence", min_confidence_) ||
      !getInput("stop_settle", stop_settle_) ||
      !getInput("odom_timeout", odom_timeout_))
  {
    ROS_ERROR("[FineAlign:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(feedback_timeout_) || !std::isfinite(wait_timeout_) ||
      !std::isfinite(timeout_) || !std::isfinite(vx_max_) ||
      !std::isfinite(vy_max_) || !std::isfinite(wz_max_) ||
      !std::isfinite(min_confidence_) || !std::isfinite(stop_settle_) ||
      !std::isfinite(odom_timeout_))
  {
    ROS_ERROR("[FineAlign:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (feedback_timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid feedback_timeout %.2f, using 0.3",
             name().c_str(), feedback_timeout_);
    feedback_timeout_ = 0.3;
  }
  if (wait_timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid wait_timeout %.2f, using 3.0",
             name().c_str(), wait_timeout_);
    wait_timeout_ = 3.0;
  }
  if (timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid timeout %.1f, using 15 s",
             name().c_str(), timeout_);
    timeout_ = 15.0;
  }
  if (vx_max_ <= 0.0 || vy_max_ <= 0.0 || wz_max_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid velocity clamp (vx=%.3f vy=%.3f wz=%.3f), "
             "using 0.08/0.08/0.5", name().c_str(), vx_max_, vy_max_, wz_max_);
    vx_max_ = 0.08;
    vy_max_ = 0.08;
    wz_max_ = 0.5;
  }
  if (min_confidence_ < 0.0 || min_confidence_ > 1.0)
  {
    ROS_WARN("[FineAlign:%s] invalid min_confidence %.2f, using 0.0",
             name().c_str(), min_confidence_);
    min_confidence_ = 0.0;
  }
  if (stop_settle_ < 0.0)
  {
    stop_settle_ = 0.0;
  }
  if (odom_timeout_ <= 0.0)
  {
    odom_timeout_ = 0.5;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  saw_feedback_ = false;
  phase_ = Phase::kWaitingFeedback;
  publishZero();

  ROS_INFO("[FineAlign:%s] params: feedback_timeout=%.2f s wait_timeout=%.2f s "
           "timeout=%.1f s clamp vx=%.3f vy=%.3f wz=%.3f min_conf=%.2f "
           "stop_settle=%.2f s", name().c_str(), feedback_timeout_,
           wait_timeout_, timeout_, vx_max_, vy_max_, wz_max_,
           min_confidence_, stop_settle_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FineAlign::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (phase_ == Phase::kStopping)
  {
    publishZero();
    if (secondsSince(stop_start_) >= stop_settle_)
    {
      phase_ = Phase::kDone;
      ROS_INFO("[FineAlign:%s] stopped and ready after %.2f s",
               name().c_str(), secondsSince(start_time_));
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] odometry stale (> %.2f s), stopping",
              name().c_str(), odom_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  const FineAlignInfo& feedback = world_->fineAlign();
  const bool fresh = world_->fineAlignFresh(feedback_timeout_);

  if (fresh)
  {
    if (!saw_feedback_)
    {
      saw_feedback_ = true;
      phase_ = Phase::kRunning;
      ROS_INFO("[FineAlign:%s] feedback received: state=%s valid=%d ready=%d "
               "confidence=%.2f", name().c_str(), feedback.state.c_str(),
               feedback.valid ? 1 : 0, feedback.ready ? 1 : 0,
               feedback.confidence);
    }

    if (feedback.ready && feedback.confidence >= min_confidence_)
    {
      publishZero();
      ROS_INFO("[FineAlign:%s] ready_to_enclose: state=%s confidence=%.2f; "
               "zero velocity, settling %.2f s", name().c_str(),
               feedback.state.c_str(), feedback.confidence, stop_settle_);
      if (stop_settle_ <= 0.0)
      {
        phase_ = Phase::kDone;
        return BT::NodeStatus::SUCCESS;
      }
      phase_ = Phase::kStopping;
      stop_start_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (feedback.valid)
    {
      const double vx = std::clamp(feedback.vx, -vx_max_, vx_max_);
      const double vy = std::clamp(feedback.vy, -vy_max_, vy_max_);
      const double wz = std::clamp(feedback.wz, -wz_max_, wz_max_);
      publish(vx, vy, wz);

      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[FineAlign:%s] state=%s conf=%.2f raw=(%.3f, %.3f, %.3f) "
                 "cmd=(%.3f, %.3f, %.3f)", name().c_str(),
                 feedback.state.c_str(), feedback.confidence, feedback.vx,
                 feedback.vy, feedback.wz, vx, vy, wz);
      }
    }
    else
    {
      publishZero();
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[FineAlign:%s] feedback invalid (state=%s), holding zero",
                 name().c_str(), feedback.state.c_str());
      }
    }
  }
  else if (!saw_feedback_)
  {
    if (secondsSince(wait_start_) > wait_timeout_)
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_ERROR("[FineAlign:%s] no FineAlignFeedback after %.1f s; "
                "is near_align_node running and publishing to the right topic?",
                name().c_str(), secondsSince(wait_start_));
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[FineAlign:%s] waiting for FineAlignFeedback (%.1f s)",
               name().c_str(), secondsSince(wait_start_));
    }
  }
  else
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] feedback stale (> %.2f s), stopping",
              name().c_str(), feedback_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] timeout after %.1f s without ready_to_enclose",
              name().c_str(), secondsSince(start_time_));
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void FineAlign::onHalted()
{
  publishZero();
  if (phase_ == Phase::kWaitingFeedback || phase_ == Phase::kRunning ||
      phase_ == Phase::kStopping)
  {
    ROS_WARN("[FineAlign:%s] halted after %.2f s (phase=%d)", name().c_str(),
             secondsSince(start_time_), static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void FineAlign::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  cmd_vel_pub_->publish(msg);
}

void FineAlign::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

}  // namespace rescue_control
