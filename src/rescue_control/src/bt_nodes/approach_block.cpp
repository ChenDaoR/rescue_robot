#include <rescue_control/bt_nodes/approach_block.h>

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

ApproachBlock::ApproachBlock(const std::string& name,
                             const BT::NodeConfig& config,
                             MotionPlanner* motion_planner,
                             const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList ApproachBlock::providedPorts()
{
  return { BT::InputPort<double>("target_x", 0.0, "target map x, meters"),
           BT::InputPort<double>("target_y", 0.0, "target map y, meters"),
           BT::InputPort<int>("target_class", -1, "target class id"),
           BT::InputPort<double>("speed", 0.12, "approach speed, m/s"),
           BT::InputPort<double>("gain", 1.0,
                                 "angular velocity per radian of bearing"),
           BT::InputPort<double>("max_wz", 0.6,
                                 "angular velocity clamp, rad/s"),
           BT::InputPort<double>("standoff", 0.55,
                                 "stop distance to target, meters"),
           BT::InputPort<double>("align_tol_deg", 5.0,
                                 "bearing tolerance at stop, degrees"),
           BT::InputPort<double>("align_dwell", 0.2,
                                 "time inside tolerance before success, s"),
           BT::InputPort<double>("lock_gate", 0.15,
                                 "association gate around target point, meters"),
           BT::InputPort<double>("lock_timeout", 1.5,
                                 "max time without a matching detection, s"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("blocks_timeout", 0.4,
                                 "max accepted detection age, seconds"),
           BT::InputPort<double>("timeout", 20.0,
                                 "overall approach timeout, seconds"),
           BT::InputPort<double>("ema_alpha", 0.3,
                                 "target point EMA coefficient (0, 1]") };
}

BT::NodeStatus ApproachBlock::onStart()
{
  double align_tol_deg = 5.0;
  if (!getInput("target_x", target_x_) ||
      !getInput("target_y", target_y_) ||
      !getInput("target_class", target_class_) ||
      !getInput("speed", speed_) ||
      !getInput("gain", gain_) ||
      !getInput("max_wz", max_wz_) ||
      !getInput("standoff", standoff_) ||
      !getInput("align_tol_deg", align_tol_deg) ||
      !getInput("align_dwell", align_dwell_) ||
      !getInput("lock_gate", lock_gate_) ||
      !getInput("lock_timeout", lock_timeout_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("blocks_timeout", blocks_timeout_) ||
      !getInput("timeout", timeout_) ||
      !getInput("ema_alpha", ema_alpha_))
  {
    ROS_ERROR("[ApproachBlock:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(target_x_) || !std::isfinite(target_y_) ||
      !std::isfinite(speed_) || !std::isfinite(gain_) ||
      !std::isfinite(max_wz_) || !std::isfinite(standoff_) ||
      !std::isfinite(align_tol_deg) || !std::isfinite(align_dwell_) ||
      !std::isfinite(lock_gate_) || !std::isfinite(lock_timeout_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(blocks_timeout_) ||
      !std::isfinite(timeout_) || !std::isfinite(ema_alpha_))
  {
    ROS_ERROR("[ApproachBlock:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (target_class_ < 0)
  {
    ROS_ERROR("[ApproachBlock:%s] target_class=%d not set (run SelectTarget first)",
              name().c_str(), target_class_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (speed_ <= 0.0)
  {
    ROS_ERROR("[ApproachBlock:%s] speed %.3f m/s <= 0", name().c_str(), speed_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (gain_ <= 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid gain %.2f, using 1.0",
             name().c_str(), gain_);
    gain_ = 1.0;
  }
  if (max_wz_ <= 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid max_wz %.2f, using 0.6",
             name().c_str(), max_wz_);
    max_wz_ = 0.6;
  }
  if (standoff_ < 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid standoff %.2f, using 0.55",
             name().c_str(), standoff_);
    standoff_ = 0.55;
  }
  if (align_tol_deg <= 0.0 || align_tol_deg > 90.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid align_tol %.1f deg, using 5",
             name().c_str(), align_tol_deg);
    align_tol_deg = 5.0;
  }
  if (align_dwell_ < 0.0)
  {
    align_dwell_ = 0.0;
  }
  if (lock_gate_ <= 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid lock_gate %.2f, using 0.15",
             name().c_str(), lock_gate_);
    lock_gate_ = 0.15;
  }
  if (lock_timeout_ <= 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid lock_timeout %.2f, using 1.5",
             name().c_str(), lock_timeout_);
    lock_timeout_ = 1.5;
  }
  if (odom_timeout_ <= 0.0)
  {
    odom_timeout_ = 0.5;
  }
  if (blocks_timeout_ <= 0.0)
  {
    blocks_timeout_ = 0.4;
  }
  if (timeout_ <= 0.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid timeout %.1f, using 20 s",
             name().c_str(), timeout_);
    timeout_ = 20.0;
  }
  if (ema_alpha_ <= 0.0 || ema_alpha_ > 1.0)
  {
    ROS_WARN("[ApproachBlock:%s] invalid ema_alpha %.2f, using 0.3",
             name().c_str(), ema_alpha_);
    ema_alpha_ = 0.3;
  }

  align_tol_rad_ = align_tol_deg * M_PI / 180.0;

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  last_seen_ = now;
  locked_logged_ = false;
  aligning_ = false;
  phase_ = Phase::kWaitingOdom;
  publishZero();

  ROS_INFO("[ApproachBlock:%s] params: speed=%.3f m/s gain=%.2f max_wz=%.2f "
           "standoff=%.2f m align_tol=%.1f deg dwell=%.2f s lock_gate=%.2f m "
           "lock_timeout=%.2f s", name().c_str(), speed_, gain_, max_wz_,
           standoff_, align_tol_deg, align_dwell_, lock_gate_, lock_timeout_);

  if (world_->odomFresh(odom_timeout_))
  {
    beginRun(now);
  }
  else
  {
    ROS_WARN("[ApproachBlock:%s] waiting for odometry (max age %.2f s)",
             name().c_str(), odom_timeout_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ApproachBlock::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kWaitingOdom)
  {
    if (world_->odomFresh(odom_timeout_))
    {
      beginRun(now);
      return BT::NodeStatus::RUNNING;
    }
    const double waited = secondsSince(wait_start_);
    if (waited > 5.0)
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_ERROR("[ApproachBlock:%s] odometry not available after %.1f s, "
                "aborting", name().c_str(), waited);
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[ApproachBlock:%s] still waiting for odometry (%.1f s)",
               name().c_str(), waited);
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ != Phase::kRunning)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[ApproachBlock:%s] odometry stale (> %.2f s), stopping",
              name().c_str(), odom_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  refreshTargetFromDetections(now);

  if (secondsSince(last_seen_) > lock_timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[ApproachBlock:%s] target lost for %.2f s (> %.2f s), stopping; "
              "last target map=(%.2f, %.2f)", name().c_str(),
              secondsSince(last_seen_), lock_timeout_, target_x_, target_y_);
    return BT::NodeStatus::FAILURE;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[ApproachBlock:%s] timeout after %.1f s; target map=(%.2f, %.2f)",
              name().c_str(), secondsSince(start_time_), target_x_, target_y_);
    return BT::NodeStatus::FAILURE;
  }

  double body_x = 0.0;
  double body_y = 0.0;
  targetInBody(body_x, body_y);
  const double range = std::hypot(body_x, body_y);
  const double bearing = std::atan2(body_y, body_x);

  const bool in_standoff = range <= standoff_;
  const bool aligned = std::fabs(bearing) <= align_tol_rad_;

  double vx_cmd = 0.0;
  double wz_cmd = 0.0;

  if (in_standoff && aligned)
  {
    if (!aligning_)
    {
      aligning_ = true;
      align_since_ = now;
      ROS_INFO("[ApproachBlock:%s] inside standoff and aligned: range=%.2f m "
               "bearing=%.1f deg, dwell %.2f s", name().c_str(), range,
               bearing * 180.0 / M_PI, align_dwell_);
    }
    if (secondsSince(align_since_) >= align_dwell_)
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_INFO("[ApproachBlock:%s] approach done: range=%.2f m bearing=%.1f deg "
               "after %.2f s", name().c_str(), range, bearing * 180.0 / M_PI,
               secondsSince(start_time_));
      return BT::NodeStatus::SUCCESS;
    }
    publishZero();
  }
  else
  {
    aligning_ = false;
    vx_cmd = speed_;
    wz_cmd = std::clamp(gain_ * bearing, -max_wz_, max_wz_);
    if (in_standoff || std::fabs(bearing) > 0.785398)  // 45 deg
    {
      vx_cmd = 0.0;
    }
    publish(vx_cmd, wz_cmd);
  }

  if (secondsSince(last_log_) >= 0.5)
  {
    last_log_ = now;
    ROS_INFO("[ApproachBlock:%s] range=%.2f m bearing=%.1f deg lock_age=%.2f s "
             "cmd vx=%.3f wz=%.3f target map=(%.2f, %.2f)", name().c_str(),
             range, bearing * 180.0 / M_PI, secondsSince(last_seen_), vx_cmd,
             wz_cmd, target_x_, target_y_);
  }

  return BT::NodeStatus::RUNNING;
}

void ApproachBlock::onHalted()
{
  publishZero();
  if (phase_ == Phase::kRunning)
  {
    double body_x = 0.0;
    double body_y = 0.0;
    targetInBody(body_x, body_y);
    ROS_WARN("[ApproachBlock:%s] halted at range=%.2f m after %.2f s",
             name().c_str(), std::hypot(body_x, body_y),
             secondsSince(start_time_));
  }
  else if (phase_ == Phase::kWaitingOdom)
  {
    ROS_WARN("[ApproachBlock:%s] halted while waiting for odometry",
             name().c_str());
  }
  phase_ = Phase::kDone;
}

void ApproachBlock::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void ApproachBlock::publishZero()
{
  publish(0.0, 0.0);
}

void ApproachBlock::beginRun(
    const std::chrono::steady_clock::time_point& now)
{
  start_time_ = now;
  last_log_ = now;
  last_seen_ = now;
  aligning_ = false;
  phase_ = Phase::kRunning;

  ROS_INFO("[ApproachBlock:%s] start: target class=%d map=(%.2f, %.2f), "
           "robot=(%.2f, %.2f, %.1f deg), standoff=%.2f m", name().c_str(),
           target_class_, target_x_, target_y_, world_->odom().x,
           world_->odom().y, world_->odom().yaw * 180.0 / M_PI, standoff_);
}

bool ApproachBlock::refreshTargetFromDetections(
    const std::chrono::steady_clock::time_point& now)
{
  if (!world_->blocksFresh(blocks_timeout_) || !world_->blocks())
  {
    return false;
  }

  const OdomInfo& odom = world_->odom();
  const double c = std::cos(world_->chassisYaw());
  const double s = std::sin(world_->chassisYaw());

  bool found = false;
  double best_dist = lock_gate_;
  double best_x = 0.0;
  double best_y = 0.0;
  double best_range = 0.0;

  for (const auto& detection : world_->blocks()->detections)
  {
    if (static_cast<int>(detection.class_id) != target_class_)
    {
      continue;
    }
    const double forward = detection.forward_m;
    const double left = detection.left_m;
    if (!std::isfinite(forward) || !std::isfinite(left))
    {
      continue;
    }
    const double map_x = odom.x + c * forward - s * left;
    const double map_y = odom.y + s * forward + c * left;
    if (!world_->detectionAllowed(detection)) continue;
    const double dist = std::hypot(map_x - target_x_, map_y - target_y_);
    if (dist <= best_dist)
    {
      found = true;
      best_dist = dist;
      best_x = map_x;
      best_y = map_y;
      best_range = std::hypot(forward, left);
    }
  }

  if (!found)
  {
    return false;
  }

  target_x_ = (1.0 - ema_alpha_) * target_x_ + ema_alpha_ * best_x;
  target_y_ = (1.0 - ema_alpha_) * target_y_ + ema_alpha_ * best_y;
  last_seen_ = now;

  if (!locked_logged_)
  {
    locked_logged_ = true;
    ROS_INFO("[ApproachBlock:%s] target locked: detection range=%.2f m "
             "map=(%.2f, %.2f), gate error=%.3f m", name().c_str(), best_range,
             best_x, best_y, best_dist);
  }
  return true;
}

void ApproachBlock::targetInBody(double& body_x, double& body_y) const
{
  const OdomInfo& odom = world_->odom();
  const double dx = target_x_ - odom.x;
  const double dy = target_y_ - odom.y;
  const double c = std::cos(world_->chassisYaw());
  const double s = std::sin(world_->chassisYaw());
  body_x = c * dx + s * dy;
  body_y = -s * dx + c * dy;
}

}  // namespace rescue_control
