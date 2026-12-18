#include <rescue_control/bt_nodes/departure.h>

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

double wrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

DriveStraightYawHold::DriveStraightYawHold(const std::string& name,
                                           const BT::NodeConfig& config,
                                           MotionPlanner* motion_planner,
                                           const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList DriveStraightYawHold::providedPorts()
{
  return { BT::InputPort<double>("speed", 0.25,
                                 "departure speed, m/s"),
           BT::InputPort<bool>("reverse", false,
                               "reverse out of start area, then turn 180 deg "
                               "at exit"),
           BT::InputPort<double>("distance", 0.7,
                                 "straight-line distance to cross, meters"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("timeout", 20.0,
                                 "overall departure timeout, seconds"),
           BT::InputPort<double>("yaw_kp", 2.0,
                                 "heading error to angular velocity gain"),
           BT::InputPort<double>("yaw_kd", 0.10,
                                 "yaw rate damping gain"),
           BT::InputPort<double>("yaw_rate_alpha", 0.3,
                                 "yaw rate low-pass coefficient (0, 1]"),
           BT::InputPort<double>("max_wz", 0.5,
                                 "driving angular velocity clamp, rad/s"),
           BT::InputPort<double>("deadband_deg", 0.8,
                                 "heading error deadband, degrees"),
           BT::InputPort<double>("stop_threshold_deg", 8.0,
                                 "stop and rotate above this error; 0 disables"),
           BT::InputPort<double>("rotate_max_wz", 0.4,
                                 "in-place rotation clamp, rad/s"),
           BT::InputPort<double>("stop_settle", 0.15,
                                 "settle time before/after in-place rotation, s"),
           BT::InputPort<double>("exit_tol_deg", 3.0,
                                 "final heading tolerance, degrees"),
           BT::InputPort<double>("align_timeout", 5.0,
                                 "final alignment timeout, seconds") };
}

BT::NodeStatus DriveStraightYawHold::onStart()
{
  double deadband_deg = 0.8;
  double stop_threshold_deg = 8.0;
  double exit_tol_deg = 3.0;
  if (!getInput("speed", speed_) ||
      !getInput("reverse", reverse_) ||
      !getInput("distance", distance_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("timeout", timeout_) ||
      !getInput("yaw_kp", yaw_kp_) ||
      !getInput("yaw_kd", yaw_kd_) ||
      !getInput("yaw_rate_alpha", yaw_rate_alpha_) ||
      !getInput("max_wz", max_wz_) ||
      !getInput("deadband_deg", deadband_deg) ||
      !getInput("stop_threshold_deg", stop_threshold_deg) ||
      !getInput("rotate_max_wz", rotate_max_wz_) ||
      !getInput("stop_settle", stop_settle_) ||
      !getInput("exit_tol_deg", exit_tol_deg) ||
      !getInput("align_timeout", align_timeout_))
  {
    ROS_ERROR("[DriveStraightYawHold:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(speed_) || !std::isfinite(distance_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(timeout_) ||
      !std::isfinite(yaw_kp_) || !std::isfinite(yaw_kd_) ||
      !std::isfinite(yaw_rate_alpha_) || !std::isfinite(max_wz_) ||
      !std::isfinite(deadband_deg) || !std::isfinite(stop_threshold_deg) ||
      !std::isfinite(rotate_max_wz_) || !std::isfinite(stop_settle_) ||
      !std::isfinite(exit_tol_deg) || !std::isfinite(align_timeout_))
  {
    ROS_ERROR("[DriveStraightYawHold:%s] non-finite parameter",
              name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (speed_ <= 0.0)
  {
    ROS_ERROR("[DriveStraightYawHold:%s] speed %.3f m/s <= 0",
              name().c_str(), speed_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (distance_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] distance %.2f m <= 0, nothing to do",
             name().c_str(), distance_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }
  if (odom_timeout_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid odom_timeout %.2f, using 0.5",
             name().c_str(), odom_timeout_);
    odom_timeout_ = 0.5;
  }
  if (timeout_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid timeout %.1f, using 20 s",
             name().c_str(), timeout_);
    timeout_ = 20.0;
  }
  if (yaw_kp_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid yaw_kp %.2f, using 2.0",
             name().c_str(), yaw_kp_);
    yaw_kp_ = 2.0;
  }
  if (yaw_kd_ < 0.0)
  {
    yaw_kd_ = 0.0;
  }
  if (yaw_rate_alpha_ <= 0.0 || yaw_rate_alpha_ > 1.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid yaw_rate_alpha %.2f, using 0.3",
             name().c_str(), yaw_rate_alpha_);
    yaw_rate_alpha_ = 0.3;
  }
  if (max_wz_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid max_wz %.2f, using 0.5",
             name().c_str(), max_wz_);
    max_wz_ = 0.5;
  }
  if (deadband_deg < 0.0)
  {
    deadband_deg = 0.0;
  }
  if (stop_threshold_deg < 0.0)
  {
    stop_threshold_deg = 0.0;
  }
  if (rotate_max_wz_ <= 0.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid rotate_max_wz %.2f, using 0.4",
             name().c_str(), rotate_max_wz_);
    rotate_max_wz_ = 0.4;
  }
  if (stop_settle_ < 0.0)
  {
    stop_settle_ = 0.0;
  }
  if (exit_tol_deg <= 0.0 || exit_tol_deg > 45.0)
  {
    ROS_WARN("[DriveStraightYawHold:%s] invalid exit_tol %.1f deg, using 3",
             name().c_str(), exit_tol_deg);
    exit_tol_deg = 3.0;
  }
  if (align_timeout_ <= 0.0)
  {
    align_timeout_ = 5.0;
  }

  deadband_rad_ = deadband_deg * M_PI / 180.0;
  stop_threshold_rad_ = stop_threshold_deg * M_PI / 180.0;
  exit_tol_rad_ = exit_tol_deg * M_PI / 180.0;

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  phase_ = Phase::kWaitingOdom;
  final_aligned_ = false;
  publishZero();

  ROS_INFO("[DriveStraightYawHold:%s] params: speed=%.3f m/s reverse=%d "
           "distance=%.2f m kp=%.2f kd=%.2f alpha=%.2f max_wz=%.2f "
           "deadband=%.2f deg stop_threshold=%.1f deg rotate_max_wz=%.2f "
           "settle=%.2f s exit_tol=%.1f deg align_timeout=%.1f s "
           "timeout=%.1f s",
           name().c_str(), speed_, reverse_ ? 1 : 0, distance_, yaw_kp_,
           yaw_kd_, yaw_rate_alpha_, max_wz_, deadband_deg,
           stop_threshold_deg, rotate_max_wz_, stop_settle_, exit_tol_deg,
           align_timeout_, timeout_);

  if (world_->odomFresh(odom_timeout_))
  {
    beginRun(now);
  }
  else
  {
    ROS_WARN("[DriveStraightYawHold:%s] waiting for odometry (max age %.2f s)",
             name().c_str(), odom_timeout_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus DriveStraightYawHold::onRunning()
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
      ROS_ERROR("[DriveStraightYawHold:%s] odometry not available after "
                "%.1f s, aborting", name().c_str(), waited);
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[DriveStraightYawHold:%s] still waiting for odometry (%.1f s)",
               name().c_str(), waited);
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[DriveStraightYawHold:%s] odometry stale (> %.2f s), stopping",
              name().c_str(), odom_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  updateYawRate();
  const double error = phase_ == Phase::kFinalAlign ? finalYawError()
                                                     : yawError();
  const double traveled_m = traveled();
  const double elapsed = secondsSince(start_time_);

  if (elapsed >= timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[DriveStraightYawHold:%s] timeout after %.1f s: traveled "
              "%.2f / %.2f m, yaw error %.1f deg", name().c_str(), elapsed,
              traveled_m, distance_, error * 180.0 / M_PI);
    return BT::NodeStatus::FAILURE;
  }

  if (phase_ == Phase::kDriving && traveled_m >= distance_)
  {
    publishZero();
    phase_ = Phase::kFinalAlign;
    align_start_ = now;
    final_aligned_ = false;
    ROS_INFO("[DriveStraightYawHold:%s] distance reached: %.2f / %.2f m, "
             "yaw error %.1f deg; final alignment", name().c_str(),
             traveled_m, distance_, error * 180.0 / M_PI);
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::kFinalAlign)
  {
    const bool aligned = std::fabs(error) <= exit_tol_rad_;
    if (aligned)
    {
      if (!final_aligned_)
      {
        final_aligned_ = true;
        mode_since_ = now;
        publishZero();
        ROS_INFO("[DriveStraightYawHold:%s] aligned to %.2f deg, settling "
                 "%.2f s", name().c_str(), error * 180.0 / M_PI, stop_settle_);
      }
      publishZero();
      if (secondsSince(mode_since_) >= stop_settle_)
      {
        phase_ = Phase::kDone;
        ROS_INFO("[DriveStraightYawHold:%s] departure done: %.2f m in %.2f s, "
                 "final yaw error %.2f deg", name().c_str(), traveled_m,
                 elapsed, error * 180.0 / M_PI);
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::RUNNING;
    }

    final_aligned_ = false;
    if (secondsSince(align_start_) >= align_timeout_)
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_ERROR("[DriveStraightYawHold:%s] final alignment timeout after "
                "%.1f s, yaw error %.1f deg", name().c_str(),
                secondsSince(align_start_), error * 180.0 / M_PI);
      return BT::NodeStatus::FAILURE;
    }

    const double wz = pdWz(error, rotate_max_wz_);
    publish(0.0, wz);
    if (secondsSince(last_log_) >= 0.3)
    {
      last_log_ = now;
      ROS_INFO("[DriveStraightYawHold:%s] final align: err=%.1f deg rate=%.2f "
               "rad/s cmd wz=%.3f", name().c_str(), error * 180.0 / M_PI,
               yaw_rate_, wz);
    }
    return BT::NodeStatus::RUNNING;
  }

  // 直行阶段：按模式切换，边走边修 / 停车 / 原地转正 / 停稳。
  double vx_cmd = 0.0;
  double wz_cmd = 0.0;

  switch (mode_)
  {
    case DriveMode::kDrive:
    {
      vx_cmd = driveDirection() * speed_;
      wz_cmd = pdWz(error, max_wz_);
      if (std::fabs(error) <= deadband_rad_ &&
          std::fabs(yaw_rate_) < 0.02)
      {
        wz_cmd = 0.0;
      }
      if (stop_threshold_rad_ > 0.0 &&
          std::fabs(error) > stop_threshold_rad_)
      {
        publishZero();
        mode_ = DriveMode::kBrake;
        mode_since_ = now;
        ROS_WARN("[DriveStraightYawHold:%s] yaw disturbance: err=%.1f deg "
                 "rate=%.2f rad/s at %.2f m, stopping to rotate", name().c_str(),
                 error * 180.0 / M_PI, yaw_rate_, traveled_m);
        return BT::NodeStatus::RUNNING;
      }
      break;
    }

    case DriveMode::kBrake:
    {
      publishZero();
      if (secondsSince(mode_since_) >= stop_settle_)
      {
        mode_ = DriveMode::kRotate;
        mode_since_ = now;
        ROS_INFO("[DriveStraightYawHold:%s] rotate in place: err=%.1f deg",
                 name().c_str(), error * 180.0 / M_PI);
      }
      return BT::NodeStatus::RUNNING;
    }

    case DriveMode::kRotate:
    {
      vx_cmd = 0.0;
      wz_cmd = pdWz(error, rotate_max_wz_);
      if (std::fabs(error) <= deadband_rad_)
      {
        publishZero();
        mode_ = DriveMode::kSettle;
        mode_since_ = now;
        ROS_INFO("[DriveStraightYawHold:%s] rotation done: err=%.2f deg",
                 name().c_str(), error * 180.0 / M_PI);
        return BT::NodeStatus::RUNNING;
      }
      break;
    }

    case DriveMode::kSettle:
    {
      publishZero();
      if (secondsSince(mode_since_) >= stop_settle_)
      {
        mode_ = DriveMode::kDrive;
        mode_since_ = now;
        ROS_INFO("[DriveStraightYawHold:%s] resume straight at %.2f m, "
                 "err=%.2f deg", name().c_str(), traveled_m,
                 error * 180.0 / M_PI);
      }
      return BT::NodeStatus::RUNNING;
    }
  }

  publish(vx_cmd, wz_cmd);
  if (secondsSince(last_log_) >= 0.3)
  {
    last_log_ = now;
    ROS_INFO("[DriveStraightYawHold:%s] traveled=%.2f / %.2f m, err=%.1f deg, "
             "rate=%.2f rad/s, mode=%s, cmd vx=%.3f wz=%.3f", name().c_str(),
             traveled_m, distance_, error * 180.0 / M_PI, yaw_rate_,
             modeName(mode_), vx_cmd, wz_cmd);
  }
  return BT::NodeStatus::RUNNING;
}

void DriveStraightYawHold::onHalted()
{
  publishZero();
  if (phase_ == Phase::kDriving || phase_ == Phase::kFinalAlign)
  {
    ROS_WARN("[DriveStraightYawHold:%s] halted at %.2f / %.2f m after %.2f s",
             name().c_str(), traveled(), distance_,
             secondsSince(start_time_));
  }
  else if (phase_ == Phase::kWaitingOdom)
  {
    ROS_WARN("[DriveStraightYawHold:%s] halted while waiting for odometry",
             name().c_str());
  }
  phase_ = Phase::kDone;
}

void DriveStraightYawHold::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg, rescue_planning::MotionMode::Departure);
}

void DriveStraightYawHold::publishZero()
{
  publish(0.0, 0.0);
}

void DriveStraightYawHold::beginRun(
    const std::chrono::steady_clock::time_point& now)
{
  const OdomInfo& odom = world_->odom();
  start_x_ = odom.x;
  start_y_ = odom.y;
  start_yaw_ = odom.yaw;
  prev_yaw_ = odom.yaw;
  last_odom_rx_ = odom.last_rx;
  has_prev_yaw_ = true;
  yaw_rate_ = 0.0;
  start_time_ = now;
  last_log_ = now;
  mode_since_ = now;
  mode_ = DriveMode::kDrive;
  phase_ = Phase::kDriving;
  final_aligned_ = false;

  ROS_INFO("[DriveStraightYawHold:%s] start: yaw0=%.2f deg pos=(%.2f, %.2f) "
           "distance=%.2f m speed=%.3f m/s reverse=%d", name().c_str(),
           start_yaw_ * 180.0 / M_PI, start_x_, start_y_, distance_, speed_,
           reverse_ ? 1 : 0);
  publish(driveDirection() * speed_, 0.0);
}

void DriveStraightYawHold::updateYawRate()
{
  const OdomInfo& odom = world_->odom();
  if (odom.last_rx == last_odom_rx_)
  {
    return;
  }

  if (has_prev_yaw_)
  {
    const double dt =
        std::chrono::duration<double>(odom.last_rx - last_odom_rx_).count();
    if (dt > 1e-3)
    {
      const double raw = wrapPi(odom.yaw - prev_yaw_) / dt;
      yaw_rate_ = yaw_rate_alpha_ * raw + (1.0 - yaw_rate_alpha_) * yaw_rate_;
    }
  }

  prev_yaw_ = odom.yaw;
  last_odom_rx_ = odom.last_rx;
  has_prev_yaw_ = true;
}

double DriveStraightYawHold::yawError() const
{
  return wrapPi(start_yaw_ - world_->odom().yaw);
}

double DriveStraightYawHold::finalYawError() const
{
  const double target = wrapPi(start_yaw_ + (reverse_ ? M_PI : 0.0));
  return wrapPi(target - world_->odom().yaw);
}

double DriveStraightYawHold::driveDirection() const
{
  return reverse_ ? -1.0 : 1.0;
}

double DriveStraightYawHold::traveled() const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - start_x_, odom.y - start_y_);
}

double DriveStraightYawHold::pdWz(double error, double limit) const
{
  const double wz = yaw_kp_ * error - yaw_kd_ * yaw_rate_;
  return std::clamp(wz, -limit, limit);
}

const char* DriveStraightYawHold::modeName(DriveMode mode) const
{
  switch (mode)
  {
    case DriveMode::kDrive:
      return "drive";
    case DriveMode::kBrake:
      return "brake";
    case DriveMode::kRotate:
      return "rotate";
    case DriveMode::kSettle:
      return "settle";
  }
  return "unknown";
}

}  // namespace rescue_control
