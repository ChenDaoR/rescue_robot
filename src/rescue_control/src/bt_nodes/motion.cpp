#include <rescue_control/bt_nodes/motion.h>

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

CmdVelFor::CmdVelFor(const std::string& name, const BT::NodeConfig& config,
                     MotionPlanner* motion_planner)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
{}

BT::PortsList CmdVelFor::providedPorts()
{
  return { BT::InputPort<double>("vx", 0.0, "linear velocity, m/s"),
           BT::InputPort<double>("wz", 0.0, "angular velocity, rad/s"),
           BT::InputPort<double>("duration", 3.0, "duration, seconds") };
}

BT::NodeStatus CmdVelFor::onStart()
{
  double duration = 0.0;
  if (!getInput("vx", vx_) || !getInput("wz", wz_) ||
      !getInput("duration", duration))
  {
    ROS_ERROR("[CmdVelFor:%s] missing input port", name().c_str());
    publishZero();
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(vx_) || !std::isfinite(wz_) ||
      !std::isfinite(duration))
  {
    ROS_ERROR("[CmdVelFor:%s] non-finite parameter (vx=%f wz=%f duration=%f)",
              name().c_str(), vx_, wz_, duration);
    publishZero();
    return BT::NodeStatus::FAILURE;
  }

  if (duration <= 0.0)
  {
    ROS_WARN("[CmdVelFor:%s] duration %.2f s <= 0, nothing to do",
             name().c_str(), duration);
    publishZero();
    return BT::NodeStatus::SUCCESS;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  last_log_ = now;
  started_ = true;
  deadline_ = now +
              std::chrono::milliseconds(static_cast<long>(duration * 1000.0));

  ROS_INFO("[CmdVelFor:%s] start vx=%.3f m/s wz=%.3f rad/s duration=%.2f s",
           name().c_str(), vx_, wz_, duration);
  publish(vx_, wz_);
  if (motion_planner_->lastBlocked())
  {
    started_ = false;
    ROS_WARN("[CmdVelFor:%s] planning blocked motion", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CmdVelFor::onRunning()
{
  const auto now = std::chrono::steady_clock::now();
  if (now >= deadline_)
  {
    publishZero();
    started_ = false;
    ROS_INFO("[CmdVelFor:%s] finished after %.2f s", name().c_str(),
             secondsSince(start_time_));
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(last_log_) >= 1.0)
  {
    last_log_ = now;
    ROS_INFO("[CmdVelFor:%s] running %.1f s", name().c_str(),
             secondsSince(start_time_));
  }

  publish(vx_, wz_);
  if (motion_planner_->lastBlocked())
  {
    started_ = false;
    ROS_WARN("[CmdVelFor:%s] planning blocked motion", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void CmdVelFor::onHalted()
{
  publishZero();
  if (started_)
  {
    started_ = false;
    ROS_WARN("[CmdVelFor:%s] halted after %.2f s", name().c_str(),
             secondsSince(start_time_));
  }
}

void CmdVelFor::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void CmdVelFor::publishZero()
{
  publish(0.0, 0.0);
}

CmdVelUntilDistance::CmdVelUntilDistance(const std::string& name,
                                         const BT::NodeConfig& config,
                                         MotionPlanner* motion_planner,
                                         const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList CmdVelUntilDistance::providedPorts()
{
  return { BT::InputPort<double>("vx", 0.0, "linear velocity, m/s"),
           BT::InputPort<double>("wz", 0.0, "angular velocity, rad/s"),
           BT::InputPort<double>("distance", 2.0,
                                 "stop after this displacement, meters"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds") };
}

BT::NodeStatus CmdVelUntilDistance::onStart()
{
  if (!getInput("vx", vx_) || !getInput("wz", wz_) ||
      !getInput("distance", distance_) ||
      !getInput("odom_timeout", odom_timeout_))
  {
    ROS_ERROR("[CmdVelUntilDistance:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(vx_) || !std::isfinite(wz_) ||
      !std::isfinite(distance_) || !std::isfinite(odom_timeout_))
  {
    ROS_ERROR("[CmdVelUntilDistance:%s] non-finite parameter "
              "(vx=%f wz=%f distance=%f odom_timeout=%f)",
              name().c_str(), vx_, wz_, distance_, odom_timeout_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (distance_ <= 0.0)
  {
    ROS_WARN("[CmdVelUntilDistance:%s] distance %.2f m <= 0, nothing to do",
             name().c_str(), distance_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  if (std::fabs(vx_) < 1e-3 && std::fabs(wz_) < 1e-3)
  {
    ROS_WARN("[CmdVelUntilDistance:%s] vx and wz are both ~0, nothing to do",
             name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  if (odom_timeout_ <= 0.0)
  {
    ROS_WARN("[CmdVelUntilDistance:%s] invalid odom_timeout %.2f s, using 0.5 s",
             name().c_str(), odom_timeout_);
    odom_timeout_ = 0.5;
  }

  // 兜底超时：按指令速度估算的距离时间再放宽 1.5 倍并留 5 s 余量。
  timeout_ = distance_ / std::max(std::fabs(vx_), 0.05) * 1.5 + 5.0;

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  phase_ = Phase::kWaitingOdom;
  publishZero();

  if (world_->odomFresh(odom_timeout_))
  {
    beginRun(now);
  }
  else
  {
    ROS_WARN("[CmdVelUntilDistance:%s] waiting for odometry "
             "(max age %.2f s, topic /block_perception/odom_aligned)",
             name().c_str(), odom_timeout_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CmdVelUntilDistance::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  switch (phase_)
  {
    case Phase::kWaitingOdom:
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
        ROS_ERROR("[CmdVelUntilDistance:%s] odometry not available after "
                  "%.1f s, aborting (check /block_perception/odom_aligned)",
                  name().c_str(), waited);
        return BT::NodeStatus::FAILURE;
      }
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[CmdVelUntilDistance:%s] still waiting for odometry (%.1f s)",
                 name().c_str(), waited);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRunning:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[CmdVelUntilDistance:%s] odometry stale (> %.2f s), "
                  "stopping; distance unknown",
                  name().c_str(), odom_timeout_);
        return BT::NodeStatus::FAILURE;
      }

      const double traveled_m = traveled();
      const double elapsed = secondsSince(start_time_);

      if (traveled_m >= distance_)
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_INFO("[CmdVelUntilDistance:%s] target reached: %.2f m in %.2f s",
                 name().c_str(), traveled_m, elapsed);
        return BT::NodeStatus::SUCCESS;
      }

      if (elapsed >= timeout_)
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[CmdVelUntilDistance:%s] timeout after %.1f s: "
                  "traveled %.2f / %.2f m",
                  name().c_str(), elapsed, traveled_m, distance_);
        return BT::NodeStatus::FAILURE;
      }

      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_INFO("[CmdVelUntilDistance:%s] progress %.2f / %.2f m, %.1f s",
                 name().c_str(), traveled_m, distance_, elapsed);
      }

      publish(vx_, wz_);
      if (motion_planner_->lastBlocked())
      {
        phase_ = Phase::kDone;
        ROS_WARN("[CmdVelUntilDistance:%s] planning blocked motion", name().c_str());
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kDone:
    default:
      return BT::NodeStatus::SUCCESS;
  }
}

void CmdVelUntilDistance::onHalted()
{
  publishZero();
  if (phase_ == Phase::kRunning)
  {
    phase_ = Phase::kDone;
    ROS_WARN("[CmdVelUntilDistance:%s] halted at %.2f / %.2f m after %.2f s",
             name().c_str(), traveled(), distance_,
             secondsSince(start_time_));
  }
  else if (phase_ == Phase::kWaitingOdom)
  {
    phase_ = Phase::kDone;
    ROS_WARN("[CmdVelUntilDistance:%s] halted while waiting for odometry",
             name().c_str());
  }
}

void CmdVelUntilDistance::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void CmdVelUntilDistance::publishZero()
{
  publish(0.0, 0.0);
}

void CmdVelUntilDistance::beginRun(
    const std::chrono::steady_clock::time_point& now)
{
  start_x_ = world_->odom().x;
  start_y_ = world_->odom().y;
  start_time_ = now;
  last_log_ = now;
  phase_ = Phase::kRunning;

  ROS_INFO("[CmdVelUntilDistance:%s] start: vx=%.3f m/s wz=%.3f rad/s "
           "distance=%.2f m timeout=%.1f s start=(%.2f, %.2f)",
           name().c_str(), vx_, wz_, distance_, timeout_, start_x_, start_y_);
  publish(vx_, wz_);
}

double CmdVelUntilDistance::traveled() const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - start_x_, odom.y - start_y_);
}

DriveToFieldCenter::DriveToFieldCenter(const std::string& name,
                                       const BT::NodeConfig& config,
                                       MotionPlanner* motion_planner,
                                       const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList DriveToFieldCenter::providedPorts()
{
  return { BT::InputPort<double>("max_speed", 0.25, "translation limit, m/s"),
           BT::InputPort<double>("pos_tol", 0.05, "center position tolerance, m"),
           BT::InputPort<double>("timeout", 12.0, "centering timeout, s"),
           BT::InputPort<double>("odom_timeout", 0.5, "max odometry age, s"),
           BT::InputPort<double>("map_rotation_deg", 0.0, "extra map rotation, deg") };
}

BT::NodeStatus DriveToFieldCenter::onStart()
{
  double rotation_deg = 0.0;
  if (!getInput("max_speed", max_speed_) || !getInput("pos_tol", pos_tol_) ||
      !getInput("timeout", timeout_) || !getInput("odom_timeout", odom_timeout_) ||
      !getInput("map_rotation_deg", rotation_deg) ||
      !std::isfinite(max_speed_) || max_speed_ <= 0.0 ||
      !std::isfinite(pos_tol_) || pos_tol_ <= 0.0 ||
      !std::isfinite(timeout_) || timeout_ <= 0.0 ||
      !std::isfinite(odom_timeout_) || odom_timeout_ <= 0.0 ||
      !std::isfinite(rotation_deg))
  {
    return fail("invalid center test parameters");
  }

  if (!world_->field().known || !world_->hasInitialYaw() ||
      !world_->odomFresh(odom_timeout_))
  {
    return fail("field or fresh odometry unavailable");
  }

  constexpr double kDegToRad = 0.017453292519943295;
  const auto goal = fieldCenterInMap(world_->field().spawn_id,
                                    world_->fieldInitialChassisYaw(),
                                    rotation_deg * kDegToRad);
  if (!goal)
  {
    return fail("could not transform field center");
  }

  goal_ = *goal;
  start_time_ = last_log_ = std::chrono::steady_clock::now();
  ROS_INFO("[DriveToFieldCenter:%s] spawn=%u center_map=(%.3f,%.3f) "
           "start_map=(%.3f,%.3f) max_speed=%.2f m/s tolerance=%.3f m",
           name().c_str(), static_cast<unsigned>(world_->field().spawn_id),
           goal_.x, goal_.y, world_->odom().x, world_->odom().y, max_speed_, pos_tol_);
  return onRunning();
}

BT::NodeStatus DriveToFieldCenter::onRunning()
{
  if (!world_->odomFresh(odom_timeout_))
  {
    return fail("odometry stale while approaching center");
  }

  const auto& odom = world_->odom();
  const double ex = goal_.x - odom.x;
  const double ey = goal_.y - odom.y;
  const double distance = std::hypot(ex, ey);
  const double yaw = world_->chassisYaw();
  if (!std::isfinite(distance) || !std::isfinite(yaw))
  {
    return fail("invalid odometry pose");
  }

  if (distance <= pos_tol_)
  {
    motion_planner_->publish(geometry_msgs::Twist{});
    ROS_INFO("[DriveToFieldCenter:%s] center reached: map=(%.3f,%.3f) "
             "error=%.3f m; stopped", name().c_str(), odom.x, odom.y, distance);
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    return fail("center approach timed out");
  }

  // 按距离减速，地图误差旋转到车体系后再下发速度。
  constexpr double kPositionGain = 1.5;
  const double scale = std::min(kPositionGain, max_speed_ / distance);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  geometry_msgs::Twist cmd;
  cmd.linear.x = scale * (c * ex + s * ey);
  cmd.linear.y = scale * (-s * ex + c * ey);
  if (!motion_planner_->publish(cmd)) return fail("planning blocked center approach");

  if (secondsSince(last_log_) >= 0.5)
  {
    last_log_ = std::chrono::steady_clock::now();
    ROS_INFO("[DriveToFieldCenter:%s] approaching center: map=(%.3f,%.3f) "
             "error=%.3f m cmd=(%+.3f,%+.3f,0)",
             name().c_str(), odom.x, odom.y, distance, cmd.linear.x, cmd.linear.y);
  }
  return BT::NodeStatus::RUNNING;
}

void DriveToFieldCenter::onHalted()
{
  motion_planner_->publish(geometry_msgs::Twist{});
}

BT::NodeStatus DriveToFieldCenter::fail(const char* reason)
{
  motion_planner_->publish(geometry_msgs::Twist{});
  ROS_ERROR("[DriveToFieldCenter:%s] %s; stopped", name().c_str(), reason);
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
