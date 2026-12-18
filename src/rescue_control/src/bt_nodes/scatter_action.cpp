#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/scatter_action.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/ServoCommand.h>

#include <cmath>
#include <cstdio>
#include <string>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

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

ScatterAction::ScatterAction(const std::string& name,
                             const BT::NodeConfig& config,
                             MotionPlanner* motion_planner,
                             ros::Publisher* servo_pub,
                             const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , servo_pub_(servo_pub)
  , world_(world)
{}

BT::PortsList ScatterAction::providedPorts()
{
  return { BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s"),
           BT::InputPort<double>("backoff_speed", 0.15,
                                 "backoff speed, m/s"),
           BT::InputPort<double>("backoff_distance", 0.10,
                                 "backoff distance before lowering the frame, m"),
           BT::InputPort<double>("backoff_settle", 0.2,
                                 "settle after backoff, s"),
           BT::InputPort<double>("push_speed", 0.30,
                                 "forward push speed, m/s"),
           BT::InputPort<double>("push_distance", 0.10,
                                 "forward push distance, m"),
           BT::InputPort<double>("push_settle", 0.2,
                                 "settle after push, s"),
           BT::InputPort<double>("mid_angle_deg", 145.0,
                                 "intermediate frame angle, deg"),
           BT::InputPort<double>("mid_settle", 0.5,
                                 "settle after lowering the frame, s"),
           BT::InputPort<double>("turn_deg", 360.0,
                                 "in-place spin angle, deg"),
           BT::InputPort<double>("turn_wz", 1.0,
                                 "spin angular velocity, rad/s"),
           BT::InputPort<int>("turn_dir", 1,
                              "spin direction: +1 CCW, -1 CW"),
           BT::InputPort<double>("turn_timeout", 8.0,
                                 "spin timeout, s"),
           BT::InputPort<double>("rest_angle_deg", 110.0,
                                 "frame angle after scatter, deg"),
           BT::InputPort<double>("rest_settle", 0.5,
                                 "settle after lifting the frame back, s"),
           BT::InputPort<double>("timeout", 30.0,
                                 "overall scatter timeout, s") };
}

BT::NodeStatus ScatterAction::onStart()
{
  if (!getInput("servo_id", servo_id_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("backoff_speed", backoff_speed_) ||
      !getInput("backoff_distance", backoff_distance_) ||
      !getInput("backoff_settle", backoff_settle_) ||
      !getInput("push_speed", push_speed_) ||
      !getInput("push_distance", push_distance_) ||
      !getInput("push_settle", push_settle_) ||
      !getInput("mid_angle_deg", mid_angle_deg_) ||
      !getInput("mid_settle", mid_settle_) ||
      !getInput("turn_deg", turn_deg_) ||
      !getInput("turn_wz", turn_wz_) ||
      !getInput("turn_dir", turn_dir_) ||
      !getInput("turn_timeout", turn_timeout_) ||
      !getInput("rest_angle_deg", rest_angle_deg_) ||
      !getInput("rest_settle", rest_settle_) ||
      !getInput("timeout", timeout_))
  {
    ROS_ERROR("[ScatterAction:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(odom_timeout_) || !std::isfinite(backoff_speed_) ||
      !std::isfinite(backoff_distance_) || !std::isfinite(backoff_settle_) ||
      !std::isfinite(push_speed_) || !std::isfinite(push_distance_) ||
      !std::isfinite(push_settle_) || !std::isfinite(mid_angle_deg_) ||
      !std::isfinite(mid_settle_) || !std::isfinite(turn_deg_) ||
      !std::isfinite(turn_wz_) || !std::isfinite(turn_timeout_) ||
      !std::isfinite(rest_angle_deg_) || !std::isfinite(rest_settle_) ||
      !std::isfinite(timeout_) || odom_timeout_ <= 0.0 ||
      backoff_speed_ <= 0.0 || backoff_distance_ < 0.0 ||
      backoff_settle_ < 0.0 || push_speed_ <= 0.0 || push_distance_ < 0.0 ||
      push_settle_ < 0.0 || mid_settle_ < 0.0 || turn_deg_ <= 0.0 ||
      turn_wz_ <= 0.0 || turn_timeout_ <= 0.0 || rest_settle_ < 0.0 ||
      timeout_ <= 0.0)
  {
    ROS_ERROR("[ScatterAction:%s] invalid parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!servoAngleAllowed(servo_id_, mid_angle_deg_) ||
      !servoAngleAllowed(servo_id_, rest_angle_deg_))
  {
    ROS_ERROR("[%s] invalid servo id or angle for servo %d", name().c_str(), servo_id_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (turn_dir_ != 1 && turn_dir_ != -1)
  {
    ROS_WARN("[ScatterAction:%s] invalid turn_dir %d, using +1",
             name().c_str(), turn_dir_);
    turn_dir_ = 1;
  }
  if (turn_deg_ > 720.0)
  {
    ROS_WARN("[ScatterAction:%s] turn_deg %.1f too large, using 360",
             name().c_str(), turn_deg_);
    turn_deg_ = 360.0;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  phase_start_ = now;
  last_log_ = now;
  spin_start_ = now;
  spin_last_yaw_ = 0.0;
  spin_accum_rad_ = 0.0;
  move_x0_ = 0.0;
  move_y0_ = 0.0;
  have_move_start_ = false;
  phase_ = Phase::kBackoff;
  publishZero();

  ROS_INFO("[ScatterAction:%s] params: backoff %.3f m at %.3f m/s "
           "settle=%.2f; frame %.1f deg settle=%.2f; push %.3f m at %.3f m/s "
           "settle=%.2f; spin %.1f deg at %.2f rad/s dir=%d timeout=%.1f; "
           "rest %.1f deg settle=%.2f; timeout=%.1f s", name().c_str(),
           backoff_distance_, backoff_speed_, backoff_settle_, mid_angle_deg_,
           mid_settle_, push_distance_, push_speed_, push_settle_, turn_deg_,
           turn_wz_, turn_dir_, turn_timeout_, rest_angle_deg_, rest_settle_,
           timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ScatterAction::onRunning()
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

  switch (phase_)
  {
    case Phase::kBackoff:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during backoff");
      }
      if (!have_move_start_)
      {
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        have_move_start_ = true;
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= backoff_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kBackoffSettle;
        ROS_INFO("[ScatterAction:%s] backoff done: %.3f / %.3f m",
                 name().c_str(), moved, backoff_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(-backoff_speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[ScatterAction:%s] backing off %.3f / %.3f m",
                 name().c_str(), moved, backoff_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kBackoffSettle:
      publishZero();
      if (secondsSince(phase_start_) >= backoff_settle_)
      {
        sendServo(mid_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kMidSettle;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kMidSettle:
      publishZero();
      if (secondsSince(phase_start_) >= mid_settle_)
      {
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        phase_ = Phase::kPush;
        ROS_INFO("[ScatterAction:%s] frame lowered to %.1f deg; push %.3f m "
                 "at %.3f m/s", name().c_str(), mid_angle_deg_,
                 push_distance_, push_speed_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during push");
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= push_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kPushSettle;
        ROS_INFO("[ScatterAction:%s] push done: %.3f / %.3f m",
                 name().c_str(), moved, push_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(push_speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[ScatterAction:%s] pushing %.3f / %.3f m", name().c_str(),
                 moved, push_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPushSettle:
      publishZero();
      if (secondsSince(phase_start_) >= push_settle_)
      {
        spin_last_yaw_ = world_->odom().yaw;
        spin_accum_rad_ = 0.0;
        spin_start_ = now;
        phase_ = Phase::kSpin;
        ROS_INFO("[ScatterAction:%s] spin %.1f deg in place at %.2f rad/s",
                 name().c_str(), turn_deg_, turn_wz_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kSpin:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during spin");
      }

      const OdomInfo& odom = world_->odom();
      spin_accum_rad_ += wrapPi(odom.yaw - spin_last_yaw_);
      spin_last_yaw_ = odom.yaw;

      const double target_rad = turn_deg_ * kPi / 180.0;
      const double tol = 2.0 * kPi / 180.0;
      const bool done = (turn_dir_ > 0)
                            ? (spin_accum_rad_ >= target_rad - tol)
                            : (spin_accum_rad_ <= -target_rad + tol);
      if (done)
      {
        publishZero();
        sendServo(rest_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kRestSettle;
        ROS_INFO("[ScatterAction:%s] spin done: %.1f deg in %.2f s; "
                 "frame -> %.1f deg", name().c_str(),
                 spin_accum_rad_ * 180.0 / kPi,
                 secondsSince(spin_start_), rest_angle_deg_);
        return BT::NodeStatus::RUNNING;
      }

      if (secondsSince(spin_start_) >= turn_timeout_)
      {
        char reason[96];
        std::snprintf(reason, sizeof(reason),
                      "spin timeout at %.1f deg",
                      spin_accum_rad_ * 180.0 / kPi);
        return finish(false, reason);
      }

      publish(0.0, turn_dir_ * turn_wz_);
      if (secondsSince(last_log_) >= 0.2)
      {
        last_log_ = now;
        ROS_INFO("[ScatterAction:%s] spinning %.1f / %.1f deg, cmd wz=%.3f",
                 name().c_str(), spin_accum_rad_ * 180.0 / kPi, turn_deg_,
                 turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRestSettle:
      publishZero();
      if (secondsSince(phase_start_) >= rest_settle_)
      {
        return finish(true, "scatter done");
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void ScatterAction::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[ScatterAction:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void ScatterAction::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void ScatterAction::publishZero()
{
  publish(0.0, 0.0);
}

void ScatterAction::sendServo(double angle_deg)
{
  rescue_control::ServoCommand msg;
  msg.id = static_cast<uint8_t>(servo_id_);
  msg.angle_deg = static_cast<float>(angle_deg);
  servo_pub_->publish(msg);
  ROS_INFO("[ScatterAction:%s] command servo %d -> %.1f deg", name().c_str(),
           servo_id_, angle_deg);
}

double ScatterAction::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

BT::NodeStatus ScatterAction::finish(bool success, const std::string& reason)
{
  publishZero();
  phase_ = Phase::kDone;
  if (success)
  {
    ROS_INFO("[ScatterAction:%s] success: %s (%.2f s)", name().c_str(),
             reason.c_str(), secondsSince(start_time_));
    return BT::NodeStatus::SUCCESS;
  }
  ROS_WARN("[ScatterAction:%s] failure: %s", name().c_str(), reason.c_str());
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
