#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/servo.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/ServoCommand.h>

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

VisionServoCharge::VisionServoCharge(const std::string& name,
                                     const BT::NodeConfig& config,
                                     ros::Publisher* cmd_vel_pub,
                                     ros::Publisher* servo_pub,
                                     const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
  , servo_pub_(servo_pub)
  , world_(world)
{}

BT::PortsList VisionServoCharge::providedPorts()
{
  return { BT::InputPort<double>("vx", 0.0, "cruise velocity, m/s"),
           BT::InputPort<double>("distance", 2.0,
                                 "stop after this displacement, meters"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("blocks_timeout", 0.4,
                                 "max accepted detection age, seconds"),
           BT::InputPort<double>("servo_gain", 1.5,
                                 "angular velocity per radian of bearing error"),
           BT::InputPort<double>("servo_max_wz", 1.0,
                                 "angular velocity clamp, rad/s"),
           BT::InputPort<double>("servo_yaw_offset_deg", 0.0,
                                 "camera axis vs body forward, left positive"),
           BT::InputPort<double>("range_min", 0.4,
                                 "min valid detection range, meters"),
           BT::InputPort<double>("range_max", 1.5,
                                 "max valid detection range, meters"),
           BT::InputPort<double>("hold_gain", 1.0,
                                 "yaw hold gain when no target, (rad/s)/rad"),
           BT::InputPort<double>("hold_max_wz", 0.5,
                                 "yaw hold angular velocity clamp, rad/s"),
           BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("scatter_turn_deg", 360.0,
                                 "in-place spin angle, degrees"),
           BT::InputPort<double>("scatter_turn_wz", 1.0,
                                 "spin angular velocity, rad/s"),
           BT::InputPort<int>("scatter_turn_dir", 1,
                              "spin direction: +1 CCW, -1 CW"),
           BT::InputPort<double>("scatter_turn_timeout", 8.0,
                                 "spin timeout, s"),
           BT::InputPort<double>("scatter_rest_angle_deg", 110.0,
                                 "frame angle after scatter, deg"),
           BT::InputPort<double>("scatter_rest_settle", 0.5,
                                 "settle after lifting the frame back, s"),
           BT::OutputPort<double>("spin_yaw_deg",
                                  "absolute yaw at spin start, deg (999 = none)") };
}

BT::NodeStatus VisionServoCharge::onStart()
{
  double yaw_offset_deg = 0.0;
  if (!getInput("vx", vx_) || !getInput("distance", distance_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("blocks_timeout", blocks_timeout_) ||
      !getInput("servo_gain", servo_gain_) ||
      !getInput("servo_max_wz", servo_max_wz_) ||
      !getInput("servo_yaw_offset_deg", yaw_offset_deg) ||
      !getInput("range_min", range_min_) || !getInput("range_max", range_max_) ||
      !getInput("hold_gain", hold_gain_) ||
      !getInput("hold_max_wz", hold_max_wz_) ||
      !getInput("servo_id", servo_id_) ||
      !getInput("scatter_turn_deg", scatter_turn_deg_) ||
      !getInput("scatter_turn_wz", scatter_turn_wz_) ||
      !getInput("scatter_turn_dir", scatter_turn_dir_) ||
      !getInput("scatter_turn_timeout", scatter_turn_timeout_) ||
      !getInput("scatter_rest_angle_deg", scatter_rest_angle_deg_) ||
      !getInput("scatter_rest_settle", scatter_rest_settle_))
  {
    ROS_ERROR("[VisionServoCharge:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(vx_) || !std::isfinite(distance_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(blocks_timeout_) ||
      !std::isfinite(servo_gain_) || !std::isfinite(servo_max_wz_) ||
      !std::isfinite(yaw_offset_deg) || !std::isfinite(range_min_) ||
      !std::isfinite(range_max_) || !std::isfinite(hold_gain_) ||
      !std::isfinite(hold_max_wz_) ||
      !std::isfinite(scatter_turn_deg_) ||
      !std::isfinite(scatter_turn_wz_) ||
      !std::isfinite(scatter_turn_timeout_) ||
      !std::isfinite(scatter_rest_angle_deg_) ||
      !std::isfinite(scatter_rest_settle_))
  {
    ROS_ERROR("[VisionServoCharge:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (distance_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] distance %.2f m <= 0, nothing to do",
             name().c_str(), distance_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  if (vx_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] cruise velocity %.3f m/s <= 0, "
             "nothing to do", name().c_str(), vx_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  if (odom_timeout_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid odom_timeout %.2f s, using 0.5 s",
             name().c_str(), odom_timeout_);
    odom_timeout_ = 0.5;
  }
  if (blocks_timeout_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid blocks_timeout %.2f s, using 0.4 s",
             name().c_str(), blocks_timeout_);
    blocks_timeout_ = 0.4;
  }
  if (servo_gain_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid servo_gain %.2f, using 1.5",
             name().c_str(), servo_gain_);
    servo_gain_ = 1.5;
  }
  if (servo_max_wz_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid servo_max_wz %.2f, using 1.0 rad/s",
             name().c_str(), servo_max_wz_);
    servo_max_wz_ = 1.0;
  }
  if (range_min_ <= 0.0 || range_max_ <= range_min_)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid range [%.2f, %.2f], using [0.4, 1.5]",
             name().c_str(), range_min_, range_max_);
    range_min_ = 0.4;
    range_max_ = 1.5;
  }
  if (hold_gain_ < 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid hold_gain %.2f, using 1.0",
             name().c_str(), hold_gain_);
    hold_gain_ = 1.0;
  }
  if (hold_max_wz_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid hold_max_wz %.2f, using 0.5",
             name().c_str(), hold_max_wz_);
    hold_max_wz_ = 0.5;
  }
  if (!servoAngleAllowed(servo_id_, scatter_rest_angle_deg_))
  {
    ROS_ERROR("[%s] invalid servo id or rest angle", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (scatter_turn_deg_ <= 0.0 || scatter_turn_deg_ > 720.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_turn_deg %.1f, using 360",
             name().c_str(), scatter_turn_deg_);
    scatter_turn_deg_ = 360.0;
  }
  if (scatter_turn_wz_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_turn_wz %.2f, using 1.0",
             name().c_str(), scatter_turn_wz_);
    scatter_turn_wz_ = 1.0;
  }
  if (scatter_turn_dir_ != 1 && scatter_turn_dir_ != -1)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_turn_dir %d, using +1",
             name().c_str(), scatter_turn_dir_);
    scatter_turn_dir_ = 1;
  }
  if (scatter_turn_timeout_ <= 0.0)
  {
    scatter_turn_timeout_ = 8.0;
  }
  if (scatter_rest_settle_ < 0.0)
  {
    scatter_rest_settle_ = 0.5;
  }
  yaw_offset_rad_ = yaw_offset_deg * M_PI / 180.0;

  // 兜底超时：按巡航速度估算的时间再放宽 1.5 倍，另加转向余量。
  timeout_ = distance_ / std::max(vx_, 0.05) * 1.5 + 6.0;

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  phase_ = Phase::kWaitingOdom;
  publishZero();

  ROS_INFO("[VisionServoCharge:%s] servo params: gain=%.2f max_wz=%.2f rad/s "
           "yaw_offset=%.1f deg blocks_timeout=%.2f s range=[%.2f, %.2f] m "
           "hold_gain=%.2f hold_max_wz=%.2f rad/s",
           name().c_str(), servo_gain_, servo_max_wz_, yaw_offset_deg,
           blocks_timeout_, range_min_, range_max_, hold_gain_, hold_max_wz_);
  ROS_INFO("[VisionServoCharge:%s] distance-only arrival; spin %.1f deg "
           "at %.2f rad/s dir=%d timeout=%.1f s; rest %.1f deg",
           name().c_str(), scatter_turn_deg_, scatter_turn_wz_,
           scatter_turn_dir_, scatter_turn_timeout_, scatter_rest_angle_deg_);

  if (world_->odomFresh(odom_timeout_))
  {
    beginRun(now);
  }
  else
  {
    ROS_WARN("[VisionServoCharge:%s] waiting for odometry "
             "(max age %.2f s, topic /block_perception/odom_aligned)",
             name().c_str(), odom_timeout_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VisionServoCharge::onRunning()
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
      ROS_ERROR("[VisionServoCharge:%s] odometry not available after %.1f s, "
                "aborting (check /block_perception/odom_aligned)",
                name().c_str(), waited);
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[VisionServoCharge:%s] still waiting for odometry (%.1f s)",
               name().c_str(), waited);
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::kScatterSpin)
  {
    return runScatterSpin(now);
  }
  if (phase_ == Phase::kScatterRest)
  {
    return runScatterRest(now);
  }
  if (phase_ != Phase::kRunning)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale (> %.2f s), stopping; "
              "distance unknown", name().c_str(), odom_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  const double traveled_m = traveled();
  const double elapsed = secondsSince(start_time_);

  if (traveled_m >= distance_)
  {
    // 到点后不再直接结束：无条件原地自转一周，把中心区的物块扫开，
    // 然后由 kScatterRest 把框恢复到参数指定的搜索角，交给流程二。
    publishZero();
    spin_last_yaw_ = world_->odom().yaw;
    spin_accum_rad_ = 0.0;
    scatter_start_time_ = now;
    phase_ = Phase::kScatterSpin;
    ROS_INFO("[VisionServoCharge:%s] distance reached: %.2f m in %.2f s; "
             "mandatory spin %.1f deg at %.2f rad/s dir=%d", name().c_str(),
             traveled_m, elapsed, scatter_turn_deg_, scatter_turn_wz_,
             scatter_turn_dir_);
    return BT::NodeStatus::RUNNING;
  }

  if (elapsed >= timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] timeout after %.1f s: "
              "traveled %.2f / %.2f m", name().c_str(), elapsed, traveled_m,
              distance_);
    return BT::NodeStatus::FAILURE;
  }

  double vx_cmd = vx_;
  double wz_cmd = 0.0;
  double theta_body_deg = 0.0;
  double hold_err_deg = 0.0;

  const TargetEstimate target = estimateTarget();
  if (target.valid)
  {
    // 相机系方位（左正）转到车体系，再按比例转成角速度。
    const double theta_body =
        wrapPi(target.bearing_rad + yaw_offset_rad_);
    theta_body_deg = theta_body * 180.0 / M_PI;
    wz_cmd = std::clamp(servo_gain_ * theta_body, -servo_max_wz_,
                        servo_max_wz_);
    if (std::fabs(theta_body) > 1.05)  // 约 60°，先原地转再走
    {
      vx_cmd = 0.0;
    }
    holding_ = false;
    if (!had_target_)
    {
      had_target_ = true;
      ROS_INFO("[VisionServoCharge:%s] target acquired: %d detections, "
               "bearing %.1f deg (body), range %.2f m",
               name().c_str(), target.count, theta_body_deg,
               target.mean_range_m);
    }
  }
  else
  {
    if (had_target_)
    {
      had_target_ = false;
      ROS_WARN("[VisionServoCharge:%s] target lost at %.2f m, using yaw hold",
               name().c_str(), traveled_m);
    }

    if (hold_gain_ > 0.0)
    {
      const double hold_err = wrapPi(start_yaw_ - world_->odom().yaw);
      hold_err_deg = hold_err * 180.0 / M_PI;
      wz_cmd = std::clamp(hold_gain_ * hold_err, -hold_max_wz_,
                          hold_max_wz_);
      if (std::fabs(hold_err) < 0.01)
      {
        wz_cmd = 0.0;
      }
      if (!holding_)
      {
        holding_ = true;
        ROS_INFO("[VisionServoCharge:%s] yaw hold active: start yaw %.2f deg",
                 name().c_str(), start_yaw_ * 180.0 / M_PI);
      }
    }
    else
    {
      wz_cmd = 0.0;
    }
  }

  if (secondsSince(last_log_) >= 1.0)
  {
    last_log_ = now;
    if (target.valid)
    {
      ROS_INFO("[VisionServoCharge:%s] progress %.2f / %.2f m, %.1f s, "
               "target=%d, bearing=%.1f deg, cmd vx=%.3f vy=%.3f wz=%.3f",
               name().c_str(), traveled_m, distance_, elapsed, target.count,
               theta_body_deg, vx_cmd, 0.0, wz_cmd);
    }
    else
    {
      ROS_INFO("[VisionServoCharge:%s] progress %.2f / %.2f m, %.1f s, "
               "no target, yaw err=%.1f deg, cmd vx=%.3f vy=0.000 wz=%.3f",
               name().c_str(), traveled_m, distance_, elapsed, hold_err_deg,
               vx_cmd, wz_cmd);
    }
  }

  publish(vx_cmd, 0.0, wz_cmd);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VisionServoCharge::runScatterSpin(
    const std::chrono::steady_clock::time_point& now)
{
  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale during scatter spin",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  const OdomInfo& odom = world_->odom();
  // 逐 tick 累加角度增量：整圈旋转不能用 wrapPi 后的单帧差值判断。
  spin_accum_rad_ += wrapPi(odom.yaw - spin_last_yaw_);
  spin_last_yaw_ = odom.yaw;

  const double target_rad = scatter_turn_deg_ * M_PI / 180.0;
  const double tol = 2.0 * M_PI / 180.0;
  const bool done = (scatter_turn_dir_ > 0)
                        ? (spin_accum_rad_ >= target_rad - tol)
                        : (spin_accum_rad_ <= -target_rad + tol);
  if (done)
  {
    publishZero();
    servo_settle_start_ = now;
    phase_ = Phase::kScatterRest;
    sendServo(scatter_rest_angle_deg_);
    ROS_INFO("[VisionServoCharge:%s] scatter spin done: %.1f deg in %.2f s; "
             "frame -> %.1f deg", name().c_str(),
             spin_accum_rad_ * 180.0 / M_PI,
             secondsSince(scatter_start_time_), scatter_rest_angle_deg_);
    return BT::NodeStatus::RUNNING;
  }

  if (secondsSince(scatter_start_time_) >= scatter_turn_timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] scatter spin timeout: %.1f / %.1f deg",
              name().c_str(), spin_accum_rad_ * 180.0 / M_PI,
              scatter_turn_deg_);
    return BT::NodeStatus::FAILURE;
  }

  publish(0.0, 0.0, scatter_turn_dir_ * scatter_turn_wz_);
  if (secondsSince(last_log_) >= 0.2)
  {
    last_log_ = now;
    ROS_INFO("[VisionServoCharge:%s] scatter spin %.1f / %.1f deg, "
             "cmd wz=%.3f", name().c_str(),
             spin_accum_rad_ * 180.0 / M_PI, scatter_turn_deg_,
             scatter_turn_dir_ * scatter_turn_wz_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VisionServoCharge::runScatterRest(
    const std::chrono::steady_clock::time_point&)
{
  publishZero();
  if (secondsSince(servo_settle_start_) < scatter_rest_settle_)
  {
    return BT::NodeStatus::RUNNING;
  }

  phase_ = Phase::kDone;
  spin_yaw_deg_ = 999.0;
  setOutput("spin_yaw_deg", spin_yaw_deg_);
  ROS_INFO("[VisionServoCharge:%s] scatter done: spun %.1f deg, "
           "frame back to %.1f deg", name().c_str(), scatter_turn_deg_, scatter_rest_angle_deg_);
  return BT::NodeStatus::SUCCESS;
}

void VisionServoCharge::onHalted()
{
  publishZero();
  if (phase_ == Phase::kRunning)
  {
    phase_ = Phase::kDone;
    ROS_WARN("[VisionServoCharge:%s] halted at %.2f / %.2f m after %.2f s",
             name().c_str(), traveled(), distance_,
             secondsSince(start_time_));
  }
  else if (phase_ != Phase::kDone && phase_ != Phase::kWaitingOdom)
  {
    const char* phase_name =
        phase_ == Phase::kScatterSpin ? "scatter spin" : "scatter rest";
    phase_ = Phase::kDone;
    ROS_WARN("[VisionServoCharge:%s] halted during %s after %.2f s",
             name().c_str(), phase_name, secondsSince(start_time_));
  }
  else if (phase_ == Phase::kWaitingOdom)
  {
    phase_ = Phase::kDone;
    ROS_WARN("[VisionServoCharge:%s] halted while waiting for odometry",
             name().c_str());
  }
}

VisionServoCharge::TargetEstimate VisionServoCharge::estimateTarget() const
{
  TargetEstimate estimate;
  if (!world_->blocksFresh(blocks_timeout_) || !world_->blocks())
  {
    return estimate;
  }

  // 以置信度为权重求相机系坐标的质心（不是简单平均角度）。
  double sum_w = 0.0;
  double sum_forward = 0.0;
  double sum_left = 0.0;
  int count = 0;
  for (const auto& detection : world_->blocks()->detections)
  {
    const double forward = detection.forward_m;
    const double left = detection.left_m;
    const double range = detection.range_m;
    if (!std::isfinite(forward) || !std::isfinite(left) ||
        !std::isfinite(range) || !std::isfinite(detection.confidence))
    {
      continue;
    }
    if (range < range_min_ || range > range_max_)
    {
      continue;
    }
    const double weight = std::max(0.05, static_cast<double>(detection.confidence));
    sum_w += weight;
    sum_forward += weight * forward;
    sum_left += weight * left;
    ++count;
  }

  if (count == 0 || sum_w <= 0.0)
  {
    return estimate;
  }

  const double centroid_forward = sum_forward / sum_w;
  const double centroid_left = sum_left / sum_w;
  estimate.valid = true;
  estimate.bearing_rad = std::atan2(centroid_left, centroid_forward);
  estimate.mean_range_m =
      std::hypot(centroid_forward, centroid_left);
  estimate.count = count;
  return estimate;
}

void VisionServoCharge::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  cmd_vel_pub_->publish(msg);
}

void VisionServoCharge::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

void VisionServoCharge::sendServo(double angle_deg)
{
  rescue_control::ServoCommand msg;
  msg.id = static_cast<uint8_t>(servo_id_);
  msg.angle_deg = static_cast<float>(angle_deg);
  servo_pub_->publish(msg);
  ROS_INFO("[VisionServoCharge:%s] command servo %d -> %.1f deg",
           name().c_str(), servo_id_, angle_deg);
}

void VisionServoCharge::beginRun(
    const std::chrono::steady_clock::time_point& now)
{
  start_x_ = world_->odom().x;
  start_y_ = world_->odom().y;
  start_yaw_ = world_->odom().yaw;
  start_time_ = now;
  last_log_ = now;
  had_target_ = false;
  holding_ = false;
  spin_yaw_deg_ = 999.0;
  setOutput("spin_yaw_deg", spin_yaw_deg_);
  phase_ = Phase::kRunning;

  ROS_INFO("[VisionServoCharge:%s] start: vx=%.3f m/s distance=%.2f m "
           "timeout=%.1f s start=(%.2f, %.2f, %.1f deg)",
           name().c_str(), vx_, distance_, timeout_, start_x_, start_y_,
           start_yaw_ * 180.0 / M_PI);
  publish(vx_, 0.0, 0.0);
}

double VisionServoCharge::traveled() const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - start_x_, odom.y - start_y_);
}

}  // namespace rescue_control
