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
           BT::InputPort<double>("near_feedback_timeout", 0.3,
                                 "max accepted near-align feedback age, s"),
           BT::InputPort<double>("near_lateral_gain", 1.0,
                                 "near-camera err_u to lateral speed gain"),
           BT::InputPort<double>("near_max_vy", 0.2,
                                 "near-camera lateral speed clamp, m/s"),
           BT::InputPort<double>("near_vy_deadband", 0.01,
                                 "near-camera err_u deadband"),
           BT::InputPort<double>("near_trigger_dwell", 0.05,
                                 "target-in-frame dwell before scatter, s"),
           BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("scatter_extra_distance", 0.2,
                                 "extra forward push after trigger, m"),
           BT::InputPort<double>("scatter_speed", 0.4,
                                 "extra push speed, m/s"),
           BT::InputPort<double>("scatter_push_timeout", 3.0,
                                 "extra push timeout, s"),
           BT::InputPort<double>("scatter_mid_angle_deg", 155.0,
                                 "intermediate frame angle during scatter, deg"),
           BT::InputPort<double>("scatter_mid_settle", 0.5,
                                 "settle after lowering to the intermediate angle, s"),
           BT::InputPort<double>("scatter_turn_deg", 360.0,
                                 "in-place spin angle, degrees"),
           BT::InputPort<double>("scatter_turn_wz", 1.0,
                                 "spin angular velocity, rad/s"),
           BT::InputPort<int>("scatter_turn_dir", 1,
                              "spin direction: +1 CCW, -1 CW"),
           BT::InputPort<double>("scatter_turn_timeout", 8.0,
                                 "spin timeout, s"),
           BT::InputPort<double>("scatter_rest_angle_deg", 135.0,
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
      !getInput("near_feedback_timeout", near_feedback_timeout_) ||
      !getInput("near_lateral_gain", near_lateral_gain_) ||
      !getInput("near_max_vy", near_max_vy_) ||
      !getInput("near_vy_deadband", near_vy_deadband_) ||
      !getInput("near_trigger_dwell", near_trigger_dwell_) ||
      !getInput("servo_id", servo_id_) ||
      !getInput("scatter_extra_distance", scatter_extra_distance_) ||
      !getInput("scatter_speed", scatter_speed_) ||
      !getInput("scatter_push_timeout", scatter_push_timeout_) ||
      !getInput("scatter_mid_angle_deg", scatter_mid_angle_deg_) ||
      !getInput("scatter_mid_settle", scatter_mid_settle_) ||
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
      !std::isfinite(near_feedback_timeout_) ||
      !std::isfinite(near_lateral_gain_) ||
      !std::isfinite(near_max_vy_) ||
      !std::isfinite(near_vy_deadband_) ||
      !std::isfinite(near_trigger_dwell_) ||
      !std::isfinite(scatter_extra_distance_) ||
      !std::isfinite(scatter_speed_) ||
      !std::isfinite(scatter_push_timeout_) ||
      !std::isfinite(scatter_mid_angle_deg_) ||
      !std::isfinite(scatter_mid_settle_) ||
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
  if (near_feedback_timeout_ <= 0.0)
  {
    near_feedback_timeout_ = 0.3;
  }
  if (near_lateral_gain_ < 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid near_lateral_gain %.2f, using 1.0",
             name().c_str(), near_lateral_gain_);
    near_lateral_gain_ = 1.0;
  }
  if (near_max_vy_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid near_max_vy %.2f, using 0.2",
             name().c_str(), near_max_vy_);
    near_max_vy_ = 0.2;
  }
  if (near_vy_deadband_ < 0.0)
  {
    near_vy_deadband_ = 0.0;
  }
  if (near_trigger_dwell_ < 0.0)
  {
    near_trigger_dwell_ = 0.0;
  }
  if (servo_id_ != 1 && servo_id_ != 2)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid servo_id %d, using 2",
             name().c_str(), servo_id_);
    servo_id_ = 2;
  }
  if (scatter_extra_distance_ < 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_extra_distance %.2f, "
             "using 0.2", name().c_str(), scatter_extra_distance_);
    scatter_extra_distance_ = 0.2;
  }
  if (scatter_speed_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_speed %.2f, using 0.4",
             name().c_str(), scatter_speed_);
    scatter_speed_ = 0.4;
  }
  if (scatter_mid_angle_deg_ < 0.0 || scatter_mid_angle_deg_ > 270.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_mid_angle_deg %.1f, "
             "using 155", name().c_str(), scatter_mid_angle_deg_);
    scatter_mid_angle_deg_ = 155.0;
  }
  if (scatter_mid_settle_ < 0.0)
  {
    scatter_mid_settle_ = 0.5;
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
  if (scatter_rest_angle_deg_ < 0.0 || scatter_rest_angle_deg_ > 270.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scatter_rest_angle_deg %.1f, "
             "using 135", name().c_str(), scatter_rest_angle_deg_);
    scatter_rest_angle_deg_ = 135.0;
  }
  if (scatter_rest_settle_ < 0.0)
  {
    scatter_rest_settle_ = 0.5;
  }
  if (scatter_push_timeout_ <= 0.0)
  {
    scatter_push_timeout_ = 3.0;
  }

  yaw_offset_rad_ = yaw_offset_deg * M_PI / 180.0;

  // 兜底超时：按巡航速度估算的时间再放宽 1.5 倍，另加转向余量。
  timeout_ = distance_ / std::max(vx_, 0.05) * 1.5 + 6.0;

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  trigger_active_ = false;
  scatter_pushed_m_ = 0.0;
  near_servo_logged_ = false;
  phase_ = Phase::kWaitingOdom;
  publishZero();

  ROS_INFO("[VisionServoCharge:%s] servo params: gain=%.2f max_wz=%.2f rad/s "
           "yaw_offset=%.1f deg blocks_timeout=%.2f s range=[%.2f, %.2f] m "
           "hold_gain=%.2f hold_max_wz=%.2f rad/s",
           name().c_str(), servo_gain_, servo_max_wz_, yaw_offset_deg,
           blocks_timeout_, range_min_, range_max_, hold_gain_, hold_max_wz_);
  ROS_INFO("[VisionServoCharge:%s] near servo params: timeout=%.2f s "
           "gain=%.2f max_vy=%.2f m/s deadband=%.3f trigger_dwell=%.2f s; "
           "scatter push=%.2f m at %.2f m/s, frame %.1f->%.1f deg, "
           "spin=%.1f deg at %.2f rad/s dir=%d timeout=%.1f s",
           name().c_str(), near_feedback_timeout_, near_lateral_gain_,
           near_max_vy_, near_vy_deadband_, near_trigger_dwell_,
           scatter_extra_distance_, scatter_speed_, scatter_mid_angle_deg_,
           scatter_rest_angle_deg_, scatter_turn_deg_, scatter_turn_wz_,
           scatter_turn_dir_, scatter_turn_timeout_);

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

  if (phase_ == Phase::kScatterDrop)
  {
    return runScatterDrop(now);
  }
  if (phase_ == Phase::kScatterPush)
  {
    return runScatterPush(now);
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
    // 然后由 kScatterRest 把框抬回 135°，交给流程二。
    publishZero();
    spin_last_yaw_ = world_->odom().yaw;
    spin_accum_rad_ = 0.0;
    scatter_start_time_ = now;
    scatter_pushed_m_ = 0.0;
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

  const FineAlignInfo& near = world_->fineAlign();
  const bool near_fresh = world_->fineAlignFresh(near_feedback_timeout_);

  // 近端目标进入框内是灵活触发条件：连续满足 trigger_dwell 后，
  // 追加一段前冲 + 固定角度自转，不再等距离保底。
  if (near_fresh && near.valid && near.target_in_frame)
  {
    if (!trigger_active_)
    {
      trigger_active_ = true;
      trigger_since_ = now;
      ROS_INFO("[VisionServoCharge:%s] near target in frame at %.2f m "
               "(state=%s), waiting %.2f s to confirm", name().c_str(),
               traveled_m, near.state.c_str(), near_trigger_dwell_);
    }
    else if (secondsSince(trigger_since_) >= near_trigger_dwell_)
    {
      beginScatter(now);
      return BT::NodeStatus::RUNNING;
    }
  }
  else if (trigger_active_)
  {
    trigger_active_ = false;
    ROS_WARN("[VisionServoCharge:%s] near target left frame before trigger "
             "dwell", name().c_str());
  }

  double vx_cmd = vx_;
  double vy_cmd = 0.0;
  double wz_cmd = 0.0;
  double theta_body_deg = 0.0;
  double hold_err_deg = 0.0;
  bool near_servo_active = false;
  double near_err_u = 0.0;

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
    near_servo_logged_ = false;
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
      ROS_WARN("[VisionServoCharge:%s] far target lost at %.2f m, switching "
               "to %s", name().c_str(), traveled_m,
               (near_fresh && near.valid) ? "near servo" : "yaw hold");
    }

    if (near_fresh && near.valid)
    {
      // 近端视觉伺服：保持巡航前进和航向，用近端图像横向误差做横移修正。
      near_servo_active = true;
      near_err_u = near.err_u;
      if (std::fabs(near.err_u) > near_vy_deadband_)
      {
        vy_cmd = std::clamp(-near_lateral_gain_ * near.err_u, -near_max_vy_,
                            near_max_vy_);
      }
      const double hold_err = wrapPi(start_yaw_ - world_->odom().yaw);
      hold_err_deg = hold_err * 180.0 / M_PI;
      wz_cmd = std::clamp(hold_gain_ * hold_err, -hold_max_wz_,
                          hold_max_wz_);
      if (std::fabs(hold_err) < 0.01)
      {
        wz_cmd = 0.0;
      }
      holding_ = false;
      if (!near_servo_logged_)
      {
        near_servo_logged_ = true;
        ROS_INFO("[VisionServoCharge:%s] near servo active: err_u=%.3f "
                 "state=%s, cmd vx=%.3f vy=%.3f wz=%.3f", name().c_str(),
                 near.err_u, near.state.c_str(), vx_cmd, vy_cmd, wz_cmd);
      }
    }
    else if (hold_gain_ > 0.0)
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
               theta_body_deg, vx_cmd, vy_cmd, wz_cmd);
    }
    else if (near_servo_active)
    {
      ROS_INFO("[VisionServoCharge:%s] progress %.2f / %.2f m, %.1f s, "
               "near servo err_u=%.3f, yaw err=%.1f deg, "
               "cmd vx=%.3f vy=%.3f wz=%.3f", name().c_str(), traveled_m,
               distance_, elapsed, near_err_u, hold_err_deg, vx_cmd, vy_cmd,
               wz_cmd);
    }
    else
    {
      ROS_INFO("[VisionServoCharge:%s] progress %.2f / %.2f m, %.1f s, "
               "no target, yaw err=%.1f deg, cmd vx=%.3f vy=0.000 wz=%.3f",
               name().c_str(), traveled_m, distance_, elapsed, hold_err_deg,
               vx_cmd, wz_cmd);
    }
  }

  publish(vx_cmd, vy_cmd, wz_cmd);
  return BT::NodeStatus::RUNNING;
}

void VisionServoCharge::beginScatter(
    const std::chrono::steady_clock::time_point& now)
{
  publishZero();
  scatter_start_time_ = now;
  scatter_pushed_m_ = 0.0;
  trigger_active_ = true;
  servo_settle_start_ = now;
  phase_ = Phase::kScatterDrop;
  sendServo(scatter_mid_angle_deg_);

  ROS_INFO("[VisionServoCharge:%s] scatter trigger confirmed: frame -> %.1f "
           "deg, wait %.2f s, then push %.2f m at %.2f m/s and spin %.1f deg",
           name().c_str(), scatter_mid_angle_deg_, scatter_mid_settle_,
           scatter_extra_distance_, scatter_speed_, scatter_turn_deg_);
}

BT::NodeStatus VisionServoCharge::runScatterDrop(
    const std::chrono::steady_clock::time_point& now)
{
  publishZero();
  if (secondsSince(servo_settle_start_) < scatter_mid_settle_)
  {
    return BT::NodeStatus::RUNNING;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale before scatter push",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  scatter_start_x_ = world_->odom().x;
  scatter_start_y_ = world_->odom().y;
  scatter_yaw_ = world_->odom().yaw;
  scatter_start_time_ = now;
  phase_ = Phase::kScatterPush;

  ROS_INFO("[VisionServoCharge:%s] scatter push start: %.2f m at %.2f m/s, "
           "frame held at %.1f deg", name().c_str(), scatter_extra_distance_,
           scatter_speed_, scatter_mid_angle_deg_);
  publish(scatter_speed_, 0.0, 0.0);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VisionServoCharge::runScatterPush(
    const std::chrono::steady_clock::time_point& now)
{
  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale during scatter push",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  const OdomInfo& odom = world_->odom();
  const double pushed =
      std::hypot(odom.x - scatter_start_x_, odom.y - scatter_start_y_);

  if (pushed >= scatter_extra_distance_)
  {
    publishZero();
    scatter_pushed_m_ = pushed;
    spin_last_yaw_ = odom.yaw;
    spin_accum_rad_ = 0.0;
    scatter_start_time_ = now;
    phase_ = Phase::kScatterSpin;
    ROS_INFO("[VisionServoCharge:%s] scatter push done: %.2f m; spin %.1f deg "
             "in place at %.2f rad/s", name().c_str(), pushed,
             scatter_turn_deg_, scatter_turn_wz_);
    return BT::NodeStatus::RUNNING;
  }

  if (secondsSince(scatter_start_time_) >= scatter_push_timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] scatter push timeout: %.2f / %.2f m",
              name().c_str(), pushed, scatter_extra_distance_);
    return BT::NodeStatus::FAILURE;
  }

  const double yaw_err = wrapPi(scatter_yaw_ - odom.yaw);
  double wz = std::clamp(hold_gain_ * yaw_err, -hold_max_wz_, hold_max_wz_);
  if (std::fabs(yaw_err) < 0.01)
  {
    wz = 0.0;
  }
  publish(scatter_speed_, 0.0, wz);

  if (secondsSince(last_log_) >= 0.2)
  {
    last_log_ = now;
    ROS_INFO("[VisionServoCharge:%s] scatter push %.2f / %.2f m, "
             "yaw err=%.1f deg, cmd vx=%.3f wz=%.3f", name().c_str(), pushed,
             scatter_extra_distance_, yaw_err * 180.0 / M_PI, scatter_speed_,
             wz);
  }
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
  ROS_INFO("[VisionServoCharge:%s] scatter done: pushed %.2f m, spun %.1f deg, "
           "frame back to %.1f deg", name().c_str(), scatter_pushed_m_,
           scatter_turn_deg_, scatter_rest_angle_deg_);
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
    const char* phase_name = "scatter drop";
    if (phase_ == Phase::kScatterPush)
    {
      phase_name = "scatter push";
    }
    else if (phase_ == Phase::kScatterSpin)
    {
      phase_name = "scatter spin";
    }
    else if (phase_ == Phase::kScatterRest)
    {
      phase_name = "scatter rest";
    }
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
        !std::isfinite(range))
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
  trigger_active_ = false;
  near_servo_logged_ = false;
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
