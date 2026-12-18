#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/servo.h>
#include <rescue_control/bt_nodes/select_target.h>
#include <rescue_control/decision/field_layout.h>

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
                                     MotionPlanner* motion_planner,
                                     ros::Publisher* servo_pub,
                                     const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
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
           BT::InputPort<int>("scan_class_mask", 1,
                              "green target class mask during scatter scan"),
           BT::InputPort<double>("scan_min_conf", 0.5,
                                 "minimum detection confidence during scan"),
           BT::InputPort<double>("isolation_radius", 0.3,
                                 "neighbor radius for isolation score, meters"),
           BT::InputPort<bool>("impact_turn_west", false,
                               "after first impact turn to fixed field heading "
                               "instead of spinning scatter_turn_deg"),
           BT::InputPort<double>("impact_yaw_world_deg", 180.0,
                                 "field-frame target yaw (+x east, +y north, "
                                 "CCW positive), deg"),
           BT::InputPort<double>("impact_turn_gain", 2.0,
                                 "yaw-error gain for impact heading turn"),
           BT::InputPort<double>("impact_turn_tol_deg", 3.0,
                                 "heading tolerance to finish impact turn, deg"),
           BT::InputPort<double>("map_rotation_deg", 0.0,
                                 "field placement rotation calibration, deg"),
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
      !getInput("scatter_rest_settle", scatter_rest_settle_) ||
      !getInput("scan_class_mask", scan_class_mask_) ||
      !getInput("scan_min_conf", scan_min_conf_) ||
      !getInput("isolation_radius", isolation_radius_) ||
      !getInput("impact_turn_west", impact_turn_west_) ||
      !getInput("impact_yaw_world_deg", impact_yaw_world_deg_) ||
      !getInput("impact_turn_gain", impact_turn_gain_) ||
      !getInput("impact_turn_tol_deg", impact_turn_tol_deg_) ||
      !getInput("map_rotation_deg", map_rotation_deg_))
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
      !std::isfinite(scatter_rest_settle_) ||
      !std::isfinite(scan_min_conf_) ||
      !std::isfinite(isolation_radius_) ||
      !std::isfinite(impact_yaw_world_deg_) ||
      !std::isfinite(impact_turn_gain_) ||
      !std::isfinite(impact_turn_tol_deg_) ||
      !std::isfinite(map_rotation_deg_))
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
  if (scan_class_mask_ < 0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scan_class_mask %d, using 1",
             name().c_str(), scan_class_mask_);
    scan_class_mask_ = 1;
  }
  if (scan_min_conf_ < 0.0 || scan_min_conf_ > 1.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid scan_min_conf %.2f, using 0.5",
             name().c_str(), scan_min_conf_);
    scan_min_conf_ = 0.5;
  }
  if (isolation_radius_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid isolation_radius %.2f, using 0.3",
             name().c_str(), isolation_radius_);
    isolation_radius_ = 0.3;
  }
  if (impact_turn_gain_ <= 0.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid impact_turn_gain %.2f, using 2.0",
             name().c_str(), impact_turn_gain_);
    impact_turn_gain_ = 2.0;
  }
  if (impact_turn_tol_deg_ <= 0.0 || impact_turn_tol_deg_ > 30.0)
  {
    ROS_WARN("[VisionServoCharge:%s] invalid impact_turn_tol_deg %.1f, "
             "using 3.0", name().c_str(), impact_turn_tol_deg_);
    impact_turn_tol_deg_ = 3.0;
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
  if (impact_turn_west_)
  {
    ROS_INFO("[VisionServoCharge:%s] distance-only arrival; turn to field "
             "yaw %.1f deg gain=%.2f tol=%.1f deg max_wz=%.2f rad/s "
             "map_rotation=%.1f deg timeout=%.1f s; rest %.1f deg",
             name().c_str(), impact_yaw_world_deg_, impact_turn_gain_,
             impact_turn_tol_deg_, scatter_turn_wz_, map_rotation_deg_,
             scatter_turn_timeout_, scatter_rest_angle_deg_);
  }
  else
  {
    ROS_INFO("[VisionServoCharge:%s] distance-only arrival; spin %.1f deg "
             "at %.2f rad/s dir=%d timeout=%.1f s; rest %.1f deg; scan "
             "class_mask=0x%02x min_conf=%.2f isolation_radius=%.2f m",
             name().c_str(), scatter_turn_deg_, scatter_turn_wz_,
             scatter_turn_dir_, scatter_turn_timeout_,
             scatter_rest_angle_deg_, scan_class_mask_, scan_min_conf_,
             isolation_radius_);
  }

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

  if (phase_ == Phase::kImpactTurn)
  {
    return runImpactTurn(now);
  }
  if (phase_ == Phase::kScatterSpin)
  {
    return runScatterSpin(now);
  }
  if (phase_ == Phase::kFaceTarget)
  {
    return runFaceTarget(now);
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
    // 到点后不再直接结束：首次撞击完成后按配置转向场地固定方向
    // （默认西向），或沿用旧的相对自转；最后由 kScatterRest 恢复搜索角。
    publishZero();
    scatter_start_time_ = now;
    if (impact_turn_west_)
    {
      Pose2D start;
      const uint8_t spawn_id = world_->field().spawn_id;
      if (!world_->fieldKnown() ||
          !startWorldPose(static_cast<int>(spawn_id), start) ||
          !world_->hasInitialYaw())
      {
        phase_ = Phase::kDone;
        ROS_ERROR("[VisionServoCharge:%s] cannot turn to world yaw %.1f deg: "
                  "field/spawn (%u) or initial yaw unavailable",
                  name().c_str(), impact_yaw_world_deg_, spawn_id);
        return BT::NodeStatus::FAILURE;
      }
      const double map_rotation_rad = map_rotation_deg_ * M_PI / 180.0;
      const double map_yaw_world =
          start.yaw - world_->fieldInitialChassisYaw() - map_rotation_rad;
      impact_target_yaw_map_ = wrapPi(
          impact_yaw_world_deg_ * M_PI / 180.0 - map_yaw_world);
      phase_ = Phase::kImpactTurn;
      ROS_INFO("[VisionServoCharge:%s] distance reached: %.2f m in %.2f s; "
               "turning to field yaw %.1f deg (map yaw %.1f deg, spawn=%u, "
               "chassis yaw %.1f deg)", name().c_str(), traveled_m, elapsed,
               impact_yaw_world_deg_, impact_target_yaw_map_ * 180.0 / M_PI,
               spawn_id, world_->chassisYaw() * 180.0 / M_PI);
      return BT::NodeStatus::RUNNING;
    }
    resetScanTargets();
    spin_last_yaw_ = world_->odom().yaw;
    spin_accum_rad_ = 0.0;
    phase_ = Phase::kScatterSpin;
    ROS_INFO("[VisionServoCharge:%s] distance reached: %.2f m in %.2f s; "
             "mandatory spin %.1f deg at %.2f rad/s dir=%d while scanning "
             "isolated green targets", name().c_str(),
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

BT::NodeStatus VisionServoCharge::runImpactTurn(
    const std::chrono::steady_clock::time_point& now)
{
  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale during impact turn",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  const double yaw = world_->chassisYaw();
  const double err = wrapPi(impact_target_yaw_map_ - yaw);
  const double tol = impact_turn_tol_deg_ * M_PI / 180.0;
  if (std::fabs(err) <= tol)
  {
    publishZero();
    servo_settle_start_ = now;
    phase_ = Phase::kScatterRest;
    sendServo(scatter_rest_angle_deg_);
    ROS_INFO("[VisionServoCharge:%s] impact turn done: yaw %.1f deg "
             "(target %.1f deg, err %+.1f deg) in %.2f s; frame -> %.1f deg",
             name().c_str(), yaw * 180.0 / M_PI,
             impact_target_yaw_map_ * 180.0 / M_PI, err * 180.0 / M_PI,
             secondsSince(scatter_start_time_), scatter_rest_angle_deg_);
    return BT::NodeStatus::RUNNING;
  }

  if (secondsSince(scatter_start_time_) >= scatter_turn_timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] impact turn timeout: yaw %.1f deg, "
              "target %.1f deg, err %+.1f deg", name().c_str(),
              yaw * 180.0 / M_PI, impact_target_yaw_map_ * 180.0 / M_PI,
              err * 180.0 / M_PI);
    return BT::NodeStatus::FAILURE;
  }

  const double wz = std::clamp(impact_turn_gain_ * err, -scatter_turn_wz_,
                               scatter_turn_wz_);
  publish(0.0, 0.0, wz);
  if (secondsSince(last_log_) >= 0.2)
  {
    last_log_ = now;
    ROS_INFO("[VisionServoCharge:%s] impact turn yaw %.1f -> %.1f deg, "
             "err %+.1f deg, cmd wz=%.3f", name().c_str(),
             yaw * 180.0 / M_PI, impact_target_yaw_map_ * 180.0 / M_PI,
             err * 180.0 / M_PI, wz);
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
  sampleScanTargets();

  const double target_rad = scatter_turn_deg_ * M_PI / 180.0;
  const double tol = 2.0 * M_PI / 180.0;
  const bool done = (scatter_turn_dir_ > 0)
                        ? (spin_accum_rad_ >= target_rad - tol)
                        : (spin_accum_rad_ <= -target_rad + tol);
  if (done)
  {
    publishZero();
    selectScanTarget();
    if (scan_best_valid_)
    {
      face_target_yaw_map_ =
          std::atan2(scan_best_y_ - odom.y, scan_best_x_ - odom.x);
      face_start_time_ = now;
      last_log_ = now;
      phase_ = Phase::kFaceTarget;
      ROS_INFO("[VisionServoCharge:%s] scatter spin done: %.1f deg in %.2f s; "
               "best green block map=(%.2f, %.2f) neighbors=%d score=%.2f "
               "conf=%.2f; facing map yaw %.1f deg (chassis %.1f deg)",
               name().c_str(), spin_accum_rad_ * 180.0 / M_PI,
               secondsSince(scatter_start_time_), scan_best_x_,
               scan_best_y_, scan_best_neighbors_, scan_best_score_,
               scan_best_conf_, face_target_yaw_map_ * 180.0 / M_PI,
               world_->chassisYaw() * 180.0 / M_PI);
      return BT::NodeStatus::RUNNING;
    }
    servo_settle_start_ = now;
    phase_ = Phase::kScatterRest;
    sendServo(scatter_rest_angle_deg_);
    ROS_INFO("[VisionServoCharge:%s] scatter spin done: %.1f deg in %.2f s; "
             "no green target found, frame -> %.1f deg", name().c_str(),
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

BT::NodeStatus VisionServoCharge::runFaceTarget(
    const std::chrono::steady_clock::time_point& now)
{
  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] odometry stale while facing target",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  const double yaw = world_->chassisYaw();
  const double err = wrapPi(face_target_yaw_map_ - yaw);
  const double tol = impact_turn_tol_deg_ * M_PI / 180.0;
  if (std::fabs(err) <= tol)
  {
    publishZero();
    servo_settle_start_ = now;
    sendServo(scatter_rest_angle_deg_);
    phase_ = Phase::kScatterRest;
    ROS_INFO("[VisionServoCharge:%s] face target done: yaw %.1f deg "
             "(target %.1f deg, err %+.1f deg) in %.2f s; frame -> %.1f deg",
             name().c_str(), yaw * 180.0 / M_PI,
             face_target_yaw_map_ * 180.0 / M_PI, err * 180.0 / M_PI,
             secondsSince(face_start_time_), scatter_rest_angle_deg_);
    return BT::NodeStatus::RUNNING;
  }

  if (secondsSince(face_start_time_) >= scatter_turn_timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[VisionServoCharge:%s] face target timeout: yaw %.1f deg, "
              "target %.1f deg, err %+.1f deg", name().c_str(),
              yaw * 180.0 / M_PI, face_target_yaw_map_ * 180.0 / M_PI,
              err * 180.0 / M_PI);
    return BT::NodeStatus::FAILURE;
  }

  const double wz = std::clamp(impact_turn_gain_ * err, -scatter_turn_wz_,
                               scatter_turn_wz_);
  publish(0.0, 0.0, wz);
  if (secondsSince(last_log_) >= 0.2)
  {
    last_log_ = now;
    ROS_INFO("[VisionServoCharge:%s] facing target yaw %.1f -> %.1f deg, "
             "err %+.1f deg, cmd wz=%.3f", name().c_str(),
             yaw * 180.0 / M_PI, face_target_yaw_map_ * 180.0 / M_PI,
             err * 180.0 / M_PI, wz);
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
  if (impact_turn_west_)
  {
    ROS_INFO("[VisionServoCharge:%s] impact turn finished: field yaw %.1f deg, "
             "frame back to %.1f deg", name().c_str(), impact_yaw_world_deg_,
             scatter_rest_angle_deg_);
  }
  else
  {
    ROS_INFO("[VisionServoCharge:%s] scatter done: spun %.1f deg, "
             "frame back to %.1f deg", name().c_str(), scatter_turn_deg_,
             scatter_rest_angle_deg_);
  }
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
        phase_ == Phase::kImpactTurn
            ? "impact turn"
            : (phase_ == Phase::kScatterSpin
                   ? "scatter spin"
                   : (phase_ == Phase::kFaceTarget ? "face target"
                                                   : "scatter rest"));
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

void VisionServoCharge::resetScanTargets()
{
  scan_last_seq_ = 0;
  scan_have_seq_ = false;
  scan_best_valid_ = false;
  scan_best_x_ = 0.0;
  scan_best_y_ = 0.0;
  scan_best_score_ = 0.0;
  scan_best_conf_ = 0.0;
  scan_best_neighbors_ = 0;
}

void VisionServoCharge::sampleScanTargets()
{
  if (!world_->odomFresh(odom_timeout_) || !world_->blocksFresh(blocks_timeout_) ||
      !world_->blocks())
  {
    return;
  }
  const uint64_t seq = world_->blocksSeq();
  if (scan_have_seq_ && seq == scan_last_seq_)
  {
    return;
  }
  scan_last_seq_ = seq;
  scan_have_seq_ = true;

  // 连续调用 SelectTarget/findBestTarget 的孤立度评分：
  // 邻居数越少越分散；同孤立度时距离更近、置信度更高者优先。
  TargetFilter filter;
  filter.class_mask = scan_class_mask_;
  filter.min_conf = scan_min_conf_;
  filter.range_min = range_min_;
  filter.range_max = range_max_;
  filter.corridor_deg = 180.0;
  filter.isolation_radius = isolation_radius_;
  TargetCandidate best;
  std::string reason;
  if (!findBestTarget(*world_, filter, odom_timeout_, blocks_timeout_,
                      best, reason))
  {
    return;
  }
  const bool better =
      !scan_best_valid_ || best.score < scan_best_score_ - 1e-9 ||
      (std::fabs(best.score - scan_best_score_) <= 1e-9 &&
       best.confidence > scan_best_conf_);
  if (!better)
  {
    return;
  }
  scan_best_valid_ = true;
  scan_best_x_ = best.map_x;
  scan_best_y_ = best.map_y;
  scan_best_score_ = best.score;
  scan_best_conf_ = best.confidence;
  scan_best_neighbors_ = best.neighbors;
  ROS_INFO("[VisionServoCharge:%s] scan candidate improved: class=%d "
           "map=(%.2f, %.2f) range=%.2f m conf=%.2f neighbors=%d score=%.2f",
           name().c_str(), best.class_id, best.map_x, best.map_y, best.range,
           best.confidence, best.neighbors, best.score);
}

void VisionServoCharge::selectScanTarget()
{
  if (!scan_best_valid_)
  {
    ROS_INFO("[VisionServoCharge:%s] scan collected 0 green block(s)",
             name().c_str());
    return;
  }
  ROS_INFO("[VisionServoCharge:%s] scan selected green block map=(%.2f, %.2f) "
           "neighbors=%d score=%.2f conf=%.2f",
           name().c_str(), scan_best_x_, scan_best_y_, scan_best_neighbors_,
           scan_best_score_, scan_best_conf_);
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
    if (!world_->detectionAllowed(detection)) continue;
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
  motion_planner_->publish(msg);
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
  resetScanTargets();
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
