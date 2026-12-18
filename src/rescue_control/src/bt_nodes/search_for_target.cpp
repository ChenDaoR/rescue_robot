#include <rescue_control/bt_nodes/search_for_target.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/PoseCommand.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTurnTolRad = 2.0 * kPi / 180.0;
constexpr double kSuppressZoneHalfAngleRad = 60.0 * kPi / 180.0;
// 放弃当前目标后，车头朝向该点且距离不远时抑制近端目标。
// 实车中后退 0.2 m 再扫描会改变航向十余度，原 ±20° 窗过窄会让同一堆目标
// 在扫描第一步就重新被锁定，因此放宽到 ±45°。
constexpr double kSkipHalfAngleRad = 45.0 * kPi / 180.0;
constexpr double kSkipMaxDistance = 1.5;
constexpr double kRetreatStallWindow = 1.0;     // s
constexpr double kRetreatStallProgress = 0.01;  // m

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

SearchForTarget::SearchForTarget(const std::string& name,
                                 const BT::NodeConfig& config,
                                 MotionPlanner* motion_planner,
                                 WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList SearchForTarget::providedPorts()
{
  return { BT::InputPort<int>("class_mask", 1,
                              "target class bitmask, bit class_id"),
           BT::InputPort<int>("required_class", -1,
                              "required near target class, -1 allows any"),
           BT::InputPort<double>("min_conf", 0.5,
                                 "minimum detection confidence"),
           BT::InputPort<double>("range_min", 0.5,
                                 "minimum target distance, meters"),
           BT::InputPort<double>("range_max", 1.3,
                                 "maximum target distance, meters"),
           BT::InputPort<double>("corridor_deg", 35.0,
                                 "max |bearing| from body +x, degrees"),
           BT::InputPort<double>("isolation_radius", 0.3,
                                 "neighbor radius for isolation score, meters"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("blocks_timeout", 0.4,
                                 "max accepted detection age, seconds"),
           BT::InputPort<double>("retreat_distance", 0.6,
                                 "fixed reverse distance before detection, m"),
           BT::InputPort<double>("retreat_speed", 0.35,
                                 "reverse speed, m/s"),
           BT::InputPort<bool>("gyro_escape_enable", true,
                               "try CMD_POSE spin+field-motion escape on retreat stall"),
           BT::InputPort<double>("gyro_escape_speed", 0.25,
                                 "field-frame translation speed during escape, m/s"),
           BT::InputPort<double>("gyro_escape_spin_wz", 1.0,
                                 "spin rate during gyro escape, rad/s"),
           BT::InputPort<double>("gyro_escape_duration", 3.0,
                                 "maximum gyro escape attempt duration, s"),
           BT::InputPort<double>("gyro_escape_min_progress", 0.20,
                                 "outward displacement counted as escape progress, m"),
           BT::InputPort<double>("settle", 0.3,
                                 "settle time after retreat and after each turn, s"),
           BT::InputPort<double>("detect_window", 0.6,
                                 "stationary observation window at each heading, s"),
           BT::InputPort<int>("detect_hits", 2,
                              "minimum detection frames with a selectable target"),
           BT::InputPort<double>("turn_step_deg", 0.0,
                                 "rotation step, deg; <=0 means corridor/2"),
           BT::InputPort<double>("turn_wz", 0.8,
                                 "in-place scan angular velocity, rad/s"),
           BT::InputPort<int>("turn_dir", 1,
                              "scan direction: +1 CCW, -1 CW"),
           BT::InputPort<double>("turn_timeout", 3.0,
                                 "timeout for one rotation step, s"),
           BT::InputPort<double>("scan_timeout", 45.0,
                                 "overall scan timeout, s"),
           BT::InputPort<double>("wait_timeout", 3.0,
                                 "max wait for odometry at start, s"),
           BT::InputPort<double>("near_feedback_timeout", 0.3,
                                 "max accepted near_align feedback age, s"),
           BT::InputPort<double>("near_min_conf", 0.4,
                                 "minimum near_align confidence to treat a "
                                 "near target as present"),
           BT::InputPort<double>("near_confirm_dwell", 0.2,
                                 "how long the near target must stay present, s"),
           BT::InputPort<double>("lock_extra_turn_deg", 10.0,
                                 "extra in-place turn after finding a target "
                                 "before fine align, deg"),
           BT::InputPort<double>("eval_extra_deg", 30.0,
                                 "continue scanning this many degrees after "
                                 "first target confirmation for evaluation"),
           BT::InputPort<double>("eval_hfov_deg", 86.25,
                                 "camera horizontal FOV for err_u -> bearing, deg"),
           BT::InputPort<double>("face_tol_deg", 2.0,
                                 "yaw tolerance when facing selected target, deg"),
           BT::InputPort<bool>("zone_valid", false,
                               "true when the own safe-zone rectangle is known"),
           BT::InputPort<double>("zone_x_min", 0.0,
                                 "own safe-zone map x min"),
           BT::InputPort<double>("zone_x_max", 0.0,
                                 "own safe-zone map x max"),
           BT::InputPort<double>("zone_y_min", 0.0,
                                 "own safe-zone map y min"),
           BT::InputPort<double>("zone_y_max", 0.0,
                                 "own safe-zone map y max"),
           BT::InputPort<double>("near_zone_suppress_margin", 0.8,
                                 "suppress near-camera targets this close to "
                                 "the own safe zone, m"),
           BT::OutputPort<bool>("hard_fail",
                                "set true when a full 360 deg scan finds nothing"),
           BT::OutputPort<std::string>("target_source",
                                       "camera: unified single-camera target"),
           BT::OutputPort<double>("target_x", "target map x, meters"),
           BT::OutputPort<double>("target_y", "target map y, meters"),
           BT::OutputPort<int>("target_class", "target class id"),
           BT::OutputPort<double>("target_range", "distance at selection, m"),
           BT::OutputPort<double>("target_bearing_deg",
                                 "body bearing at selection, degrees"),
           BT::OutputPort<double>("target_conf", "detection confidence") };
}

BT::NodeStatus SearchForTarget::onStart()
{
  setOutput("hard_fail", false);

  auto need = [this](const char* key, auto& out) {
    if (!getInput(key, out))
    {
      ROS_ERROR("[SearchForTarget:%s] missing input port: %s",
                name().c_str(), key);
      return false;
    }
    return true;
  };

  if (!need("class_mask", filter_.class_mask) ||
      !need("required_class", required_class_) ||
      !need("min_conf", filter_.min_conf) ||
      !need("range_min", filter_.range_min) ||
      !need("range_max", filter_.range_max) ||
      !need("corridor_deg", filter_.corridor_deg) ||
      !need("isolation_radius", filter_.isolation_radius) ||
      !need("odom_timeout", odom_timeout_) ||
      !need("blocks_timeout", blocks_timeout_) ||
      !need("retreat_distance", retreat_distance_) ||
      !need("retreat_speed", retreat_speed_) ||
      !need("gyro_escape_enable", gyro_escape_enable_) ||
      !need("gyro_escape_speed", gyro_escape_speed_) ||
      !need("gyro_escape_spin_wz", gyro_escape_spin_wz_) ||
      !need("gyro_escape_duration", gyro_escape_duration_) ||
      !need("gyro_escape_min_progress", gyro_escape_min_progress_) ||
      !need("settle", settle_) ||
      !need("detect_window", detect_window_) ||
      !need("detect_hits", detect_hits_) ||
      !need("turn_step_deg", turn_step_deg_) ||
      !need("turn_wz", turn_wz_) ||
      !need("turn_dir", turn_dir_) ||
      !need("turn_timeout", turn_timeout_) ||
      !need("scan_timeout", scan_timeout_) ||
      !need("wait_timeout", wait_timeout_) ||
      !need("near_feedback_timeout", near_feedback_timeout_) ||
      !need("near_min_conf", near_min_conf_) ||
      !need("near_confirm_dwell", near_confirm_dwell_) ||
      !need("lock_extra_turn_deg", lock_extra_turn_deg_) ||
      !need("eval_extra_deg", eval_extra_deg_) ||
      !need("eval_hfov_deg", eval_hfov_deg_) ||
      !need("face_tol_deg", face_tol_deg_))
  {
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  getInput("zone_valid", zone_valid_);
  getInput("zone_x_min", zone_x_min_);
  getInput("zone_x_max", zone_x_max_);
  getInput("zone_y_min", zone_y_min_);
  getInput("zone_y_max", zone_y_max_);
  getInput("near_zone_suppress_margin", near_zone_suppress_margin_);

  if (!std::isfinite(filter_.min_conf) || !std::isfinite(filter_.range_min) ||
      !std::isfinite(filter_.range_max) ||
      !std::isfinite(filter_.corridor_deg) ||
      !std::isfinite(filter_.isolation_radius) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(blocks_timeout_) ||
      !std::isfinite(retreat_distance_) || !std::isfinite(retreat_speed_) ||
      !std::isfinite(gyro_escape_speed_) ||
      !std::isfinite(gyro_escape_spin_wz_) ||
      !std::isfinite(gyro_escape_duration_) ||
      !std::isfinite(gyro_escape_min_progress_) ||
      !std::isfinite(settle_) || !std::isfinite(detect_window_) ||
      !std::isfinite(turn_step_deg_) || !std::isfinite(turn_wz_) ||
      !std::isfinite(turn_timeout_) || !std::isfinite(scan_timeout_) ||
      !std::isfinite(wait_timeout_) ||
      !std::isfinite(near_feedback_timeout_) ||
      !std::isfinite(near_min_conf_) ||
      !std::isfinite(near_confirm_dwell_) ||
      !std::isfinite(lock_extra_turn_deg_) ||
      !std::isfinite(eval_extra_deg_) ||
      !std::isfinite(eval_hfov_deg_) ||
      !std::isfinite(face_tol_deg_))
  {
    ROS_ERROR("[SearchForTarget:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (filter_.class_mask < 0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid class_mask %d, using 1",
             name().c_str(), filter_.class_mask);
    filter_.class_mask = 1;
  }
  if (filter_.min_conf < 0.0 || filter_.min_conf > 1.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid min_conf %.2f, using 0.5",
             name().c_str(), filter_.min_conf);
    filter_.min_conf = 0.5;
  }
  if (filter_.range_min <= 0.0 || filter_.range_max <= filter_.range_min)
  {
    ROS_WARN("[SearchForTarget:%s] invalid range [%.2f, %.2f], using [0.5, 1.3]",
             name().c_str(), filter_.range_min, filter_.range_max);
    filter_.range_min = 0.5;
    filter_.range_max = 1.3;
  }
  if (filter_.corridor_deg <= 0.0 || filter_.corridor_deg > 180.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid corridor %.1f deg, using 35",
             name().c_str(), filter_.corridor_deg);
    filter_.corridor_deg = 35.0;
  }
  if (filter_.isolation_radius <= 0.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid isolation_radius %.2f, using 0.3",
             name().c_str(), filter_.isolation_radius);
    filter_.isolation_radius = 0.3;
  }
  if (odom_timeout_ <= 0.0)
  {
    odom_timeout_ = 0.5;
  }
  if (blocks_timeout_ <= 0.0)
  {
    blocks_timeout_ = 0.4;
  }
  if (retreat_distance_ < 0.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid retreat_distance %.2f, using 0",
             name().c_str(), retreat_distance_);
    retreat_distance_ = 0.0;
  }
  if (retreat_speed_ <= 0.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid retreat_speed %.2f, using 0.35",
             name().c_str(), retreat_speed_);
    retreat_speed_ = 0.35;
  }
  if (gyro_escape_speed_ <= 0.0)
  {
    gyro_escape_speed_ = 0.25;
  }
  if (gyro_escape_duration_ <= 0.0)
  {
    gyro_escape_duration_ = 3.0;
  }
  if (gyro_escape_min_progress_ < 0.0)
  {
    gyro_escape_min_progress_ = 0.0;
  }
  if (settle_ < 0.0)
  {
    settle_ = 0.0;
  }
  if (detect_window_ <= 0.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid detect_window %.2f, using 0.6",
             name().c_str(), detect_window_);
    detect_window_ = 0.6;
  }
  if (detect_hits_ < 1)
  {
    ROS_WARN("[SearchForTarget:%s] invalid detect_hits %d, using 1",
             name().c_str(), detect_hits_);
    detect_hits_ = 1;
  }
  if (turn_step_deg_ <= 0.0)
  {
    turn_step_deg_ = 0.5 * filter_.corridor_deg;
  }
  if (turn_step_deg_ > filter_.corridor_deg)
  {
    ROS_WARN("[SearchForTarget:%s] turn_step_deg %.1f > corridor %.1f, "
             "clamping to corridor", name().c_str(), turn_step_deg_,
             filter_.corridor_deg);
    turn_step_deg_ = filter_.corridor_deg;
  }
  if (turn_step_deg_ < 1.0)
  {
    turn_step_deg_ = 1.0;
  }
  if (turn_step_deg_ > 90.0)
  {
    ROS_WARN("[SearchForTarget:%s] turn_step_deg %.1f too large, using 90",
             name().c_str(), turn_step_deg_);
    turn_step_deg_ = 90.0;
  }
  if (turn_wz_ <= 0.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid turn_wz %.2f, using 0.8",
             name().c_str(), turn_wz_);
    turn_wz_ = 0.8;
  }
  if (turn_dir_ != 1 && turn_dir_ != -1)
  {
    ROS_WARN("[SearchForTarget:%s] invalid turn_dir %d, using +1",
             name().c_str(), turn_dir_);
    turn_dir_ = 1;
  }
  if (turn_timeout_ <= 0.0)
  {
    turn_timeout_ = 3.0;
  }
  if (scan_timeout_ <= 0.0)
  {
    scan_timeout_ = 45.0;
  }
  if (wait_timeout_ <= 0.0)
  {
    wait_timeout_ = 3.0;
  }
  if (near_feedback_timeout_ <= 0.0)
  {
    near_feedback_timeout_ = 0.3;
  }
  if (near_min_conf_ < 0.0 || near_min_conf_ > 1.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid near_min_conf %.2f, using 0.4",
             name().c_str(), near_min_conf_);
    near_min_conf_ = 0.4;
  }
  if (near_confirm_dwell_ < 0.0)
  {
    near_confirm_dwell_ = 0.2;
  }
  if (lock_extra_turn_deg_ < 0.0 || lock_extra_turn_deg_ > 90.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid lock_extra_turn_deg %.1f, using 10",
             name().c_str(), lock_extra_turn_deg_);
    lock_extra_turn_deg_ = 10.0;
  }
  if (eval_extra_deg_ < 0.0 || eval_extra_deg_ > 180.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid eval_extra_deg %.1f, using 30",
             name().c_str(), eval_extra_deg_);
    eval_extra_deg_ = 30.0;
  }
  if (eval_hfov_deg_ <= 1.0 || eval_hfov_deg_ >= 179.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid eval_hfov_deg %.1f, using 86.25",
             name().c_str(), eval_hfov_deg_);
    eval_hfov_deg_ = 86.25;
  }
  if (face_tol_deg_ <= 0.0 || face_tol_deg_ > 30.0)
  {
    ROS_WARN("[SearchForTarget:%s] invalid face_tol_deg %.1f, using 2.0",
             name().c_str(), face_tol_deg_);
    face_tol_deg_ = 2.0;
  }
  if (!std::isfinite(zone_x_min_) || !std::isfinite(zone_x_max_) ||
      !std::isfinite(zone_y_min_) || !std::isfinite(zone_y_max_) ||
      !std::isfinite(near_zone_suppress_margin_) ||
      zone_x_min_ > zone_x_max_ || zone_y_min_ > zone_y_max_ ||
      near_zone_suppress_margin_ < 0.0)
  {
    zone_valid_ = false;
    near_zone_suppress_margin_ = 0.0;
  }
  filter_.zone_valid = zone_valid_;
  filter_.zone_x_min = zone_x_min_;
  filter_.zone_x_max = zone_x_max_;
  filter_.zone_y_min = zone_y_min_;
  filter_.zone_y_max = zone_y_max_;

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  precheck_start_ = now;
  phase_ = Phase::kPreCheck;
  move_x0_ = 0.0;
  move_y0_ = 0.0;
  retreat_last_progress_ = 0.0;
  current_step_rad_ = 0.0;
  turn_accum_rad_ = 0.0;
  turn_last_yaw_ = 0.0;
  swept_rad_ = 0.0;
  turn_count_ = 0;
  eval_accum_rad_ = 0.0;
  eval_last_yaw_ = 0.0;
  eval_have_best_ = false;
  eval_best_score_ = 0.0;
  eval_best_conf_ = 0.0;
  eval_best_class_ = -1;
  eval_best_neighbors_ = -1;
  eval_best_target_yaw_ = 0.0;
  eval_best_err_u_ = 0.0;
  face_target_yaw_ = 0.0;
  near_valid_ = false;
  near_since_ = {};
  near_suppress_logged_ = false;
  have_lock_info_ = false;
  locked_class_ = -1;
  locked_conf_ = 0.0;
  lock_turn_accum_rad_ = 0.0;
  lock_turn_last_yaw_ = 0.0;

  publishZero();
  setOutput("target_source", std::string(""));

  ROS_INFO("[SearchForTarget:%s] single camera continuous scan: retreat=%.3f m "
           "speed=%.3f settle=%.2f s turn=%.2f rad/s dir=%d eval_extra=%.1f deg "
           "hfov=%.2f deg face_tol=%.1f deg class_mask=0x%02x confidence>=%.2f "
           "dwell=%.2f s lock_extra=%.1f deg",
           name().c_str(), retreat_distance_, retreat_speed_, settle_,
           turn_wz_, turn_dir_, eval_extra_deg_, eval_hfov_deg_, face_tol_deg_,
           filter_.class_mask, near_min_conf_, near_confirm_dwell_,
           lock_extra_turn_deg_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SearchForTarget::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(start_time_) >= scan_timeout_)
  {
    return finishFailure("scan timeout", false);
  }

  switch (phase_)
  {
    case Phase::kPreCheck:
      publishZero();
      updateNear(now);
      if (nearConfirmed(now))
      {
        if (feedbackIsBlackCore() && !world_->blackCoreCheckDone())
        {
          beginBlackCoreCheck(now);
          return BT::NodeStatus::RUNNING;
        }
        return onTargetConfirmed(now);
      }
      if (!near_valid_ && secondsSince(precheck_start_) >= near_confirm_dwell_)
      {
        phase_ = Phase::kWaitOdom;
        wait_start_ = now;
        return BT::NodeStatus::RUNNING;
      }
      if (near_valid_ &&
          secondsSince(precheck_start_) >= 2.0 * near_confirm_dwell_)
      {
        phase_ = Phase::kWaitOdom;
        wait_start_ = now;
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] pre-check camera (valid=%d)",
                 name().c_str(), near_valid_ ? 1 : 0);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kWaitOdom:
      publishZero();
      if (world_->odomFresh(odom_timeout_))
      {
        if (retreat_distance_ > 0.0)
        {
          move_x0_ = world_->odom().x;
          move_y0_ = world_->odom().y;
          retreat_last_progress_ = 0.0;
          retreat_stall_time_ = now;
          phase_ = Phase::kRetreat;
          ROS_INFO("[SearchForTarget:%s] retreat %.3f m at %.3f m/s",
                   name().c_str(), retreat_distance_, retreat_speed_);
        }
        else
        {
          startScan(now);
        }
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(wait_start_) > wait_timeout_)
      {
        return finishFailure("odometry unavailable at start", false);
      }
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[SearchForTarget:%s] waiting for odometry (%.1f s)",
                 name().c_str(), secondsSince(wait_start_));
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kRetreat:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finishFailure("odometry stale during retreat", false);
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= retreat_distance_)
      {
        publishZero();
        phase_ = Phase::kRetreatSettle;
        phase_start_ = now;
        ROS_INFO("[SearchForTarget:%s] retreat done: %.3f / %.3f m",
                 name().c_str(), moved, retreat_distance_);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(retreat_stall_time_) >= kRetreatStallWindow)
      {
        const double delta = moved - retreat_last_progress_;
        if (delta < kRetreatStallProgress)
        {
          publishZero();
          char reason[160];
          std::snprintf(reason, sizeof(reason),
                        "retreat stalled at %.3f / %.3f m (progress %.3f m "
                        "in %.2f s)", moved, retreat_distance_, delta,
                        kRetreatStallWindow);
          ROS_WARN("[SearchForTarget:%s] %s", name().c_str(), reason);
          if (gyro_escape_enable_)
          {
            const double yaw = world_->chassisYaw();
            escape_dir_x_ = -std::cos(yaw);
            escape_dir_y_ = -std::sin(yaw);
            escape_x0_ = world_->odom().x;
            escape_y0_ = world_->odom().y;
            escape_start_ = now;
            phase_ = Phase::kRetreatEscape;
            phase_start_ = now;
            ROS_WARN("[SearchForTarget:%s] trying CMD_POSE gyro escape: "
                     "field dir=(%.2f,%.2f) speed=%.3f m/s spin=%.2f rad/s",
                     name().c_str(), escape_dir_x_, escape_dir_y_,
                     gyro_escape_speed_, gyro_escape_spin_wz_);
            return BT::NodeStatus::RUNNING;
          }
          return finishFailure(reason, false);
        }
        retreat_last_progress_ = moved;
        retreat_stall_time_ = now;
      }
      publish(-retreat_speed_, 0.0);
      if (motion_planner_->lastBlocked())
      {
        publishZero();
        phase_ = Phase::kRetreatSettle;
        phase_start_ = now;
        ROS_INFO("[SearchForTarget:%s] planning blocked retreat; scan from current pose",
                 name().c_str());
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] retreating %.3f / %.3f m",
                 name().c_str(), moved, retreat_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRetreatEscape:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale during gyro retreat escape", false);
      }
      const OdomInfo& odom = world_->odom();
      const double moved_out =
          (odom.x - escape_x0_) * escape_dir_x_ +
          (odom.y - escape_y0_) * escape_dir_y_;
      const double elapsed = secondsSince(escape_start_);
      if (moved_out >= gyro_escape_min_progress_ ||
          elapsed >= gyro_escape_duration_)
      {
        publishZero();
        char reason[192];
        std::snprintf(reason, sizeof(reason),
                      "retreat stalled; gyro escape %s %.3f m in %.2f s",
                      moved_out >= gyro_escape_min_progress_ ? "moved"
                                                             : "incomplete",
                      moved_out, elapsed);
        ROS_WARN("[SearchForTarget:%s] %s", name().c_str(), reason);
        return finishFailure(reason, false);
      }
      if (motion_planner_)
      {
        rescue_control::PoseCommand msg;
        msg.vx_w = static_cast<float>(escape_dir_x_ * gyro_escape_speed_);
        msg.vy_w = static_cast<float>(escape_dir_y_ * gyro_escape_speed_);
        msg.yaw = static_cast<float>(world_->chassisYaw());
        msg.wz = static_cast<float>(gyro_escape_spin_wz_);
        if (!motion_planner_->publish(msg))
        {
          publishZero();
          phase_ = Phase::kRetreatSettle;
          phase_start_ = now;
          ROS_INFO("[SearchForTarget:%s] planning blocked gyro escape; scan from current pose",
                   name().c_str());
          return BT::NodeStatus::RUNNING;
        }
      }
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] gyro escaping: moved_out=%.3f m "
                 "elapsed=%.2f s yaw=%+.1f deg", name().c_str(), moved_out,
                 elapsed, world_->chassisYaw() * 180.0 / kPi);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRetreatSettle:
      publishZero();
      updateNear(now);
      if (nearConfirmed(now))
      {
        if (feedbackIsBlackCore() && !world_->blackCoreCheckDone())
        {
          beginBlackCoreCheck(now);
          return BT::NodeStatus::RUNNING;
        }
        beginEvalScan(now);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(phase_start_) >= settle_)
      {
        startScan(now);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kScan:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale during continuous scan", false);
      }
      publish(0.0, 0.0, turn_dir_ * turn_wz_);
      const double yaw = world_->odom().yaw;
      const double dyaw = wrapPi(yaw - turn_last_yaw_);
      turn_last_yaw_ = yaw;
      swept_rad_ += std::fabs(dyaw);
      updateNear(now);
      if (nearConfirmed(now))
      {
        if (feedbackIsBlackCore() && !world_->blackCoreCheckDone())
        {
          beginBlackCoreCheck(now);
          return BT::NodeStatus::RUNNING;
        }
        beginEvalScan(now);
        return BT::NodeStatus::RUNNING;
      }
      if (swept_rad_ >= 2.0 * kPi - kTurnTolRad)
      {
        publishZero();
        world_->clearSkipTarget();
        world_->resetEncloseFailCount();
        return finishFailure("full 360 deg scan without a target", true);
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] continuous scan swept %.1f/360 deg, "
                 "cmd wz=%.3f", name().c_str(), swept_rad_ * 180.0 / kPi,
                 turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kEvalScan:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale during evaluation scan", false);
      }
      publish(0.0, 0.0, turn_dir_ * turn_wz_);
      const double yaw = world_->odom().yaw;
      const double dyaw = wrapPi(yaw - eval_last_yaw_);
      eval_last_yaw_ = yaw;
      eval_accum_rad_ += std::fabs(dyaw);
      updateNear(now);
      updateEvalSample(now);

      const double extra_rad = eval_extra_deg_ * kPi / 180.0;
      if (eval_accum_rad_ >= extra_rad - kTurnTolRad)
      {
        publishZero();
        if (!eval_have_best_)
        {
          ROS_WARN("[SearchForTarget:%s] target lost during %.1f deg "
                   "evaluation; resume continuous scan",
                   name().c_str(), eval_extra_deg_);
          turn_last_yaw_ = world_->odom().yaw;
          phase_ = Phase::kScan;
          return BT::NodeStatus::RUNNING;
        }
        if (eval_best_class_ == 2 && !world_->blackCoreCheckDone() &&
            !nonCoreTargetPresent())
        {
          beginBlackCoreCheck(now);
          return BT::NodeStatus::RUNNING;
        }
        face_target_yaw_ = eval_best_target_yaw_;
        face_start_ = now;
        last_log_ = now;
        phase_ = Phase::kFaceTarget;
        ROS_INFO("[SearchForTarget:%s] evaluation scan done: +%.1f deg, "
                 "best class=%d conf=%.2f err_u=%+.3f neighbors=%d score=%.3f "
                 "-> target yaw %.1f deg (chassis %.1f deg)",
                 name().c_str(), eval_accum_rad_ * 180.0 / kPi,
                 eval_best_class_, eval_best_conf_, eval_best_err_u_,
                 eval_best_neighbors_, eval_best_score_,
                 face_target_yaw_ * 180.0 / kPi,
                 world_->chassisYaw() * 180.0 / kPi);
        return BT::NodeStatus::RUNNING;
      }

      const double eval_timeout =
          (turn_wz_ > 0.05)
              ? (extra_rad / turn_wz_ * 1.5 + 1.0)
              : turn_timeout_;
      if (secondsSince(eval_start_) >= eval_timeout)
      {
        publishZero();
        return finishFailure("evaluation scan timeout", false);
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] evaluation scan +%.1f / %.1f deg, "
                 "have_best=%d best_conf=%.2f", name().c_str(),
                 eval_accum_rad_ * 180.0 / kPi, eval_extra_deg_,
                 eval_have_best_ ? 1 : 0, eval_best_conf_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kFaceTarget:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale while facing target", false);
      }
      const double yaw = world_->chassisYaw();
      const double err = wrapPi(face_target_yaw_ - yaw);
      const double tol = face_tol_deg_ * kPi / 180.0;
      if (std::fabs(err) <= tol)
      {
        publishZero();
        ROS_INFO("[SearchForTarget:%s] facing target done: yaw %.1f deg "
                 "(target %.1f deg, err %+.1f deg) in %.2f s",
                 name().c_str(), yaw * 180.0 / kPi,
                 face_target_yaw_ * 180.0 / kPi, err * 180.0 / kPi,
                 secondsSince(face_start_));
        return finishSuccess("camera");
      }
      if (secondsSince(face_start_) >= turn_timeout_)
      {
        publishZero();
        return finishFailure("face target timeout", false);
      }
      double wz = std::clamp(2.0 * err, -turn_wz_, turn_wz_);
      if (std::fabs(wz) < 0.12)
      {
        wz = std::copysign(0.12, err);
      }
      publish(0.0, 0.0, wz);
      if (secondsSince(last_log_) >= 0.2)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] facing target yaw %.1f -> %.1f deg, "
                 "err %+.1f deg, cmd wz=%.3f", name().c_str(),
                 yaw * 180.0 / kPi, face_target_yaw_ * 180.0 / kPi,
                 err * 180.0 / kPi, wz);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kLockTurn:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale during lock turn", false);
      }
      const double yaw = world_->odom().yaw;
      lock_turn_accum_rad_ += wrapPi(yaw - lock_turn_last_yaw_);
      lock_turn_last_yaw_ = yaw;
      const double progress = std::fabs(lock_turn_accum_rad_);
      if (progress >= current_step_rad_ - kTurnTolRad)
      {
        publishZero();
        ROS_INFO("[SearchForTarget:%s] lock extra turn done: %.1f deg in "
                 "%.2f s", name().c_str(), progress * 180.0 / kPi,
                 secondsSince(lock_turn_start_));
        return finishSuccess("camera");
      }
      if (secondsSince(lock_turn_start_) >= turn_timeout_)
      {
        publishZero();
        return finishFailure("lock extra turn timeout", false);
      }
      publish(0.0, 0.0, lock_turn_dir_ * turn_wz_);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] extra turning %.1f / %.1f deg, "
                 "cmd_wz=%.3f", name().c_str(),
                 progress * 180.0 / kPi,
                 current_step_rad_ * 180.0 / kPi,
                 lock_turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kCoreCheckTurn:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        return finishFailure("odometry stale during black core 180 check",
                             false);
      }
      const double yaw = world_->odom().yaw;
      core_check_accum_rad_ += wrapPi(yaw - core_check_last_yaw_);
      core_check_last_yaw_ = yaw;
      const double progress = std::fabs(core_check_accum_rad_);
      if (nonCoreTargetPresent())
      {
        const FineAlignInfo& feedback = world_->fineAlign();
        publishZero();
        faceFeedbackTarget(feedback, now);
        ROS_INFO("[SearchForTarget:%s] black core 180 check found other "
                 "class=%d after %.1f deg; go frame it",
                 name().c_str(), feedback.target_class_id,
                 progress * 180.0 / kPi);
        return BT::NodeStatus::RUNNING;
      }
      if (progress >= kPi - kTurnTolRad)
      {
        publishZero();
        phase_ = Phase::kCoreCheckSettle;
        phase_start_ = now;
        ROS_INFO("[SearchForTarget:%s] black core 180 check reached %.1f deg; "
                 "settle and check opposite view", name().c_str(),
                 progress * 180.0 / kPi);
        return BT::NodeStatus::RUNNING;
      }
      const double timeout =
          std::max(turn_timeout_,
                   (kPi / std::max(turn_wz_, 0.05)) * 1.5 + 1.0);
      if (secondsSince(core_check_start_) >= timeout)
      {
        publishZero();
        world_->setBlackCoreCheckDone(true);
        startScan(now);
        ROS_WARN("[SearchForTarget:%s] black core 180 check timeout; "
                 "flag=1, allow black core", name().c_str());
        return BT::NodeStatus::RUNNING;
      }
      publish(0.0, 0.0, turn_dir_ * turn_wz_);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] black core 180 check turning %.1f / "
                 "180 deg, cmd_wz=%.3f", name().c_str(),
                 progress * 180.0 / kPi, turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kCoreCheckSettle:
      publishZero();
      if (nonCoreTargetPresent())
      {
        const FineAlignInfo& feedback = world_->fineAlign();
        faceFeedbackTarget(feedback, now);
        ROS_INFO("[SearchForTarget:%s] black core 180 check settled: found "
                 "other class=%d; go frame it",
                 name().c_str(), feedback.target_class_id);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(phase_start_) >=
          std::max(0.2, near_confirm_dwell_))
      {
        world_->setBlackCoreCheckDone(true);
        startScan(now);
        ROS_WARN("[SearchForTarget:%s] black core 180 check finished: no "
                 "other frameable target; flag=1, allow black core",
                 name().c_str());
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void SearchForTarget::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[SearchForTarget:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void SearchForTarget::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void SearchForTarget::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

void SearchForTarget::startScan(
    const std::chrono::steady_clock::time_point& now)
{
  publishZero();
  phase_ = Phase::kScan;
  phase_start_ = now;
  turn_last_yaw_ = world_->odom().yaw;
  turn_accum_rad_ = 0.0;
  swept_rad_ = 0.0;
  turn_count_ = 0;
  ROS_INFO("[SearchForTarget:%s] continuous scan: %.2f rad/s dir=%d "
           "timeout=%.1f s", name().c_str(), turn_wz_, turn_dir_,
           scan_timeout_);
}

void SearchForTarget::beginEvalScan(
    const std::chrono::steady_clock::time_point& now)
{
  eval_accum_rad_ = 0.0;
  eval_last_yaw_ = world_->odom().yaw;
  eval_have_best_ = false;
  eval_best_score_ = -1e9;
  eval_best_conf_ = 0.0;
  eval_best_class_ = -1;
  eval_best_neighbors_ = -1;
  eval_best_target_yaw_ = 0.0;
  eval_best_err_u_ = 0.0;
  eval_start_ = now;
  phase_ = Phase::kEvalScan;
  updateEvalSample(now);
  ROS_INFO("[SearchForTarget:%s] target confirmed after %.1f deg scan; "
           "continue +%.1f deg for evaluation (best=%d conf=%.2f)",
           name().c_str(), swept_rad_ * 180.0 / kPi, eval_extra_deg_,
           eval_have_best_ ? 1 : 0, eval_best_conf_);
}

void SearchForTarget::updateEvalSample(
    const std::chrono::steady_clock::time_point& now)
{
  (void)now;
  if (!nearTargetPresent() || !world_->fineAlignFresh(near_feedback_timeout_))
  {
    return;
  }
  const FineAlignInfo& feedback = world_->fineAlign();
  if (!feedback.valid || !std::isfinite(feedback.confidence) ||
      !std::isfinite(feedback.err_u))
  {
    return;
  }
  if (required_class_ >= 0 && feedback.target_class_id != required_class_)
  {
    return;
  }

  // 用 near_align/FineAlign 的反馈评分：置信度为主，略微偏好目标靠近中心；
  // 同时用 SelectTarget/findBestTarget 判断聚团，邻居越多扣分越重。
  const int neighbors = clusterNeighborsForFeedback(feedback);
  const double cluster_penalty =
      (neighbors > 0) ? 5.0 * static_cast<double>(neighbors) : 0.0;
  const double score =
      static_cast<double>(feedback.confidence) -
      0.25 * std::fabs(static_cast<double>(feedback.err_u)) - cluster_penalty;
  if (eval_have_best_ && score <= eval_best_score_ + 1e-9)
  {
    return;
  }

  eval_have_best_ = true;
  eval_best_score_ = score;
  eval_best_conf_ = feedback.confidence;
  eval_best_class_ = feedback.target_class_id;
  eval_best_neighbors_ = neighbors;
  eval_best_err_u_ = feedback.err_u;
  const double half_fov = 0.5 * eval_hfov_deg_ * kPi / 180.0;
  const double alpha =
      std::atan(2.0 * static_cast<double>(feedback.err_u) * std::tan(half_fov));
  eval_best_target_yaw_ = wrapPi(world_->chassisYaw() - alpha);
  have_lock_info_ = true;
  locked_class_ = feedback.target_class_id;
  locked_conf_ = feedback.confidence;
  ROS_INFO("[SearchForTarget:%s] eval sample: class=%d conf=%.2f "
           "err_u=%+.3f neighbors=%d(%s) score=%.3f -> target yaw %.1f deg "
           "(chassis %.1f deg)",
           name().c_str(), feedback.target_class_id, feedback.confidence,
           feedback.err_u, neighbors,
           (neighbors < 0 ? "unknown" : (neighbors == 0 ? "isolated" : "clustered")),
           score, eval_best_target_yaw_ * 180.0 / kPi,
           world_->chassisYaw() * 180.0 / kPi);
}

int SearchForTarget::clusterNeighborsForFeedback(
    const FineAlignInfo& feedback) const
{
  if (!world_->odomFresh(odom_timeout_) || !world_->blocksFresh(blocks_timeout_) ||
      !world_->blocks())
  {
    return -1;
  }
  TargetFilter filter = filter_;
  filter.min_conf = std::min(filter_.min_conf, near_min_conf_);
  filter.corridor_deg = 180.0;
  TargetCandidate best;
  std::string reason;
  std::vector<TargetCandidate> candidates;
  if (!findBestTarget(*world_, filter, odom_timeout_, blocks_timeout_,
                      best, reason, nullptr, &candidates) ||
      candidates.empty())
  {
    return -1;
  }

  const double half_fov = 0.5 * eval_hfov_deg_ * kPi / 180.0;
  const double alpha =
      std::atan(2.0 * static_cast<double>(feedback.err_u) * std::tan(half_fov));
  const double expected_bearing = -alpha;
  int neighbors = best.neighbors;
  double best_diff = 0.25;
  bool matched = false;
  for (const auto& candidate : candidates)
  {
    if (required_class_ >= 0 && candidate.class_id != required_class_)
    {
      continue;
    }
    const double diff =
        std::fabs(wrapPi(candidate.bearing_rad - expected_bearing));
    if (diff <= best_diff)
    {
      best_diff = diff;
      neighbors = candidate.neighbors;
      matched = true;
    }
  }
  if (!matched)
  {
    neighbors = best.neighbors;
  }
  return neighbors;
}

double SearchForTarget::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

bool SearchForTarget::nearTargetPresent() const
{
  if (nearSuppressed() || skipSuppressed())
  {
    return false;
  }
  if (!world_->fineAlignFresh(near_feedback_timeout_))
  {
    return false;
  }
  const FineAlignInfo& feedback = world_->fineAlign();
  return feedback.valid && feedback.target_class_id >= 0 &&
         feedback.target_class_id < 31 &&
         ((filter_.class_mask >> feedback.target_class_id) & 1) != 0 &&
         std::isfinite(feedback.confidence) &&
         feedback.confidence >= near_min_conf_ &&
         (required_class_ < 0 || feedback.target_class_id == required_class_);
}

bool SearchForTarget::nearSuppressed() const
{
  if (world_->rulesEnabled() || !zone_valid_ || !world_->odomFresh(odom_timeout_))
  {
    return false;
  }
  const OdomInfo& odom = world_->odom();
  const double margin = near_zone_suppress_margin_;
  const bool near_zone =
      odom.x >= zone_x_min_ - margin && odom.x <= zone_x_max_ + margin &&
      odom.y >= zone_y_min_ - margin && odom.y <= zone_y_max_ + margin;
  if (!near_zone)
  {
    return false;
  }
  // 只有车头朝向本方安全区时才抑制：流程三交接后车头对着安全区，
  // 抑制可避免重新取走交接区物块；原地扫描转过一定角度后放行，
  // 否则流程三结束后流程二会一直看不到视野里的其他物块。
  const double cx = 0.5 * (zone_x_min_ + zone_x_max_);
  const double cy = 0.5 * (zone_y_min_ + zone_y_max_);
  const double to_zone = std::atan2(cy - odom.y, cx - odom.x);
  const double err = wrapPi(to_zone - world_->chassisYaw());
  return std::fabs(err) <= kSuppressZoneHalfAngleRad;
}

bool SearchForTarget::skipSuppressed() const
{
  if (!world_->skipTargetActive() || !world_->odomFresh(odom_timeout_))
  {
    return false;
  }
  const OdomInfo& odom = world_->odom();
  const double dx = world_->skipTargetX() - odom.x;
  const double dy = world_->skipTargetY() - odom.y;
  const double dist = std::hypot(dx, dy);
  if (dist > kSkipMaxDistance)
  {
    return false;
  }
  const double bearing = std::atan2(dy, dx);
  const double err = wrapPi(bearing - world_->chassisYaw());
  return std::fabs(err) <= kSkipHalfAngleRad;
}

void SearchForTarget::updateNear(
    const std::chrono::steady_clock::time_point& now)
{
  if (nearSuppressed())
  {
    near_valid_ = false;
    if (!near_suppress_logged_)
    {
      near_suppress_logged_ = true;
      ROS_INFO("[SearchForTarget:%s] camera target suppressed: robot is within "
               "%.2f m of the own safe zone and facing it", name().c_str(),
               near_zone_suppress_margin_);
    }
    return;
  }
  near_suppress_logged_ = false;

  if (!nearTargetPresent())
  {
    near_valid_ = false;
    return;
  }
  if (!near_valid_)
  {
    near_valid_ = true;
    near_since_ = now;
  }
}

bool SearchForTarget::nearConfirmed(
    const std::chrono::steady_clock::time_point& now) const
{
  if (!near_valid_)
  {
    return false;
  }
  return std::chrono::duration<double>(now - near_since_).count() >=
         near_confirm_dwell_;
}

void SearchForTarget::beginBlackCoreCheck(
    const std::chrono::steady_clock::time_point& now)
{
  publishZero();
  core_check_accum_rad_ = 0.0;
  core_check_last_yaw_ =
      world_->odomFresh(odom_timeout_) ? world_->odom().yaw : 0.0;
  core_check_start_ = phase_start_ = now;
  phase_ = Phase::kCoreCheckTurn;
  ROS_INFO("[SearchForTarget:%s] only black core selected; first rotate 180 "
           "deg to look for other frameable targets (flag=0)",
           name().c_str());
}

bool SearchForTarget::feedbackIsBlackCore() const
{
  if (!nearTargetPresent())
  {
    return false;
  }
  return world_->fineAlign().target_class_id == 2;
}

bool SearchForTarget::nonCoreTargetPresent() const
{
  if (nearSuppressed() || skipSuppressed())
  {
    return false;
  }
  if (!world_->fineAlignFresh(near_feedback_timeout_))
  {
    return false;
  }
  const FineAlignInfo& feedback = world_->fineAlign();
  if (!feedback.valid || feedback.target_class_id < 0 ||
      feedback.target_class_id >= 31 || feedback.target_class_id == 2 ||
      ((filter_.class_mask >> feedback.target_class_id) & 1) == 0 ||
      !std::isfinite(feedback.confidence) ||
      feedback.confidence < near_min_conf_ ||
      (required_class_ >= 0 && feedback.target_class_id != required_class_))
  {
    return false;
  }
  return true;
}

void SearchForTarget::faceFeedbackTarget(
    const FineAlignInfo& feedback,
    const std::chrono::steady_clock::time_point& now)
{
  const double half_fov = 0.5 * eval_hfov_deg_ * kPi / 180.0;
  const double alpha =
      std::atan(2.0 * static_cast<double>(feedback.err_u) * std::tan(half_fov));
  face_target_yaw_ = wrapPi(world_->chassisYaw() - alpha);
  face_start_ = now;
  last_log_ = now;
  have_lock_info_ = true;
  locked_class_ = feedback.target_class_id;
  locked_conf_ = feedback.confidence;
  phase_ = Phase::kFaceTarget;
}

BT::NodeStatus SearchForTarget::onTargetConfirmed(
    const std::chrono::steady_clock::time_point& now)
{
  const FineAlignInfo& feedback = world_->fineAlign();
  if (!have_lock_info_)
  {
    locked_class_ = feedback.target_class_id;
    locked_conf_ = feedback.confidence;
    have_lock_info_ = true;
  }
  if (lock_extra_turn_deg_ <= 0.0 || !world_->odomFresh(odom_timeout_))
  {
    return finishSuccess("camera");
  }

  const double err_u = feedback.err_u;
  lock_turn_dir_ = (std::fabs(err_u) > 0.02)
                       ? (err_u > 0.0 ? -1 : 1)
                       : turn_dir_;
  current_step_rad_ = lock_extra_turn_deg_ * kPi / 180.0;
  lock_turn_accum_rad_ = 0.0;
  lock_turn_last_yaw_ = world_->odom().yaw;
  lock_turn_start_ = now;
  phase_ = Phase::kLockTurn;
  publishZero();
  ROS_INFO("[SearchForTarget:%s] target found: extra turn %.1f deg dir=%d "
           "before fine align (class=%d err_u=%+.3f)",
           name().c_str(), lock_extra_turn_deg_, lock_turn_dir_,
           feedback.target_class_id, err_u);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SearchForTarget::finishSuccess(const std::string& source)
{
  publishZero();
  phase_ = Phase::kDone;

  if (!setOutput("hard_fail", false) ||
      !setOutput("target_source", source))
  {
    ROS_ERROR("[SearchForTarget:%s] failed to write source outputs",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  const FineAlignInfo& feedback = world_->fineAlign();
  const int target_class =
      have_lock_info_ ? locked_class_ : feedback.target_class_id;
  const double target_conf =
      have_lock_info_ ? locked_conf_ : feedback.confidence;
  // 统一图像伺服没有地图目标锚点；保留输出端口兼容既有日志接口。
  if (!setOutput("target_x", 0.0) || !setOutput("target_y", 0.0) ||
      !setOutput("target_class", target_class) ||
      !setOutput("target_range", 0.0) ||
      !setOutput("target_bearing_deg", 0.0) ||
      !setOutput("target_conf", target_conf))
  {
    return BT::NodeStatus::FAILURE;
  }
  ROS_INFO("[SearchForTarget:%s] camera target locked: class=%d conf=%.2f; "
           "continuous visual servo", name().c_str(), target_class,
           target_conf);
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SearchForTarget::finishFailure(const std::string& reason,
                                              bool hard_fail)
{
  publishZero();
  phase_ = Phase::kDone;
  setOutput("hard_fail", hard_fail);
  if (hard_fail)
  {
    ROS_ERROR("[SearchForTarget:%s] hard failure: %s", name().c_str(),
              reason.c_str());
  }
  else
  {
    ROS_WARN("[SearchForTarget:%s] failure: %s", name().c_str(),
             reason.c_str());
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
