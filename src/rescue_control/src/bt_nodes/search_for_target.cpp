#include <rescue_control/bt_nodes/search_for_target.h>

#include <geometry_msgs/Twist.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTurnTolRad = 2.0 * kPi / 180.0;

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
                                 ros::Publisher* cmd_vel_pub,
                                 const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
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
                                       "near or far: which camera supplied the target"),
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
      !need("near_confirm_dwell", near_confirm_dwell_))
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
      !std::isfinite(settle_) || !std::isfinite(detect_window_) ||
      !std::isfinite(turn_step_deg_) || !std::isfinite(turn_wz_) ||
      !std::isfinite(turn_timeout_) || !std::isfinite(scan_timeout_) ||
      !std::isfinite(wait_timeout_) ||
      !std::isfinite(near_feedback_timeout_) ||
      !std::isfinite(near_min_conf_) ||
      !std::isfinite(near_confirm_dwell_))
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

  nominal_step_rad_ = turn_step_deg_ * kPi / 180.0;

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  precheck_start_ = now;
  phase_ = Phase::kPreCheck;
  move_x0_ = 0.0;
  move_y0_ = 0.0;
  current_step_rad_ = 0.0;
  turn_accum_rad_ = 0.0;
  turn_last_yaw_ = 0.0;
  swept_rad_ = 0.0;
  turn_count_ = 0;
  hits_ = 0;
  last_blocks_seq_ = 0;
  best_ = TargetCandidate();
  have_best_ = false;
  near_valid_ = false;
  near_since_ = {};
  near_suppress_logged_ = false;

  publishZero();
  setOutput("target_source", std::string(""));

  ROS_INFO("[SearchForTarget:%s] params: retreat=%.3f m at %.3f m/s "
           "settle=%.2f s; observe %.2f s hits>=%d; turn step=%.1f deg at "
           "%.2f rad/s dir=%d timeout=%.1f s; scan_timeout=%.1f s; "
           "near(feedback_timeout=%.2f s conf>=%.2f dwell=%.2f s); "
           "filter(class=0x%02x conf>=%.2f range=[%.2f, %.2f] m "
           "corridor=%.1f deg); zone(valid=%d rect=[%.2f, %.2f]x[%.2f, "
           "%.2f] near_margin=%.2f)", name().c_str(), retreat_distance_,
           retreat_speed_, settle_, detect_window_, detect_hits_,
           turn_step_deg_, turn_wz_, turn_dir_, turn_timeout_, scan_timeout_,
           near_feedback_timeout_, near_min_conf_, near_confirm_dwell_,
           filter_.class_mask, filter_.min_conf, filter_.range_min,
           filter_.range_max, filter_.corridor_deg, zone_valid_ ? 1 : 0,
           zone_x_min_, zone_x_max_, zone_y_min_, zone_y_max_,
           near_zone_suppress_margin_);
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
        return finishSuccess("near");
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
        ROS_INFO("[SearchForTarget:%s] pre-check near camera (valid=%d)",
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
          phase_ = Phase::kRetreat;
          ROS_INFO("[SearchForTarget:%s] retreat %.3f m at %.3f m/s",
                   name().c_str(), retreat_distance_, retreat_speed_);
        }
        else
        {
          startObserve();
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
      publish(-retreat_speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] retreating %.3f / %.3f m",
                 name().c_str(), moved, retreat_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRetreatSettle:
      publishZero();
      updateNear(now);
      if (nearConfirmed(now))
      {
        return finishSuccess("near");
      }
      if (secondsSince(phase_start_) >= settle_)
      {
        startObserve();
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kObserve:
    {
      publishZero();
      updateNear(now);
      if (nearConfirmed(now))
      {
        return finishSuccess("near");
      }
      if (!world_->odomFresh(odom_timeout_))
      {
        return finishFailure("odometry stale while observing", false);
      }

      const uint64_t seq = world_->blocksSeq();
      if (seq != last_blocks_seq_)
      {
        last_blocks_seq_ = seq;
        if (world_->blocksFresh(blocks_timeout_))
        {
          TargetCandidate candidate;
          std::string reason;
          if (findBestTarget(*world_, filter_, odom_timeout_, blocks_timeout_,
                             candidate, reason))
          {
            ++hits_;
            best_ = candidate;
            have_best_ = true;
          }
        }
      }

      if (secondsSince(observe_start_) < detect_window_)
      {
        if (secondsSince(last_log_) >= 1.0)
        {
          last_log_ = now;
          ROS_INFO("[SearchForTarget:%s] observing: %d/%d hits, swept %.1f deg",
                   name().c_str(), hits_, detect_hits_,
                   swept_rad_ * 180.0 / kPi);
        }
        return BT::NodeStatus::RUNNING;
      }

      if (hits_ >= detect_hits_ && have_best_)
      {
        return finishSuccess("far");
      }

      ROS_INFO("[SearchForTarget:%s] no target at %.1f deg: %d/%d hits in "
               "%.2f s", name().c_str(), swept_rad_ * 180.0 / kPi, hits_,
               detect_hits_, detect_window_);

      if (swept_rad_ >= 2.0 * kPi - kTurnTolRad)
      {
        return finishFailure("full 360 deg scan without a target", true);
      }

      const double remaining = remainingTurnRad();
      if (remaining <= kTurnTolRad)
      {
        return finishFailure("full 360 deg scan without a target", true);
      }
      current_step_rad_ = std::min(nominal_step_rad_, remaining);
      turn_count_++;
      turn_accum_rad_ = 0.0;
      turn_last_yaw_ = world_->odom().yaw;
      turn_start_ = now;
      phase_ = Phase::kTurn;
      ROS_INFO("[SearchForTarget:%s] rotate step #%d: %.1f deg "
               "(swept %.1f/360 deg)", name().c_str(), turn_count_,
               current_step_rad_ * 180.0 / kPi, swept_rad_ * 180.0 / kPi);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kTurn:
    {
      updateNear(now);
      if (nearConfirmed(now))
      {
        publishZero();
        return finishSuccess("near");
      }
      if (!world_->odomFresh(odom_timeout_))
      {
        return finishFailure("odometry stale during scan turn", false);
      }

      const double yaw = world_->odom().yaw;
      turn_accum_rad_ += wrapPi(yaw - turn_last_yaw_);
      turn_last_yaw_ = yaw;

      const double progress = std::fabs(turn_accum_rad_);
      if (progress >= current_step_rad_ - kTurnTolRad)
      {
        publishZero();
        swept_rad_ += progress;
        phase_ = Phase::kTurnSettle;
        phase_start_ = now;
        ROS_INFO("[SearchForTarget:%s] turn done: %.1f deg in %.2f s, "
                 "swept %.1f/360 deg", name().c_str(), progress * 180.0 / kPi,
                 secondsSince(turn_start_), swept_rad_ * 180.0 / kPi);
        return BT::NodeStatus::RUNNING;
      }

      if (secondsSince(turn_start_) >= turn_timeout_)
      {
        return finishFailure("scan turn timeout", false);
      }

      publish(0.0, 0.0, turn_dir_ * turn_wz_);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[SearchForTarget:%s] turning %.1f / %.1f deg, cmd wz=%.3f",
                 name().c_str(), progress * 180.0 / kPi,
                 current_step_rad_ * 180.0 / kPi, turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kTurnSettle:
      publishZero();
      updateNear(now);
      if (nearConfirmed(now))
      {
        return finishSuccess("near");
      }
      if (secondsSince(phase_start_) >= settle_)
      {
        startObserve();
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
  cmd_vel_pub_->publish(msg);
}

void SearchForTarget::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

void SearchForTarget::startObserve()
{
  publishZero();
  hits_ = 0;
  have_best_ = false;
  best_ = TargetCandidate();
  last_blocks_seq_ = world_->blocksSeq();
  observe_start_ = std::chrono::steady_clock::now();
  phase_ = Phase::kObserve;
  ROS_INFO("[SearchForTarget:%s] observe %.2f s (need >=%d hits), "
           "swept %.1f/360 deg", name().c_str(), detect_window_, detect_hits_,
           swept_rad_ * 180.0 / kPi);
}

double SearchForTarget::remainingTurnRad() const
{
  return std::max(0.0, 2.0 * kPi - swept_rad_);
}

double SearchForTarget::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

bool SearchForTarget::nearTargetPresent() const
{
  if (nearSuppressed())
  {
    return false;
  }
  if (!world_->fineAlignFresh(near_feedback_timeout_))
  {
    return false;
  }
  const FineAlignInfo& feedback = world_->fineAlign();
  return feedback.valid && feedback.confidence >= near_min_conf_ &&
         (required_class_ < 0 || feedback.target_class_id == required_class_);
}

bool SearchForTarget::nearSuppressed() const
{
  if (!zone_valid_ || !world_->odomFresh(odom_timeout_))
  {
    return false;
  }
  const OdomInfo& odom = world_->odom();
  const double margin = near_zone_suppress_margin_;
  return odom.x >= zone_x_min_ - margin && odom.x <= zone_x_max_ + margin &&
         odom.y >= zone_y_min_ - margin && odom.y <= zone_y_max_ + margin;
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
      ROS_INFO("[SearchForTarget:%s] near target suppressed: robot is within "
               "%.2f m of the own safe zone", name().c_str(),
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

  if (source == "near")
  {
    const FineAlignInfo& feedback = world_->fineAlign();
    if (!setOutput("target_x", 0.0) ||
        !setOutput("target_y", 0.0) ||
        !setOutput("target_class", 0) ||
        !setOutput("target_range", 0.0) ||
        !setOutput("target_bearing_deg", 0.0) ||
        !setOutput("target_conf", feedback.confidence))
    {
      ROS_ERROR("[SearchForTarget:%s] failed to write near outputs",
                name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    ROS_INFO("[SearchForTarget:%s] near target detected: state=%s conf=%.2f "
             "err=(%+.3f, %+.3f); handing over to FineAlign",
             name().c_str(), feedback.state.c_str(), feedback.confidence,
             feedback.err_u, feedback.err_v);
    return BT::NodeStatus::SUCCESS;
  }

  if (!setOutput("target_x", best_.map_x) ||
      !setOutput("target_y", best_.map_y) ||
      !setOutput("target_class", best_.class_id) ||
      !setOutput("target_range", best_.range) ||
      !setOutput("target_bearing_deg", best_.bearing_rad * 180.0 / kPi) ||
      !setOutput("target_conf", best_.confidence))
  {
    ROS_ERROR("[SearchForTarget:%s] failed to write target outputs",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  ROS_INFO("[SearchForTarget:%s] target found: class=%d range=%.2f m "
           "bearing=%.1f deg conf=%.2f -> map=(%.2f, %.2f), swept %.1f deg",
           name().c_str(), best_.class_id, best_.range,
           best_.bearing_rad * 180.0 / kPi, best_.confidence, best_.map_x,
           best_.map_y, swept_rad_ * 180.0 / kPi);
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
