#include <rescue_control/bt_nodes/back_off.h>

#include <geometry_msgs/Twist.h>

#include <algorithm>
#include <cmath>
#include <limits>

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

BackOffToView::BackOffToView(const std::string& name,
                             const BT::NodeConfig& config,
                             MotionPlanner* motion_planner,
                             const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList BackOffToView::providedPorts()
{
  return { BT::InputPort<int>("class_mask", 1,
                              "target class bitmask, bit class_id"),
           BT::InputPort<double>("speed", 0.15, "reverse speed, m/s"),
           BT::InputPort<double>("max_distance", 1.0,
                                 "max reverse distance, meters"),
           BT::InputPort<double>("range_min", 0.7,
                                 "view range lower bound, meters"),
           BT::InputPort<double>("range_max", 1.2,
                                 "view range upper bound, meters"),
           BT::InputPort<double>("lateral_max", 0.6,
                                 "max |left| for a view candidate, meters"),
           BT::InputPort<double>("stable_time", 0.3,
                                 "required continuous view time, seconds"),
           BT::InputPort<double>("segment_distance", 0.10,
                                 "reverse distance per segment, meters"),
           BT::InputPort<double>("segment_settle", 0.30,
                                 "settle time at each segment end, seconds"),
           BT::InputPort<double>("view_window", 0.60,
                                 "stationary observation window per segment, seconds"),
           BT::InputPort<int>("min_view_hits", 2,
                              "min distinct detection hits inside the window"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("blocks_timeout", 0.4,
                                 "max accepted detection age, seconds"),
           BT::InputPort<double>("unwind_yaw_deg", 999.0,
                                 "absolute yaw at flow1 spin start, deg (999 = none)"),
           BT::InputPort<double>("unwind_wz", 0.5,
                                 "unwind angular speed, rad/s"),
           BT::InputPort<double>("unwind_tol_deg", 1.0,
                                 "unwind angle tolerance, degrees") };
}

BT::NodeStatus BackOffToView::onStart()
{
  double unwind_tol_deg = 1.0;
  if (!getInput("class_mask", class_mask_) ||
      !getInput("speed", speed_) ||
      !getInput("max_distance", max_distance_) ||
      !getInput("range_min", range_min_) ||
      !getInput("range_max", range_max_) ||
      !getInput("lateral_max", lateral_max_) ||
      !getInput("stable_time", stable_time_) ||
      !getInput("segment_distance", segment_distance_) ||
      !getInput("segment_settle", segment_settle_) ||
      !getInput("view_window", view_window_) ||
      !getInput("min_view_hits", min_view_hits_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("blocks_timeout", blocks_timeout_) ||
      !getInput("unwind_yaw_deg", unwind_yaw_deg_) ||
      !getInput("unwind_wz", unwind_wz_) ||
      !getInput("unwind_tol_deg", unwind_tol_deg))
  {
    ROS_ERROR("[BackOffToView:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(speed_) || !std::isfinite(max_distance_) ||
      !std::isfinite(range_min_) || !std::isfinite(range_max_) ||
      !std::isfinite(lateral_max_) || !std::isfinite(stable_time_) ||
      !std::isfinite(segment_distance_) || !std::isfinite(segment_settle_) ||
      !std::isfinite(view_window_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(blocks_timeout_) ||
      !std::isfinite(unwind_yaw_deg_) || !std::isfinite(unwind_wz_) ||
      !std::isfinite(unwind_tol_deg))
  {
    ROS_ERROR("[BackOffToView:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (class_mask_ < 0)
  {
    ROS_WARN("[BackOffToView:%s] invalid class_mask %d, using 1",
             name().c_str(), class_mask_);
    class_mask_ = 1;
  }
  if (speed_ <= 0.0)
  {
    ROS_ERROR("[BackOffToView:%s] speed %.3f m/s <= 0", name().c_str(), speed_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (max_distance_ <= 0.0)
  {
    ROS_ERROR("[BackOffToView:%s] max_distance %.2f m <= 0",
              name().c_str(), max_distance_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (range_min_ <= 0.0 || range_max_ <= range_min_)
  {
    ROS_WARN("[BackOffToView:%s] invalid range [%.2f, %.2f], using [0.7, 1.2]",
             name().c_str(), range_min_, range_max_);
    range_min_ = 0.7;
    range_max_ = 1.2;
  }
  if (lateral_max_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid lateral_max %.2f, using 0.6",
             name().c_str(), lateral_max_);
    lateral_max_ = 0.6;
  }
  if (stable_time_ < 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid stable_time %.2f, using 0.3",
             name().c_str(), stable_time_);
    stable_time_ = 0.3;
  }
  if (!std::isfinite(segment_distance_) || segment_distance_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid segment_distance %.3f, using 0.10",
             name().c_str(), segment_distance_);
    segment_distance_ = 0.10;
  }
  if (!std::isfinite(segment_settle_) || segment_settle_ < 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid segment_settle %.2f, using 0.30",
             name().c_str(), segment_settle_);
    segment_settle_ = 0.30;
  }
  if (!std::isfinite(view_window_) || view_window_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid view_window %.2f, using 0.60",
             name().c_str(), view_window_);
    view_window_ = 0.60;
  }
  if (min_view_hits_ < 1)
  {
    ROS_WARN("[BackOffToView:%s] invalid min_view_hits %d, using 1",
             name().c_str(), min_view_hits_);
    min_view_hits_ = 1;
  }
  if (odom_timeout_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid odom_timeout %.2f, using 0.5",
             name().c_str(), odom_timeout_);
    odom_timeout_ = 0.5;
  }
  if (blocks_timeout_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid blocks_timeout %.2f, using 0.4",
             name().c_str(), blocks_timeout_);
    blocks_timeout_ = 0.4;
  }
  has_unwind_ = std::fabs(unwind_yaw_deg_) <= 360.0;
  if (!has_unwind_)
  {
    ROS_INFO("[BackOffToView:%s] no unwind target (unwind_yaw_deg=%.1f)",
             name().c_str(), unwind_yaw_deg_);
  }
  if (unwind_wz_ <= 0.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid unwind_wz %.2f, using 0.5",
             name().c_str(), unwind_wz_);
    unwind_wz_ = 0.5;
  }
  if (unwind_tol_deg <= 0.0 || unwind_tol_deg > 45.0)
  {
    ROS_WARN("[BackOffToView:%s] invalid unwind_tol_deg %.1f, using 1.0",
             name().c_str(), unwind_tol_deg);
    unwind_tol_deg = 1.0;
  }
  unwind_tol_rad_ = unwind_tol_deg * M_PI / 180.0;

  // 兜底超时：倒车时间 + 每段停车观察时间，再留转向/启动余量。
  const int segments =
      std::max(1, static_cast<int>(std::ceil(max_distance_ / segment_distance_)));
  timeout_ = max_distance_ / std::max(speed_, 0.05) * 1.8 + 4.0 +
             segments * (segment_settle_ + view_window_ + 0.2);

  const auto now = std::chrono::steady_clock::now();
  wait_start_ = now;
  last_log_ = now;
  resetObservation();
  phase_ = Phase::kWaitingOdom;
  publishZero();

  ROS_INFO("[BackOffToView:%s] params: speed=%.3f m/s max_distance=%.2f m "
           "view=[%.2f, %.2f] m lateral<=%.2f stable=%.2f s "
           "segment=%.2f m settle=%.2f s window=%.2f s hits>=%d "
           "class_mask=0x%02x unwind_to_yaw=%.1f deg at %.2f rad/s "
           "timeout=%.1f s",
           name().c_str(), speed_, max_distance_, range_min_, range_max_,
           lateral_max_, stable_time_, segment_distance_, segment_settle_,
           view_window_, min_view_hits_, class_mask_, unwind_yaw_deg_,
           unwind_wz_, timeout_);

  if (world_->odomFresh(odom_timeout_))
  {
    beginRun(now);
  }
  else
  {
    ROS_WARN("[BackOffToView:%s] waiting for odometry (max age %.2f s)",
             name().c_str(), odom_timeout_);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus BackOffToView::onRunning()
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
      ROS_ERROR("[BackOffToView:%s] odometry not available after %.1f s, "
                "aborting", name().c_str(), waited);
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[BackOffToView:%s] still waiting for odometry (%.1f s)",
               name().c_str(), waited);
    }
    return BT::NodeStatus::RUNNING;
  }

  switch (phase_)
  {
    case Phase::kUnwind:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[BackOffToView:%s] odometry stale (> %.2f s), stopping",
                  name().c_str(), odom_timeout_);
        return BT::NodeStatus::FAILURE;
      }
      updateUnwind();
      if (unwind_done_)
      {
        publishZero();
        beginSegment(now);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        const double remaining_deg =
            (unwind_target_rad_ - wrapPi(world_->odom().yaw - start_yaw_)) *
            180.0 / M_PI;
        ROS_INFO("[BackOffToView:%s] unwinding in place: remaining %.1f deg, "
                 "cmd wz=%.3f", name().c_str(), remaining_deg, unwind_wz_cmd_);
      }
      publish(0.0, unwind_wz_cmd_);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kSegmentMove:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[BackOffToView:%s] odometry stale (> %.2f s), stopping",
                  name().c_str(), odom_timeout_);
        return BT::NodeStatus::FAILURE;
      }
      if (secondsSince(start_time_) >= timeout_)
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[BackOffToView:%s] timeout after %.1f s: backed %.2f / %.2f m",
                  name().c_str(), secondsSince(start_time_), traveled(),
                  max_distance_);
        return BT::NodeStatus::FAILURE;
      }

      const double seg_moved = segmentTraveled();
      if (seg_moved >= seg_length_)
      {
        publishZero();
        resetObservation();
        phase_ = Phase::kSegmentSettle;
        phase_start_ = now;
        ROS_INFO("[BackOffToView:%s] segment #%d done: backed %.2f / %.2f m; "
                 "settle %.2f s before observing", name().c_str(),
                 segment_index_, traveled(), max_distance_, segment_settle_);
        return BT::NodeStatus::RUNNING;
      }

      publish(-speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[BackOffToView:%s] segment #%d backing %.3f / %.3f m "
                 "(total %.2f / %.2f m), cmd vx=%.3f", name().c_str(),
                 segment_index_, seg_moved, seg_length_, traveled(),
                 max_distance_, -speed_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kSegmentSettle:
      publishZero();
      if (secondsSince(phase_start_) >= segment_settle_)
      {
        phase_ = Phase::kSegmentCheck;
        phase_start_ = now;
        ROS_INFO("[BackOffToView:%s] segment #%d observing for %.2f s "
                 "(backed %.2f / %.2f m)", name().c_str(), segment_index_,
                 view_window_, traveled(), max_distance_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kSegmentCheck:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[BackOffToView:%s] odometry stale (> %.2f s), stopping",
                  name().c_str(), odom_timeout_);
        return BT::NodeStatus::FAILURE;
      }
      if (secondsSince(start_time_) >= timeout_)
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_ERROR("[BackOffToView:%s] timeout after %.1f s: backed %.2f / %.2f m",
                  name().c_str(), secondsSince(start_time_), traveled(),
                  max_distance_);
        return BT::NodeStatus::FAILURE;
      }

      int count = 0;
      double nearest = 0.0;
      const bool visible = hasViewCandidate(count, nearest);

      if (visible && !last_visible_)
      {
        ++view_hits_;
        have_last_hit_ = true;
        last_hit_ = now;
        ROS_INFO("[BackOffToView:%s] segment #%d view hit %d/%d: count=%d "
                 "nearest=%.2f m at %.2f m backed", name().c_str(),
                 segment_index_, view_hits_, min_view_hits_, count, nearest,
                 traveled());
      }
      if (visible && !visible_since_valid_)
      {
        visible_since_ = now;
        visible_since_valid_ = true;
      }
      if (!visible)
      {
        visible_since_valid_ = false;
      }
      last_visible_ = visible;

      if (visible && secondsSince(visible_since_) >= stable_time_)
      {
        publishZero();
        phase_ = Phase::kDone;
        ROS_INFO("[BackOffToView:%s] view ready: count=%d nearest=%.2f m "
                 "stable %.2f s, backed %.2f m", name().c_str(), count, nearest,
                 secondsSince(visible_since_), traveled());
        return BT::NodeStatus::SUCCESS;
      }

      if (secondsSince(phase_start_) >= view_window_)
      {
        const bool recent_hit =
            have_last_hit_ && secondsSince(last_hit_) <= blocks_timeout_;
        if (view_hits_ >= min_view_hits_ && recent_hit)
        {
          publishZero();
          phase_ = Phase::kDone;
          ROS_INFO("[BackOffToView:%s] view accepted: %d hits in %.2f s, "
                   "count=%d nearest=%.2f m, backed %.2f m", name().c_str(),
                   view_hits_, secondsSince(phase_start_), count, nearest,
                   traveled());
          return BT::NodeStatus::SUCCESS;
        }
        if (final_segment_ || traveled() >= max_distance_ - 1e-3)
        {
          publishZero();
          phase_ = Phase::kDone;
          if (visible || recent_hit)
          {
            ROS_INFO("[BackOffToView:%s] view accepted at max reverse distance "
                     "%.2f m: count=%d nearest=%.2f m (hits=%d)",
                     name().c_str(), traveled(), count, nearest, view_hits_);
            return BT::NodeStatus::SUCCESS;
          }
          ROS_WARN("[BackOffToView:%s] reached max reverse distance %.2f m "
                   "without a view (segments=%d hits=%d)", name().c_str(),
                   traveled(), segment_index_, view_hits_);
          return BT::NodeStatus::FAILURE;
        }
        ROS_INFO("[BackOffToView:%s] segment #%d no view (hits=%d); next segment",
                 name().c_str(), segment_index_, view_hits_);
        beginSegment(now);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;

    case Phase::kWaitingOdom:
      break;
  }

  return BT::NodeStatus::RUNNING;
}

void BackOffToView::onHalted()
{
  publishZero();
  if (phase_ == Phase::kUnwind || phase_ == Phase::kSegmentMove ||
      phase_ == Phase::kSegmentSettle || phase_ == Phase::kSegmentCheck)
  {
    ROS_WARN("[BackOffToView:%s] halted at %.2f / %.2f m after %.2f s "
             "(segment #%d)", name().c_str(), traveled(), max_distance_,
             secondsSince(start_time_), segment_index_);
  }
  else if (phase_ == Phase::kWaitingOdom)
  {
    ROS_WARN("[BackOffToView:%s] halted while waiting for odometry",
             name().c_str());
  }
  phase_ = Phase::kDone;
}

void BackOffToView::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void BackOffToView::publishZero()
{
  publish(0.0, 0.0);
}

void BackOffToView::beginRun(
    const std::chrono::steady_clock::time_point& now)
{
  start_x_ = world_->odom().x;
  start_y_ = world_->odom().y;
  start_yaw_ = world_->odom().yaw;
  start_time_ = now;
  last_log_ = now;
  segment_index_ = 0;
  resetObservation();
  unwind_wz_cmd_ = 0.0;
  if (has_unwind_)
  {
    unwind_target_rad_ =
        wrapPi(unwind_yaw_deg_ * M_PI / 180.0 - start_yaw_);
    timeout_ += std::fabs(unwind_target_rad_) / std::max(unwind_wz_, 0.05);
  }
  else
  {
    unwind_target_rad_ = 0.0;
  }
  unwind_done_ = !has_unwind_ ||
                 std::fabs(unwind_target_rad_) <= unwind_tol_rad_;
  unwind_logged_ = unwind_done_;
  updateUnwind();

  ROS_INFO("[BackOffToView:%s] start: unwind_to_yaw=%.1f deg (relative %.1f "
           "deg) at %.2f rad/s, segments of %.2f m at %.3f m/s from (%.2f, %.2f)",
           name().c_str(), unwind_yaw_deg_,
           unwind_target_rad_ * 180.0 / M_PI, unwind_wz_, segment_distance_,
           -speed_, start_x_, start_y_);

  if (unwind_done_)
  {
    beginSegment(now);
    publish(-speed_, 0.0);
  }
  else
  {
    phase_ = Phase::kUnwind;
    publish(0.0, unwind_wz_cmd_);
  }
}

void BackOffToView::beginSegment(
    const std::chrono::steady_clock::time_point& now)
{
  seg_x0_ = world_->odom().x;
  seg_y0_ = world_->odom().y;
  const double remaining = std::max(max_distance_ - traveled(), 0.0);
  final_segment_ = remaining <= segment_distance_ + 1e-3;
  seg_length_ = std::min(segment_distance_, remaining);
  ++segment_index_;
  resetObservation();
  last_log_ = now;
  phase_ = Phase::kSegmentMove;
  ROS_INFO("[BackOffToView:%s] segment #%d: reverse %.3f m (backed %.2f / "
           "%.2f m)", name().c_str(), segment_index_, seg_length_, traveled(),
           max_distance_);
}

void BackOffToView::resetObservation()
{
  view_hits_ = 0;
  last_visible_ = false;
  visible_since_valid_ = false;
  have_last_hit_ = false;
}

void BackOffToView::updateUnwind()
{
  unwind_wz_cmd_ = 0.0;
  if (unwind_done_)
  {
    return;
  }

  const OdomInfo& odom = world_->odom();
  const double delta = wrapPi(odom.yaw - start_yaw_);
  const double target = unwind_target_rad_;

  const bool reached = (target > 0.0)
                           ? (delta >= target - unwind_tol_rad_)
                           : (delta <= target + unwind_tol_rad_);
  if (reached)
  {
    unwind_done_ = true;
    if (!unwind_logged_)
    {
      unwind_logged_ = true;
      ROS_INFO("[BackOffToView:%s] unwind done: rotated %.1f deg (target "
               "%.1f deg)", name().c_str(), delta * 180.0 / M_PI,
               target * 180.0 / M_PI);
    }
    return;
  }

  unwind_wz_cmd_ = (target > 0.0) ? unwind_wz_ : -unwind_wz_;
}

double BackOffToView::traveled() const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - start_x_, odom.y - start_y_);
}

double BackOffToView::segmentTraveled() const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - seg_x0_, odom.y - seg_y0_);
}

bool BackOffToView::hasViewCandidate(int& count, double& nearest_range) const
{
  count = 0;
  nearest_range = 0.0;
  if (!world_->blocksFresh(blocks_timeout_) || !world_->blocks())
  {
    return false;
  }

  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& detection : world_->blocks()->detections)
  {
    if (!world_->detectionAllowed(detection)) continue;
    const int class_id = static_cast<int>(detection.class_id);
    if (class_id < 0 || class_id >= 32 ||
        ((class_mask_ >> class_id) & 1) == 0)
    {
      continue;
    }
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
    if (std::fabs(left) > lateral_max_)
    {
      continue;
    }
    ++count;
    nearest = std::min(nearest, range);
  }

  if (count > 0)
  {
    nearest_range = nearest;
  }
  return count > 0;
}

}  // namespace rescue_control
