#include <rescue_control/bt_nodes/fine_align.h>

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

// 目标连续丢失超过这个时间就失败，让外层重新搜索；
// 避免反馈一直新鲜但 state=no_target 时原地等满 timeout_（默认 15 s）。
constexpr double kNoTargetDwell = 1.5;  // s
// 低于该前进/后退建议速度时不参与“误差不收敛”判定。
constexpr double kStallMinVx = 0.01;  // m/s

}  // namespace

FineAlign::FineAlign(const std::string& name, const BT::NodeConfig& config,
                     MotionPlanner* motion_planner, WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList FineAlign::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.3,
                                 "max accepted feedback age, seconds"),
           BT::InputPort<double>("wait_timeout", 3.0,
                                 "max wait for the first feedback, seconds"),
           BT::InputPort<double>("timeout", 15.0,
                                 "overall fine-align timeout, seconds"),
           BT::InputPort<double>("vx_max", 0.08,
                                 "forward velocity clamp, m/s"),
           BT::InputPort<double>("vy_max", 0.08,
                                 "lateral velocity clamp, m/s"),
           BT::InputPort<double>("wz_max", 0.5,
                                 "angular velocity clamp, rad/s"),
           BT::InputPort<double>("min_confidence", 0.0,
                                 "minimum feedback confidence for ready"),
           BT::InputPort<int>("required_class", -1,
                              "required alignment target class, -1 allows any"),
           BT::InputPort<double>("stop_settle", 0.2,
                                 "zero-speed settle before success, seconds"),
           BT::InputPort<double>("forbidden_dwell", 0.3,
                                 "stop and hand over to the frame gate after "
                                 "the center zone is blocked this long, s"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("stall_window", 1.2,
                                 "directional servo stall window without "
                                 "err_v progress, seconds"),
           BT::InputPort<double>("stall_min_progress", 0.015,
                                 "minimum |err_v| improvement per stall "
                                 "window, normalized"),
           BT::InputPort<double>("stall_pause", 0.8,
                                 "zero-speed pause after a stall before "
                                 "resuming servo, seconds"),
           BT::InputPort<int>("stall_max_pauses", 1,
                              "max stall pauses before handing over to the "
                              "frame gate"),
           BT::InputPort<double>("stall_lateral_tol", 0.2,
                                 "max |err_u| for stall handover, normalized"),
           BT::InputPort<double>("blocked_backoff_distance", 0.12,
                                 "safe reverse distance when the planner blocks "
                                 "the servo command, meters"),
           BT::InputPort<double>("blocked_backoff_speed", 0.15,
                                 "reverse speed when backing out of a planner "
                                 "block, m/s"),
           BT::InputPort<double>("blocked_backoff_timeout", 2.0,
                                 "maximum time for planner-blocked backoff, s") };
}

BT::NodeStatus FineAlign::onStart()
{
  if (!getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("wait_timeout", wait_timeout_) ||
      !getInput("timeout", timeout_) ||
      !getInput("vx_max", vx_max_) ||
      !getInput("vy_max", vy_max_) ||
      !getInput("wz_max", wz_max_) ||
      !getInput("min_confidence", min_confidence_) ||
      !getInput("required_class", required_class_) ||
      !getInput("stop_settle", stop_settle_) ||
      !getInput("forbidden_dwell", forbidden_dwell_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("stall_window", stall_window_) ||
      !getInput("stall_min_progress", stall_min_progress_) ||
      !getInput("stall_pause", stall_pause_) ||
      !getInput("stall_max_pauses", stall_max_pauses_) ||
      !getInput("stall_lateral_tol", stall_lateral_tol_) ||
      !getInput("blocked_backoff_distance", blocked_backoff_distance_) ||
      !getInput("blocked_backoff_speed", blocked_backoff_speed_) ||
      !getInput("blocked_backoff_timeout", blocked_backoff_timeout_))
  {
    ROS_ERROR("[FineAlign:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(feedback_timeout_) || !std::isfinite(wait_timeout_) ||
      !std::isfinite(timeout_) || !std::isfinite(vx_max_) ||
      !std::isfinite(vy_max_) || !std::isfinite(wz_max_) ||
      !std::isfinite(min_confidence_) || !std::isfinite(stop_settle_) ||
      !std::isfinite(forbidden_dwell_) || !std::isfinite(odom_timeout_) ||
      !std::isfinite(stall_window_) || !std::isfinite(stall_min_progress_) ||
      !std::isfinite(stall_pause_) || !std::isfinite(stall_lateral_tol_) ||
      !std::isfinite(blocked_backoff_distance_) ||
      !std::isfinite(blocked_backoff_speed_) ||
      !std::isfinite(blocked_backoff_timeout_))
  {
    ROS_ERROR("[FineAlign:%s] non-finite parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (feedback_timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid feedback_timeout %.2f, using 0.3",
             name().c_str(), feedback_timeout_);
    feedback_timeout_ = 0.3;
  }
  if (wait_timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid wait_timeout %.2f, using 3.0",
             name().c_str(), wait_timeout_);
    wait_timeout_ = 3.0;
  }
  if (timeout_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid timeout %.1f, using 15 s",
             name().c_str(), timeout_);
    timeout_ = 15.0;
  }
  if (vx_max_ <= 0.0 || vy_max_ <= 0.0 || wz_max_ <= 0.0)
  {
    ROS_WARN("[FineAlign:%s] invalid velocity clamp (vx=%.3f vy=%.3f wz=%.3f), "
             "using 0.08/0.08/0.5", name().c_str(), vx_max_, vy_max_, wz_max_);
    vx_max_ = 0.08;
    vy_max_ = 0.08;
    wz_max_ = 0.5;
  }
  if (min_confidence_ < 0.0 || min_confidence_ > 1.0)
  {
    ROS_WARN("[FineAlign:%s] invalid min_confidence %.2f, using 0.0",
             name().c_str(), min_confidence_);
    min_confidence_ = 0.0;
  }
  if (stop_settle_ < 0.0)
  {
    stop_settle_ = 0.0;
  }
  if (forbidden_dwell_ < 0.0)
  {
    forbidden_dwell_ = 0.0;
  }
  if (odom_timeout_ <= 0.0)
  {
    odom_timeout_ = 0.5;
  }
  if (stall_window_ <= 0.0)
  {
    stall_window_ = 1.2;
  }
  if (stall_min_progress_ < 0.0)
  {
    stall_min_progress_ = 0.0;
  }
  if (stall_pause_ < 0.0)
  {
    stall_pause_ = 0.0;
  }
  if (stall_max_pauses_ < 0)
  {
    stall_max_pauses_ = 0;
  }
  if (stall_lateral_tol_ < 0.0)
  {
    stall_lateral_tol_ = 0.2;
  }
  if (blocked_backoff_distance_ < 0.0)
  {
    blocked_backoff_distance_ = 0.12;
  }
  if (blocked_backoff_speed_ <= 0.0)
  {
    blocked_backoff_speed_ = 0.15;
  }
  if (blocked_backoff_timeout_ <= 0.0)
  {
    blocked_backoff_timeout_ = 2.0;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  saw_feedback_ = false;
  have_forbidden_since_ = false;
  tracking_no_target_ = false;
  stall_tracking_ = false;
  stall_paused_ = false;
  stall_pause_count_ = 0;
  stall_best_err_v_ = 0.0;
  phase_ = Phase::kWaitingFeedback;
  publishZero();

  ROS_INFO("[FineAlign:%s] params: feedback_timeout=%.2f s wait_timeout=%.2f s "
           "timeout=%.1f s clamp vx=%.3f vy=%.3f wz=%.3f min_conf=%.2f "
           "stop_settle=%.2f s forbidden_dwell=%.2f s stall=(%.2f s, "
           "%.3f, pause %.2f s x%d, u<=%.2f) blocked_backoff=(%.2f m, "
           "%.2f m/s, %.2f s)", name().c_str(),
           feedback_timeout_, wait_timeout_, timeout_, vx_max_, vy_max_,
           wz_max_, min_confidence_, stop_settle_, forbidden_dwell_,
           stall_window_, stall_min_progress_, stall_pause_,
           stall_max_pauses_, stall_lateral_tol_, blocked_backoff_distance_,
           blocked_backoff_speed_, blocked_backoff_timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FineAlign::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (phase_ == Phase::kBlockedBackoff)
  {
    if (!world_->odomFresh(odom_timeout_))
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_ERROR("[FineAlign:%s] odometry stale during planner-blocked backoff; "
                "stopping", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    const auto& odom = world_->odom();
    const double moved =
        std::hypot(odom.x - blocked_x0_, odom.y - blocked_y0_);
    const double elapsed = secondsSince(blocked_start_);
    if (moved >= blocked_backoff_distance_ ||
        elapsed >= blocked_backoff_timeout_)
    {
      publishZero();
      skipCurrentTarget(moved);
      phase_ = Phase::kDone;
      return BT::NodeStatus::FAILURE;
    }

    publish(blocked_vx_, blocked_vy_, 0.0);
    if (motion_planner_->lastBlocked() && std::fabs(blocked_vy_) > 1e-6)
    {
      // 反方向仍被规划限制时，退回纯车尾方向再尝试一次。
      blocked_vx_ = -blocked_backoff_speed_;
      blocked_vy_ = 0.0;
      publish(blocked_vx_, blocked_vy_, 0.0);
    }
    if (motion_planner_->lastBlocked())
    {
      publishZero();
      skipCurrentTarget(moved);
      ROS_WARN("[FineAlign:%s] planning still blocked during backoff after "
               "%.2f s; skip target and re-search", name().c_str(), elapsed);
      phase_ = Phase::kDone;
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 0.3)
    {
      last_log_ = now;
      ROS_INFO("[FineAlign:%s] blocked backoff %.3f / %.3f m "
               "(cmd %.3f, %.3f)", name().c_str(), moved,
               blocked_backoff_distance_, blocked_vx_, blocked_vy_);
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::kStopping)
  {
    publishZero();
    const auto feedback = world_->fineAlign();
    if (world_->fineAlignFresh(feedback_timeout_) &&
        feedback.state == "rule_target_rejected")
    {
      phase_ = Phase::kDone;
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(stop_start_) >= stop_settle_)
    {
      phase_ = Phase::kDone;
      ROS_INFO("[FineAlign:%s] stopped and ready after %.2f s",
               name().c_str(), secondsSince(start_time_));
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  if (!world_->odomFresh(odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] odometry stale (> %.2f s), stopping",
              name().c_str(), odom_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  const FineAlignInfo& feedback = world_->fineAlign();
  const bool fresh = world_->fineAlignFresh(feedback_timeout_);

  if (fresh && feedback.state == "rule_target_rejected")
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_WARN("[FineAlign:%s] target rejected by rule map", name().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (fresh)
  {
    if (!saw_feedback_)
    {
      saw_feedback_ = true;
      phase_ = Phase::kRunning;
      ROS_INFO("[FineAlign:%s] feedback received: state=%s valid=%d ready=%d "
               "confidence=%.2f", name().c_str(), feedback.state.c_str(),
               feedback.valid ? 1 : 0, feedback.ready ? 1 : 0,
               feedback.confidence);
    }

    if (feedback.state == "forbidden")
    {
      if (!have_forbidden_since_)
      {
        have_forbidden_since_ = true;
        forbidden_since_ = now;
        ROS_WARN("[FineAlign:%s] danger block in the center zone; waiting "
                 "%.2f s before handing over to the frame gate",
                 name().c_str(), forbidden_dwell_);
      }
      else if (secondsSince(forbidden_since_) >= forbidden_dwell_)
      {
        publishZero();
        ROS_WARN("[FineAlign:%s] danger block still in the center zone after "
                 "%.2f s; stop and let the frame gate decide",
                 name().c_str(), secondsSince(forbidden_since_));
        if (stop_settle_ <= 0.0)
        {
          phase_ = Phase::kDone;
          return BT::NodeStatus::SUCCESS;
        }
        phase_ = Phase::kStopping;
        stop_start_ = now;
        return BT::NodeStatus::RUNNING;
      }
    }
    else
    {
      have_forbidden_since_ = false;
    }

    const bool target_matches = feedback.valid &&
        (required_class_ < 0 || feedback.target_class_id == required_class_);
    if (target_matches && (feedback.ready || feedback.centered) &&
        feedback.confidence >= min_confidence_)
    {
      publishZero();
      ROS_INFO("[FineAlign:%s] %s: state=%s centered=%d ready=%d "
               "confidence=%.2f; zero velocity, settling %.2f s",
               name().c_str(),
               feedback.ready ? "ready_to_enclose" : "centered",
               feedback.state.c_str(), feedback.centered ? 1 : 0,
               feedback.ready ? 1 : 0, feedback.confidence, stop_settle_);
      if (stop_settle_ <= 0.0)
      {
        phase_ = Phase::kDone;
        return BT::NodeStatus::SUCCESS;
      }
      phase_ = Phase::kStopping;
      stop_start_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (target_matches && std::isfinite(feedback.confidence) &&
        feedback.confidence >= min_confidence_ &&
        std::isfinite(feedback.vx) && std::isfinite(feedback.vy) &&
        std::isfinite(feedback.wz))
    {
      tracking_no_target_ = false;
      const double vx = std::clamp(feedback.vx, -vx_max_, vx_max_);
      const double vy = std::clamp(feedback.vy, -vy_max_, vy_max_);
      const double wz = std::clamp(feedback.wz, -wz_max_, wz_max_);

      if (stall_paused_ && secondsSince(stall_pause_start_) >= stall_pause_)
      {
        stall_paused_ = false;
        stall_tracking_ = false;
        ROS_INFO("[FineAlign:%s] settle pause done (%.2f s), resuming servo",
                 name().c_str(), stall_pause_);
      }

      if (stall_paused_)
      {
        publishZero();
        if (secondsSince(last_log_) >= 0.5)
        {
          last_log_ = now;
          ROS_WARN("[FineAlign:%s] settling after visual stall (%.1f/%.1f s) "
                   "state=%s err_v=%+.3f", name().c_str(),
                   secondsSince(stall_pause_start_), stall_pause_,
                   feedback.state.c_str(), feedback.err_v);
        }
      }
      else
      {
        bool stalled = false;
        if (std::fabs(vx) >= kStallMinVx && std::isfinite(feedback.err_v))
        {
          const double err_v_abs = std::fabs(feedback.err_v);
          if (!stall_tracking_)
          {
            stall_tracking_ = true;
            stall_start_ = now;
            stall_best_err_v_ = err_v_abs;
          }
          else if (err_v_abs <= stall_best_err_v_ - stall_min_progress_)
          {
            stall_best_err_v_ = err_v_abs;
            stall_start_ = now;
          }
          if (secondsSince(stall_start_) >= stall_window_)
          {
            stalled = true;
          }
        }
        else
        {
          stall_tracking_ = false;
        }

        if (stalled)
        {
          publishZero();
          stall_tracking_ = false;
          if (stall_pause_count_ < stall_max_pauses_)
          {
            ++stall_pause_count_;
            stall_paused_ = true;
            stall_pause_start_ = now;
            ROS_WARN("[FineAlign:%s] visual servo stalled at err_v=%+.3f "
                     "(vx=%.3f) for %.2f s; pausing %.2f s (%d/%d)",
                     name().c_str(), feedback.err_v, vx,
                     secondsSince(stall_start_), stall_pause_,
                     stall_pause_count_, stall_max_pauses_);
          }
          else
          {
            const bool lateral_ok = std::isfinite(feedback.err_u) &&
                std::fabs(feedback.err_u) <= stall_lateral_tol_;
            if (feedback.target_in_frame && lateral_ok)
            {
              ROS_WARN("[FineAlign:%s] visual servo still stalled at "
                       "err_v=%+.3f after %d pause(s); target in frame "
                       "(err_u=%+.3f), handing over to the frame gate",
                       name().c_str(), feedback.err_v, stall_pause_count_,
                       feedback.err_u);
              if (stop_settle_ <= 0.0)
              {
                phase_ = Phase::kDone;
                return BT::NodeStatus::SUCCESS;
              }
              phase_ = Phase::kStopping;
              stop_start_ = now;
              return BT::NodeStatus::RUNNING;
            }
            phase_ = Phase::kDone;
            ROS_ERROR("[FineAlign:%s] visual servo stalled at err_v=%+.3f "
                      "after %d pause(s); target_in_frame=%d err_u=%+.3f "
                      "outside handover limits", name().c_str(),
                      feedback.err_v, stall_pause_count_,
                      feedback.target_in_frame ? 1 : 0, feedback.err_u);
            return BT::NodeStatus::FAILURE;
          }
        }
        else
        {
          publish(vx, vy, wz);
          if (motion_planner_->lastBlocked())
          {
            const double vnorm = std::hypot(vx, vy);
            if (vnorm > 1e-6)
            {
              blocked_vx_ = -blocked_backoff_speed_ * vx / vnorm;
              blocked_vy_ = -blocked_backoff_speed_ * vy / vnorm;
            }
            else
            {
              blocked_vx_ = -blocked_backoff_speed_;
              blocked_vy_ = 0.0;
            }
            const auto& odom = world_->odom();
            blocked_x0_ = odom.x;
            blocked_y0_ = odom.y;
            blocked_start_ = now;
            last_log_ = now;
            phase_ = Phase::kBlockedBackoff;
            Pose2D spawn;
            double alpha = 0.0;
            if (world_->rulesEnabled() && world_->fieldTransform(spawn, alpha))
            {
              const auto pf = world_->toField(odom.x, odom.y);
              ROS_WARN("[FineAlign:%s] planning blocked at field=(%.3f,%.3f) "
                       "state=%s cmd=(%.3f,%.3f,%.3f) err_u=%+.3f err_v=%+.3f; "
                       "backing off %.3f m", name().c_str(), pf.x, pf.y,
                       feedback.state.c_str(), vx, vy, wz, feedback.err_u,
                       feedback.err_v, blocked_backoff_distance_);
            }
            else
            {
              ROS_WARN("[FineAlign:%s] planning blocked state=%s "
                       "cmd=(%.3f,%.3f,%.3f) err_u=%+.3f err_v=%+.3f; "
                       "backing off %.3f m", name().c_str(),
                       feedback.state.c_str(), vx, vy, wz, feedback.err_u,
                       feedback.err_v, blocked_backoff_distance_);
            }
            return BT::NodeStatus::RUNNING;
          }
          if (secondsSince(last_log_) >= 0.5)
          {
            last_log_ = now;
            ROS_INFO("[FineAlign:%s] state=%s conf=%.2f raw=(%.3f, %.3f, %.3f) "
                     "cmd=(%.3f, %.3f, %.3f)", name().c_str(),
                     feedback.state.c_str(), feedback.confidence, feedback.vx,
                     feedback.vy, feedback.wz, vx, vy, wz);
          }
        }
      }
    }
    else
    {
      publishZero();
      if (!tracking_no_target_)
      {
        tracking_no_target_ = true;
        no_target_since_ = now;
      }
      if (secondsSince(no_target_since_) >= kNoTargetDwell)
      {
        phase_ = Phase::kDone;
        ROS_ERROR("[FineAlign:%s] target lost for %.1f s (state=%s); "
                  "aborting so the tree can re-search", name().c_str(),
                  secondsSince(no_target_since_), feedback.state.c_str());
        return BT::NodeStatus::FAILURE;
      }
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[FineAlign:%s] feedback invalid (state=%s), holding zero",
                 name().c_str(), feedback.state.c_str());
      }
    }
  }
  else if (!saw_feedback_)
  {
    if (secondsSince(wait_start_) > wait_timeout_)
    {
      publishZero();
      phase_ = Phase::kDone;
      ROS_ERROR("[FineAlign:%s] no FineAlignFeedback after %.1f s; "
                "is near_align_node running and publishing to the right topic?",
                name().c_str(), secondsSince(wait_start_));
      return BT::NodeStatus::FAILURE;
    }
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[FineAlign:%s] waiting for FineAlignFeedback (%.1f s)",
               name().c_str(), secondsSince(wait_start_));
    }
  }
  else
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] feedback stale (> %.2f s), stopping",
              name().c_str(), feedback_timeout_);
    return BT::NodeStatus::FAILURE;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    publishZero();
    phase_ = Phase::kDone;
    ROS_ERROR("[FineAlign:%s] timeout after %.1f s without centered/ready "
              "feedback", name().c_str(), secondsSince(start_time_));
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void FineAlign::onHalted()
{
  publishZero();
  if (phase_ == Phase::kWaitingFeedback || phase_ == Phase::kRunning ||
      phase_ == Phase::kStopping || phase_ == Phase::kBlockedBackoff)
  {
    ROS_WARN("[FineAlign:%s] halted after %.2f s (phase=%d)", name().c_str(),
             secondsSince(start_time_), static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void FineAlign::skipCurrentTarget(double backed_off_m)
{
  if (!world_->odomFresh(odom_timeout_))
  {
    ROS_WARN("[FineAlign:%s] planning blocked; backed off %.3f m but odometry "
             "is stale, skip point unavailable", name().c_str(), backed_off_m);
    return;
  }
  const auto& odom = world_->odom();
  const double yaw = world_->chassisYaw();
  constexpr double kSkipAhead = 0.45;
  world_->setSkipTarget(odom.x + kSkipAhead * std::cos(yaw),
                        odom.y + kSkipAhead * std::sin(yaw));
  ROS_WARN("[FineAlign:%s] planning blocked; backed off %.3f m, skip target "
           "near map=(%.2f, %.2f) and re-search", name().c_str(), backed_off_m,
           world_->skipTargetX(), world_->skipTargetY());
}

void FineAlign::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void FineAlign::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

}  // namespace rescue_control
