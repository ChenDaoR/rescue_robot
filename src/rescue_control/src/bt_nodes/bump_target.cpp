#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/bump_target.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/ServoCommand.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace rescue_control
{

namespace
{

// err_v 漂移超过这个量，就认为跟踪目标换成了另一块。
constexpr double kAssocVTol = 0.15;

// 撞不动判定：窗口内推进不足这个量，就认为块被邻块卡住，停车不再硬顶。
constexpr double kBumpStallWindow = 1.0;     // s
constexpr double kBumpStallProgress = 0.01;  // m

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

BumpTarget::BumpTarget(const std::string& name, const BT::NodeConfig& config,
                       MotionPlanner* motion_planner, ros::Publisher* servo_pub,
                       WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , servo_pub_(servo_pub)
  , world_(world)
{}

BT::PortsList BumpTarget::providedPorts()
{
  return { BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s"),
           BT::InputPort<double>("angle_deg", 145.0,
                                 "frame angle while bumping, deg"),
           BT::InputPort<double>("servo_settle", 0.2,
                                 "settle after the frame moves, s"),
           BT::InputPort<double>("feedback_timeout", 0.3,
                                 "max accepted fine_align feedback age, s"),
           BT::InputPort<double>("wait_timeout", 1.0,
                                 "max wait for fine_align feedback, s"),
           BT::InputPort<double>("min_confidence", 0.3,
                                 "minimum near_align confidence to aim at"),
           BT::InputPort<double>("align_tol", 0.05,
                                 "err_u aim tolerance, normalized u"),
           BT::InputPort<double>("align_gain", 2.0,
                                 "angular velocity per normalized u error"),
           BT::InputPort<double>("align_max_wz", 0.6,
                                 "align angular velocity clamp, rad/s"),
           BT::InputPort<double>("align_timeout", 4.0,
                                 "align timeout, s"),
           BT::InputPort<double>("backoff_distance", 0.12,
                                 "reverse distance before aiming, m"),
           BT::InputPort<double>("backoff_speed", 0.15,
                                 "reverse speed, m/s"),
           BT::InputPort<double>("backoff_settle", 0.1,
                                 "settle after reverse, s"),
           BT::InputPort<double>("bump_distance", 0.20,
                                 "effective forward push past contact, m"),
           BT::InputPort<double>("bump_speed", 0.35,
                                 "forward bump speed, m/s"),
           BT::InputPort<double>("bump_yaw_gain", 2.0,
                                 "heading hold gain during bump, (rad/s)/rad"),
           BT::InputPort<double>("bump_max_wz", 0.4,
                                 "heading hold clamp during bump, rad/s"),
           BT::InputPort<double>("bump_settle", 0.1,
                                 "settle after bump, s"),
           BT::InputPort<double>("exit_backoff_distance", 0.03,
                                 "reverse distance after bump before lifting, m"),
           BT::InputPort<double>("exit_backoff_speed", 0.15,
                                 "exit reverse speed, m/s"),
           BT::InputPort<double>("timeout", 35.0,
                                 "overall bump timeout, s"),
           BT::InputPort<double>("rest_angle_deg", 110.0,
                                 "frame angle while checking capture range, deg"),
           BT::InputPort<double>("rest_settle", 0.4,
                                 "settle after lifting frame to rest, s"),
           BT::InputPort<double>("clear_backoff_speed", 0.20,
                                 "reverse speed while clearing capture range, "
                                 "m/s"),
           BT::InputPort<double>("clear_backoff_max", 0.08,
                                 "max reverse distance while clearing capture "
                                 "range, m"),
           BT::InputPort<double>("clear_fixed_backoff", 0.08,
                                 "fixed reverse distance when capture range still "
                                 "has blocks after bump, m"),
           BT::InputPort<double>("clear_dwell", 0.15,
                                 "capture range must stay empty this long, s"),
           BT::InputPort<int>("max_attempts", 3,
                              "max consecutive bumps before giving up on the "
                              "current target and searching the next one"),
           BT::OutputPort<double>("bumped_distance",
                                  "forward distance actually travelled, m") };
}

BT::NodeStatus BumpTarget::onStart()
{
  if (!getInput("servo_id", servo_id_) ||
      !getInput("odom_timeout", odom_timeout_) ||
      !getInput("angle_deg", angle_deg_) ||
      !getInput("servo_settle", servo_settle_) ||
      !getInput("feedback_timeout", feedback_timeout_) ||
      !getInput("wait_timeout", wait_timeout_) ||
      !getInput("min_confidence", min_confidence_) ||
      !getInput("align_tol", align_tol_) ||
      !getInput("align_gain", align_gain_) ||
      !getInput("align_max_wz", align_max_wz_) ||
      !getInput("align_timeout", align_timeout_) ||
      !getInput("backoff_distance", backoff_distance_) ||
      !getInput("backoff_speed", backoff_speed_) ||
      !getInput("backoff_settle", backoff_settle_) ||
      !getInput("bump_distance", bump_distance_) ||
      !getInput("bump_speed", bump_speed_) ||
      !getInput("bump_yaw_gain", bump_yaw_gain_) ||
      !getInput("bump_max_wz", bump_max_wz_) ||
      !getInput("bump_settle", bump_settle_) ||
      !getInput("exit_backoff_distance", exit_backoff_distance_) ||
      !getInput("exit_backoff_speed", exit_backoff_speed_) ||
      !getInput("timeout", timeout_) ||
      !getInput("rest_angle_deg", rest_angle_deg_) ||
      !getInput("rest_settle", rest_settle_) ||
      !getInput("clear_backoff_speed", clear_backoff_speed_) ||
      !getInput("clear_backoff_max", clear_backoff_max_) ||
      !getInput("clear_fixed_backoff", clear_fixed_backoff_) ||
      !getInput("clear_dwell", clear_dwell_) ||
      !getInput("max_attempts", max_attempts_))
  {
    ROS_ERROR("[BumpTarget:%s] missing input port", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(odom_timeout_) || !std::isfinite(angle_deg_) ||
      !std::isfinite(servo_settle_) || !std::isfinite(feedback_timeout_) ||
      !std::isfinite(wait_timeout_) || !std::isfinite(min_confidence_) ||
      !std::isfinite(align_tol_) || !std::isfinite(align_gain_) ||
      !std::isfinite(align_max_wz_) || !std::isfinite(align_timeout_) ||
      !std::isfinite(backoff_distance_) || !std::isfinite(backoff_speed_) ||
      !std::isfinite(backoff_settle_) || !std::isfinite(bump_distance_) ||
      !std::isfinite(bump_speed_) || !std::isfinite(bump_yaw_gain_) ||
      !std::isfinite(bump_max_wz_) || !std::isfinite(bump_settle_) ||
      !std::isfinite(exit_backoff_distance_) ||
      !std::isfinite(exit_backoff_speed_) || !std::isfinite(timeout_) ||
      !std::isfinite(rest_angle_deg_) || !std::isfinite(rest_settle_) ||
      !std::isfinite(clear_backoff_speed_) ||
      !std::isfinite(clear_backoff_max_) ||
      !std::isfinite(clear_fixed_backoff_) || !std::isfinite(clear_dwell_) ||
      odom_timeout_ <= 0.0 || servo_settle_ < 0.0 ||
      feedback_timeout_ <= 0.0 || wait_timeout_ <= 0.0 || align_tol_ <= 0.0 ||
      align_gain_ <= 0.0 || align_max_wz_ <= 0.0 || align_timeout_ <= 0.0 ||
      backoff_distance_ < 0.0 || backoff_speed_ <= 0.0 ||
      backoff_settle_ < 0.0 || bump_distance_ <= 0.0 || bump_speed_ <= 0.0 ||
      bump_yaw_gain_ < 0.0 || bump_max_wz_ < 0.0 || bump_settle_ < 0.0 ||
      exit_backoff_distance_ < 0.0 || exit_backoff_speed_ <= 0.0 ||
      min_confidence_ < 0.0 || min_confidence_ > 1.0 || timeout_ <= 0.0 ||
      rest_settle_ < 0.0 || clear_backoff_speed_ <= 0.0 ||
      clear_backoff_max_ <= 0.0 || clear_fixed_backoff_ <= 0.0 ||
      clear_dwell_ < 0.0)
  {
    ROS_ERROR("[BumpTarget:%s] invalid parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (max_attempts_ < 1)
  {
    ROS_WARN("[BumpTarget:%s] invalid max_attempts %d, using 3",
             name().c_str(), max_attempts_);
    max_attempts_ = 2;
  }

  if (align_tol_ >= 0.5)
  {
    ROS_WARN("[BumpTarget:%s] align_tol %.3f too loose, using 0.05",
             name().c_str(), align_tol_);
    align_tol_ = 0.05;
  }

  if (!servoAngleAllowed(servo_id_, angle_deg_) ||
      !servoAngleAllowed(servo_id_, rest_angle_deg_))
  {
    ROS_ERROR("[BumpTarget:%s] invalid servo id %d or angle %.1f/%.1f deg",
              name().c_str(), servo_id_, angle_deg_, rest_angle_deg_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  const int prior_attempts = world_->bumpAttemptCount();
  if (prior_attempts >= max_attempts_)
  {
    if (world_->odomFresh(odom_timeout_))
    {
      const OdomInfo& odom = world_->odom();
      const double yaw = world_->chassisYaw();
      constexpr double kSkipAhead = 0.45;
      world_->setSkipTarget(odom.x + kSkipAhead * std::cos(yaw),
                            odom.y + kSkipAhead * std::sin(yaw));
      ROS_WARN("[BumpTarget:%s] gave up after %d bump attempt(s); skip current "
               "target near (%.2f, %.2f) and search next",
               name().c_str(), prior_attempts, world_->skipTargetX(),
               world_->skipTargetY());
    }
    else
    {
      ROS_WARN("[BumpTarget:%s] gave up after %d bump attempt(s); odometry "
               "not fresh, skip point unavailable",
               name().c_str(), prior_attempts);
    }
    world_->resetBumpAttemptCount();
    publishZero();
    phase_ = Phase::kDone;
    setOutput("bumped_distance", 0.0);
    return BT::NodeStatus::FAILURE;
  }
  const int attempt = world_->incrementBumpAttemptCount();
  first_bump_attempt_ = (attempt == 1);

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  phase_start_ = now;
  last_log_ = now;
  clear_since_ = now;
  move_x0_ = 0.0;
  move_y0_ = 0.0;
  yaw0_ = 0.0;
  ref_v_ = 0.0;
  have_ref_ = false;
  bumped_m_ = 0.0;
  bump_runup_ = 0.0;
  bump_forward_target_ = 0.0;
  have_clear_ = false;
  clear_use_fixed_ = false;
  phase_ = Phase::kWaitFeedback;
  publishZero();
  setOutput("bumped_distance", 0.0);

  ROS_INFO("[BumpTarget:%s] params: attempt %d/%d; backoff %.3f m at %.3f "
           "m/s settle=%.2f; aim err_u->0 tol=%.3f min_conf=%.2f gain=%.2f "
           "max_wz=%.2f timeout=%.1f; frame %.1f deg settle=%.2f; bump push "
           "%.3f m at %.3f m/s; exit backoff %.3f m at %.3f m/s; rest %.1f deg "
           "settle=%.2f; clear capture range at %.3f m/s max %.3f m fixed %.3f m "
           "dwell=%.2f s; overall timeout=%.1f s",
           name().c_str(), attempt, max_attempts_, backoff_distance_,
           backoff_speed_, backoff_settle_, align_tol_, min_confidence_,
           align_gain_, align_max_wz_, align_timeout_, angle_deg_,
           servo_settle_, bump_distance_, bump_speed_, exit_backoff_distance_,
           exit_backoff_speed_, rest_angle_deg_, rest_settle_,
           clear_backoff_speed_, clear_backoff_max_, clear_fixed_backoff_,
           clear_dwell_, timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus BumpTarget::onRunning()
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
    case Phase::kWaitFeedback:
    {
      publishZero();
      if (!world_->odomFresh(odom_timeout_))
      {
        if (secondsSince(phase_start_) >= wait_timeout_)
        {
          return finish(false, "odometry unavailable before aiming");
        }
        return BT::NodeStatus::RUNNING;
      }
      if (world_->fineAlignFresh(feedback_timeout_))
      {
        const FineAlignInfo& fb = world_->fineAlign();
        if (fb.valid && fb.confidence >= min_confidence_)
        {
          ref_v_ = fb.err_v;
          have_ref_ = true;
          move_x0_ = world_->odom().x;
          move_y0_ = world_->odom().y;
          last_progress_ = 0.0;
          stall_time_ = now;
          phase_ = Phase::kBackoff;
          phase_start_ = now;
          ROS_INFO("[BumpTarget:%s] aim reference from near_align: err_u=%+.3f "
                   "err_v=%+.3f conf=%.2f state=%s", name().c_str(), fb.err_u,
                   fb.err_v, fb.confidence, fb.state.c_str());
          return BT::NodeStatus::RUNNING;
        }
      }
      if (secondsSince(phase_start_) >= wait_timeout_)
      {
        return finish(false, "no valid fine_align feedback to aim at");
      }
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_WARN("[BumpTarget:%s] waiting for fine_align feedback (%.1f s)",
                 name().c_str(), secondsSince(phase_start_));
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kBackoff:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during backoff");
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= backoff_distance_)
      {
        publishZero();
        bump_runup_ = moved;
        phase_start_ = now;
        phase_ = Phase::kBackoffSettle;
        ROS_INFO("[BumpTarget:%s] backoff done: %.3f / %.3f m",
                 name().c_str(), moved, backoff_distance_);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(stall_time_) >= kBumpStallWindow)
      {
        const double delta = moved - last_progress_;
        if (delta < kBumpStallProgress)
        {
          char reason[128];
          std::snprintf(reason, sizeof(reason),
                        "backoff stalled at %.3f / %.3f m (progress %.3f m "
                        "in %.2f s)", moved, backoff_distance_, delta,
                        kBumpStallWindow);
          ROS_WARN("[BumpTarget:%s] %s", name().c_str(), reason);
          return finish(false, reason);
        }
        last_progress_ = moved;
        stall_time_ = now;
      }
      publish(-backoff_speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[BumpTarget:%s] backing off %.3f / %.3f m", name().c_str(),
                 moved, backoff_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kBackoffSettle:
      publishZero();
      if (secondsSince(phase_start_) >= backoff_settle_)
      {
        // 后退改变了画面纵向位置，重新取一帧当对准参考。
        have_ref_ = false;
        phase_start_ = now;
        phase_ = Phase::kAlign;
        ROS_INFO("[BumpTarget:%s] align err_u to 0", name().c_str());
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kAlign:
    {
      const bool fresh = world_->fineAlignFresh(feedback_timeout_);
      const FineAlignInfo& fb = world_->fineAlign();
      if (fresh && fb.state == "rule_target_rejected")
        return finish(false, "target rejected by rule map");
      bool usable = fresh && fb.valid && fb.confidence >= min_confidence_;
      if (usable)
      {
        if (!have_ref_)
        {
          ref_v_ = fb.err_v;
          have_ref_ = true;
        }
        else if (std::fabs(fb.err_v - ref_v_) > kAssocVTol)
        {
          usable = false;
        }
      }

      if (usable)
      {
        const double err = fb.err_u;
        if (std::fabs(err) <= align_tol_)
        {
          publishZero();
          sendServo(angle_deg_);
          phase_start_ = now;
          phase_ = Phase::kServoSettle;
          ROS_INFO("[BumpTarget:%s] aimed: err_u=%+.3f err_v=%+.3f conf=%.2f; "
                   "frame -> %.1f deg; waiting %.2f s", name().c_str(),
                   fb.err_u, fb.err_v, fb.confidence, angle_deg_,
                   servo_settle_);
          return BT::NodeStatus::RUNNING;
        }
        const double wz = std::clamp(-align_gain_ * err, -align_max_wz_,
                                     align_max_wz_);
        publish(0.0, wz);
        if (secondsSince(last_log_) >= 0.5)
        {
          last_log_ = now;
          ROS_INFO("[BumpTarget:%s] aligning: err_u=%+.3f err_v=%+.3f "
                   "conf=%.2f cmd_wz=%.3f", name().c_str(), fb.err_u, fb.err_v,
                   fb.confidence, wz);
        }
        return BT::NodeStatus::RUNNING;
      }

      publishZero();
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[BumpTarget:%s] align feedback unusable (valid=%d conf=%.2f "
                 "state=%s), holding", name().c_str(), fb.valid ? 1 : 0,
                 fb.confidence, fb.state.c_str());
      }
      if (secondsSince(phase_start_) >= align_timeout_)
      {
        publishZero();
        sendServo(angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kServoSettle;
        ROS_WARN("[BumpTarget:%s] align timeout after %.1f s; bump anyway",
                 name().c_str(), align_timeout_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kServoSettle:
      publishZero();
      if (secondsSince(phase_start_) >= servo_settle_)
      {
        if (!world_->odomFresh(odom_timeout_))
        {
          return finish(false, "odometry stale before bump");
        }
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        yaw0_ = world_->odom().yaw;
        last_progress_ = 0.0;
        stall_time_ = now;
        bump_forward_target_ = bump_runup_ + bump_distance_;
        phase_ = Phase::kBump;
        phase_start_ = now;
        ROS_INFO("[BumpTarget:%s] bump: run-up %.3f + push %.3f = forward "
                 "%.3f m at %.3f m/s", name().c_str(), bump_runup_,
                 bump_distance_, bump_forward_target_, bump_speed_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kBump:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during bump");
      }
      const double moved = movedSince(move_x0_, move_y0_);
      bumped_m_ = moved;
      if (moved >= bump_forward_target_)
      {
        publishZero();
        setOutput("bumped_distance", moved);
        phase_start_ = now;
        phase_ = Phase::kBumpSettle;
        ROS_INFO("[BumpTarget:%s] bump done: %.3f / %.3f m (push ~%.3f m)",
                 name().c_str(), moved, bump_forward_target_,
                 std::max(0.0, moved - bump_runup_));
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(stall_time_) >= kBumpStallWindow)
      {
        const double delta = moved - last_progress_;
        if (delta < kBumpStallProgress)
        {
          publishZero();
          setOutput("bumped_distance", moved);
          ROS_WARN("[BumpTarget:%s] bump stalled at %.3f m (progress %.3f m "
                   "in %.2f s); stop pushing", name().c_str(), moved, delta,
                   kBumpStallWindow);
          phase_start_ = now;
          phase_ = Phase::kBumpSettle;
          return BT::NodeStatus::RUNNING;
        }
        last_progress_ = moved;
        stall_time_ = now;
      }

      const double yaw_err = wrapPi(yaw0_ - world_->odom().yaw);
      const double wz = std::clamp(bump_yaw_gain_ * yaw_err, -bump_max_wz_,
                                   bump_max_wz_);
      publish(bump_speed_, wz);
      if (motion_planner_->lastBlocked()) return finish(false, "planning blocked bump");
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[BumpTarget:%s] bumping %.3f / %.3f m yaw_err=%+.1f deg",
                 name().c_str(), moved, bump_forward_target_,
                 yaw_err * 180.0 / M_PI);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kBumpSettle:
      publishZero();
      if (secondsSince(phase_start_) >= bump_settle_)
      {
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        last_progress_ = 0.0;
        stall_time_ = now;
        phase_ = Phase::kExitBackoff;
        phase_start_ = now;
        ROS_INFO("[BumpTarget:%s] exit backoff %.3f m at %.3f m/s before lift",
                 name().c_str(), exit_backoff_distance_, exit_backoff_speed_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kExitBackoff:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during exit backoff");
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= exit_backoff_distance_)
      {
        publishZero();
        sendServo(rest_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kRestServoSettle;
        ROS_INFO("[BumpTarget:%s] exit backoff done: %.3f / %.3f m; frame -> "
                 "%.1f deg", name().c_str(), moved, exit_backoff_distance_,
                 rest_angle_deg_);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(stall_time_) >= kBumpStallWindow)
      {
        const double delta = moved - last_progress_;
        if (delta < kBumpStallProgress)
        {
          char reason[128];
          std::snprintf(reason, sizeof(reason),
                        "exit backoff stalled at %.3f / %.3f m (progress %.3f m "
                        "in %.2f s)", moved, exit_backoff_distance_, delta,
                        kBumpStallWindow);
          ROS_WARN("[BumpTarget:%s] %s", name().c_str(), reason);
          return finish(false, reason);
        }
        last_progress_ = moved;
        stall_time_ = now;
      }
      publish(-exit_backoff_speed_, 0.0);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRestServoSettle:
      publishZero();
      if (secondsSince(phase_start_) >= rest_settle_)
      {
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        have_clear_ = false;
        clear_use_fixed_ = first_bump_attempt_;
        clear_since_ = now;
        last_progress_ = 0.0;
        stall_time_ = now;
        phase_ = Phase::kClearBackoff;
        phase_start_ = now;
        ROS_INFO("[BumpTarget:%s] frame at %.1f deg; reverse until capture "
                 "range has no block (max %.3f m at %.3f m/s); first bump=%d, "
                 "fixed clear backoff %.3f m",
                 name().c_str(), rest_angle_deg_, clear_backoff_max_,
                 clear_backoff_speed_, first_bump_attempt_ ? 1 : 0,
                 clear_fixed_backoff_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kClearBackoff:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during clear backoff");
      }
      const double moved = movedSince(move_x0_, move_y0_);

      bool gate_ok = false;
      bool clear = false;
      int in_frame = -1;
      std::string gate_state = "unavailable";
      if (!clear_use_fixed_ && world_->frameGateFresh(feedback_timeout_))
      {
        const FrameGateInfo& gate = world_->frameGate();
        if (gate.received && gate.valid && gate.frame_known)
        {
          gate_ok = true;
          in_frame = static_cast<int>(gate.inside_target_count) +
                     static_cast<int>(gate.partial_target_count) +
                     static_cast<int>(gate.inside_other_count);
          clear = (in_frame == 0);
          gate_state = gate.state;
        }
      }

      if (!clear_use_fixed_ && gate_ok)
      {
        if (clear)
        {
          if (!have_clear_)
          {
            have_clear_ = true;
            clear_since_ = now;
          }
          if (secondsSince(clear_since_) >= clear_dwell_)
          {
            char reason[96];
            std::snprintf(reason, sizeof(reason),
                          "capture range clear after backing %.3f m", moved);
            return finish(true, reason);
          }
        }
        else
        {
          have_clear_ = false;
          clear_use_fixed_ = true;
          ROS_INFO("[BumpTarget:%s] capture range still has block after bump "
                   "(in_frame=%d state=%s); ignore frame gate, reverse fixed "
                   "%.3f m", name().c_str(), in_frame, gate_state.c_str(),
                   clear_fixed_backoff_);
        }
      }

      if (clear_use_fixed_)
      {
        if (moved >= clear_fixed_backoff_)
        {
          char reason[128];
          std::snprintf(reason, sizeof(reason),
                        "fixed clear backoff %.3f m complete after bump",
                        moved);
          return finish(true, reason);
        }
      }
      else if (moved >= clear_backoff_max_)
      {
        char reason[128];
        std::snprintf(reason, sizeof(reason),
                      "max clear backoff %.3f m reached, capture in_frame=%d "
                      "state=%s", moved, in_frame, gate_state.c_str());
        return finish(false, reason);
      }

      if (secondsSince(stall_time_) >= kBumpStallWindow)
      {
        const double delta = moved - last_progress_;
        if (delta < kBumpStallProgress)
        {
          char reason[160];
          std::snprintf(reason, sizeof(reason),
                        "clear backoff stalled at %.3f m (progress %.3f m in "
                        "%.2f s, in_frame=%d state=%s)", moved, delta,
                        kBumpStallWindow, in_frame, gate_state.c_str());
          ROS_WARN("[BumpTarget:%s] %s", name().c_str(), reason);
          return finish(false, reason);
        }
        last_progress_ = moved;
        stall_time_ = now;
      }

      publish(-clear_backoff_speed_, 0.0);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        if (clear_use_fixed_)
        {
          ROS_INFO("[BumpTarget:%s] fixed clear backoff: backed %.3f / %.3f m "
                   "(frame gate ignored)", name().c_str(), moved,
                   clear_fixed_backoff_);
        }
        else
        {
          ROS_INFO("[BumpTarget:%s] clearing capture range: backed %.3f / %.3f "
                   "m in_frame=%d state=%s clear=%d", name().c_str(), moved,
                   clear_backoff_max_, in_frame, gate_state.c_str(),
                   clear ? 1 : 0);
        }
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void BumpTarget::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[BumpTarget:%s] halted in phase %d after %.2f s",
             name().c_str(), static_cast<int>(phase_),
             secondsSince(start_time_));
  }
  phase_ = Phase::kDone;
}

void BumpTarget::publish(double vx, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void BumpTarget::publishZero()
{
  publish(0.0, 0.0);
}

void BumpTarget::sendServo(double angle_deg)
{
  rescue_control::ServoCommand msg;
  msg.id = servo_id_;
  msg.angle_deg = angle_deg;
  servo_pub_->publish(msg);
}

double BumpTarget::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

BT::NodeStatus BumpTarget::finish(bool success, const std::string& reason)
{
  publishZero();
  setOutput("bumped_distance", bumped_m_);
  if (success)
  {
    ROS_INFO("[BumpTarget:%s] success: %s (%.2f s, bumped %.3f m)",
             name().c_str(), reason.c_str(), secondsSince(start_time_),
             bumped_m_);
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }
  ROS_WARN("[BumpTarget:%s] failed: %s (%.2f s)", name().c_str(),
           reason.c_str(), secondsSince(start_time_));
  phase_ = Phase::kDone;
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
