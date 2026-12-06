#include <rescue_control/bt_nodes/capture_search.h>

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

AdaptiveCaptureSearch::AdaptiveCaptureSearch(
    const std::string& name, const BT::NodeConfig& config,
    ros::Publisher* cmd_vel_pub, ros::Publisher* servo_pub,
    const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
  , servo_pub_(servo_pub)
  , world_(world)
{}

BT::PortsList AdaptiveCaptureSearch::providedPorts()
{
  return { BT::InputPort<double>("feedback_timeout", 0.4,
                                 "max accepted frame gate feedback age, s"),
           BT::InputPort<double>("wait_timeout", 3.0,
                                 "max wait for the first frame gate feedback, s"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s"),
           BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<double>("hold_angle_deg", 135.0,
                                 "normal frame angle, deg"),
           BT::InputPort<double>("hold_settle", 0.3,
                                 "settle after hold command, s"),
           BT::InputPort<double>("micro_speed", 0.04,
                                 "micro-adjust speed, m/s"),
           BT::InputPort<double>("micro_step_distance", 0.02,
                                 "micro-adjust distance per step, m"),
           BT::InputPort<int>("micro_max_steps", 3,
                              "max micro-adjust steps"),
           BT::InputPort<double>("micro_settle", 0.3,
                                 "settle after a micro step, s"),
           BT::InputPort<double>("suitable_dwell", 0.2,
                                 "suitable confirmation window, s"),
           BT::InputPort<int>("confirm_min_hits", 2,
                              "min suitable samples inside the confirmation window"),
           BT::InputPort<double>("push_speed", 0.12,
                                 "forward push speed during scatter, m/s"),
           BT::InputPort<double>("push_distance", 0.06,
                                 "forward push distance during scatter, m"),
           BT::InputPort<double>("push_settle", 0.2,
                                 "settle after push, s"),
           BT::InputPort<double>("backoff_speed", 0.10,
                                 "backoff speed at the start of a scatter cycle, m/s"),
           BT::InputPort<double>("backoff_distance", 0.10,
                                 "backoff distance at the start of a scatter cycle, m"),
           BT::InputPort<double>("backoff_settle", 0.2,
                                 "settle after backoff, s"),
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
           BT::InputPort<int>("max_cycles", 3,
                              "max backoff+scatter cycles"),
           BT::InputPort<double>("timeout", 30.0,
                                 "overall search timeout, s") };
}

BT::NodeStatus AdaptiveCaptureSearch::onStart()
{
  auto need = [this](const char* key, auto& out) {
    if (!getInput(key, out))
    {
      ROS_ERROR("[CaptureSearch:%s] missing input port: %s", name().c_str(),
                key);
      return false;
    }
    return true;
  };

  if (!need("feedback_timeout", feedback_timeout_) ||
      !need("wait_timeout", wait_timeout_) ||
      !need("odom_timeout", odom_timeout_) ||
      !need("servo_id", servo_id_) ||
      !need("hold_angle_deg", hold_angle_deg_) ||
      !need("hold_settle", hold_settle_) ||
      !need("micro_speed", micro_speed_) ||
      !need("micro_step_distance", micro_step_distance_) ||
      !need("micro_max_steps", micro_max_steps_) ||
      !need("micro_settle", micro_settle_) ||
      !need("suitable_dwell", suitable_dwell_) ||
      !need("confirm_min_hits", confirm_min_hits_) ||
      !need("push_speed", push_speed_) ||
      !need("push_distance", push_distance_) ||
      !need("push_settle", push_settle_) ||
      !need("backoff_speed", backoff_speed_) ||
      !need("backoff_distance", backoff_distance_) ||
      !need("backoff_settle", backoff_settle_) ||
      !need("scatter_mid_angle_deg", scatter_mid_angle_deg_) ||
      !need("scatter_mid_settle", scatter_mid_settle_) ||
      !need("scatter_turn_deg", scatter_turn_deg_) ||
      !need("scatter_turn_wz", scatter_turn_wz_) ||
      !need("scatter_turn_dir", scatter_turn_dir_) ||
      !need("scatter_turn_timeout", scatter_turn_timeout_) ||
      !need("scatter_rest_angle_deg", scatter_rest_angle_deg_) ||
      !need("scatter_rest_settle", scatter_rest_settle_) ||
      !need("max_cycles", max_cycles_) ||
      !need("timeout", timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(feedback_timeout_) || !std::isfinite(wait_timeout_) ||
      !std::isfinite(odom_timeout_) || !std::isfinite(hold_angle_deg_) ||
      !std::isfinite(hold_settle_) || !std::isfinite(micro_speed_) ||
      !std::isfinite(micro_step_distance_) || !std::isfinite(micro_settle_) ||
      !std::isfinite(suitable_dwell_) ||
      !std::isfinite(push_speed_) || !std::isfinite(push_distance_) ||
      !std::isfinite(push_settle_) || !std::isfinite(backoff_speed_) ||
      !std::isfinite(backoff_distance_) || !std::isfinite(backoff_settle_) ||
      !std::isfinite(scatter_mid_angle_deg_) ||
      !std::isfinite(scatter_mid_settle_) ||
      !std::isfinite(scatter_turn_deg_) ||
      !std::isfinite(scatter_turn_wz_) ||
      !std::isfinite(scatter_turn_timeout_) ||
      !std::isfinite(scatter_rest_angle_deg_) ||
      !std::isfinite(scatter_rest_settle_) ||
      !std::isfinite(timeout_) || micro_speed_ <= 0.0 ||
      micro_step_distance_ <= 0.0 || push_speed_ <= 0.0 ||
      push_distance_ <= 0.0 || backoff_speed_ <= 0.0 ||
      backoff_distance_ < 0.0 || scatter_turn_deg_ <= 0.0 ||
      scatter_turn_wz_ <= 0.0 || timeout_ <= 0.0)
  {
    ROS_ERROR("[CaptureSearch:%s] invalid parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  if (servo_id_ != 1 && servo_id_ != 2)
  {
    ROS_WARN("[CaptureSearch:%s] invalid servo_id %d, using 2", name().c_str(),
             servo_id_);
    servo_id_ = 2;
  }
  if (micro_max_steps_ < 0)
  {
    micro_max_steps_ = 0;
  }
  if (max_cycles_ < 1)
  {
    max_cycles_ = 1;
  }
  if (confirm_min_hits_ < 1)
  {
    ROS_WARN("[CaptureSearch:%s] invalid confirm_min_hits %d, using 1",
             name().c_str(), confirm_min_hits_);
    confirm_min_hits_ = 1;
  }
  if (suitable_dwell_ < 0.05)
  {
    ROS_WARN("[CaptureSearch:%s] suitable_dwell %.2f too short, using 0.05",
             name().c_str(), suitable_dwell_);
    suitable_dwell_ = 0.05;
  }
  if (scatter_mid_angle_deg_ < 0.0 || scatter_mid_angle_deg_ > 270.0)
  {
    ROS_WARN("[CaptureSearch:%s] invalid scatter_mid_angle_deg %.1f, using 155",
             name().c_str(), scatter_mid_angle_deg_);
    scatter_mid_angle_deg_ = 155.0;
  }
  if (scatter_mid_settle_ < 0.0)
  {
    scatter_mid_settle_ = 0.5;
  }
  if (scatter_turn_deg_ <= 0.0 || scatter_turn_deg_ > 720.0)
  {
    ROS_WARN("[CaptureSearch:%s] invalid scatter_turn_deg %.1f, using 360",
             name().c_str(), scatter_turn_deg_);
    scatter_turn_deg_ = 360.0;
  }
  if (scatter_turn_wz_ <= 0.0)
  {
    ROS_WARN("[CaptureSearch:%s] invalid scatter_turn_wz %.2f, using 1.0",
             name().c_str(), scatter_turn_wz_);
    scatter_turn_wz_ = 1.0;
  }
  if (scatter_turn_dir_ != 1 && scatter_turn_dir_ != -1)
  {
    ROS_WARN("[CaptureSearch:%s] invalid scatter_turn_dir %d, using +1",
             name().c_str(), scatter_turn_dir_);
    scatter_turn_dir_ = 1;
  }
  if (scatter_turn_timeout_ <= 0.0)
  {
    scatter_turn_timeout_ = 8.0;
  }
  if (scatter_rest_angle_deg_ < 0.0 || scatter_rest_angle_deg_ > 270.0)
  {
    scatter_rest_angle_deg_ = 135.0;
  }
  if (scatter_rest_settle_ < 0.0)
  {
    scatter_rest_settle_ = 0.5;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  last_log_ = now;
  micro_steps_ = 0;
  cycles_ = 0;
  saw_feedback_ = false;
  allow_suitable_ = true;
  confirm_hits_ = 0;
  confirm_have_rx_ = false;
  confirm_rejected_ = false;
  phase_ = Phase::kHoldServo;
  publishZero();
  sendServo(hold_angle_deg_);
  servo_settle_start_ = now;

  ROS_INFO("[CaptureSearch:%s] params: servo=%d hold=%.1f deg/%.2f s "
           "micro(speed=%.3f step=%.3f max=%d settle=%.2f) "
           "confirm(window=%.2f s hits>=%d) "
           "scatter(backoff=%.3f m at %.3f m/s settle=%.2f, frame=%.1f deg "
           "settle=%.2f, push=%.3f m at %.3f m/s settle=%.2f, "
           "spin=%.1f deg at %.2f rad/s dir=%d timeout=%.1f s, "
           "rest=%.1f deg settle=%.2f) max_cycles=%d timeout=%.1f s",
           name().c_str(), servo_id_, hold_angle_deg_, hold_settle_,
           micro_speed_, micro_step_distance_, micro_max_steps_, micro_settle_,
           suitable_dwell_, confirm_min_hits_,
           backoff_distance_, backoff_speed_, backoff_settle_,
           scatter_mid_angle_deg_, scatter_mid_settle_,
           push_distance_, push_speed_, push_settle_,
           scatter_turn_deg_, scatter_turn_wz_, scatter_turn_dir_,
           scatter_turn_timeout_, scatter_rest_angle_deg_,
           scatter_rest_settle_, max_cycles_, timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AdaptiveCaptureSearch::onRunning()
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

  const bool fresh = world_->frameGateFresh(feedback_timeout_);
  const FrameGateInfo& gate = world_->frameGate();

  switch (phase_)
  {
    case Phase::kHoldServo:
      publishZero();
      if (secondsSince(servo_settle_start_) >= hold_settle_)
      {
        phase_ = Phase::kWaitFeedback;
        wait_start_ = now;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kWaitFeedback:
      publishZero();
      if (fresh)
      {
        saw_feedback_ = true;
        phase_ = Phase::kCheck;
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(wait_start_) > wait_timeout_)
      {
        return finish(false, "no frame gate feedback");
      }
      if (secondsSince(last_log_) >= 1.0)
      {
        last_log_ = now;
        ROS_WARN("[CaptureSearch:%s] waiting for frame gate feedback (%.1f s)",
                 name().c_str(), secondsSince(wait_start_));
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kCheck:
    {
      if (!fresh)
      {
        return finish(false, "frame gate feedback stale");
      }

      std::string reason;
      const Decision decision = decide(gate, reason);
      if (decision == Decision::kSuitable)
      {
        publishZero();
        confirm_start_ = now;
        confirm_last_rx_ = {};
        confirm_have_rx_ = false;
        confirm_hits_ = 0;
        confirm_rejected_ = false;
        phase_ = Phase::kConfirmSuitable;
        ROS_INFO("[CaptureSearch:%s] suitable seen; confirm %.2f s with at "
                 "least %d hits and no second target", name().c_str(),
                 suitable_dwell_, confirm_min_hits_);
        return BT::NodeStatus::RUNNING;
      }
      if (decision == Decision::kWait)
      {
        publishZero();
        if (secondsSince(last_log_) >= 1.0)
        {
          last_log_ = now;
          ROS_INFO("[CaptureSearch:%s] waiting for frame gate at 135 deg "
                   "(state=%s)", name().c_str(), gate.state.c_str());
        }
        return BT::NodeStatus::RUNNING;
      }
      if (decision == Decision::kFail)
      {
        return finish(false, reason);
      }
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale");
      }

      if (decision == Decision::kMicro)
      {
        dir_x_ = gate.adjust_vx;
        dir_y_ = gate.adjust_vy;
        const double norm = std::hypot(dir_x_, dir_y_);
        if (norm < 0.2)
        {
          return finish(false, "micro-adjust direction unavailable");
        }
        dir_x_ /= norm;
        dir_y_ /= norm;
        ++micro_steps_;
        allow_suitable_ = true;
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        phase_ = Phase::kMicroMove;
        ROS_INFO("[CaptureSearch:%s] micro step #%d: state=%s inside=%d "
                 "partial=%d other=%d gap=%+.3f dir=(%.2f, %.2f)",
                 name().c_str(), micro_steps_, gate.state.c_str(),
                 static_cast<int>(gate.inside_target_count),
                 static_cast<int>(gate.partial_target_count),
                 static_cast<int>(gate.inside_other_count), gate.pair_gap,
                 dir_x_, dir_y_);
        return BT::NodeStatus::RUNNING;
      }

      ++cycles_;
      allow_suitable_ = true;
      move_x0_ = world_->odom().x;
      move_y0_ = world_->odom().y;
      phase_ = Phase::kScatterBackoff;
      ROS_INFO("[CaptureSearch:%s] cycle #%d: state=%s inside=%d partial=%d "
               "other=%d forbidden=%d; backoff %.3f m, then frame %.1f deg, "
               "push %.3f m, spin %.1f deg, frame back to %.1f deg",
               name().c_str(), cycles_, gate.state.c_str(),
               static_cast<int>(gate.inside_target_count),
               static_cast<int>(gate.partial_target_count),
               static_cast<int>(gate.inside_other_count),
               gate.forbidden_blocked ? 1 : 0, backoff_distance_,
               scatter_mid_angle_deg_, push_distance_, scatter_turn_deg_,
               scatter_rest_angle_deg_);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kMicroMove:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during micro move");
      }
      if (fresh && gate.valid && gate.suitable)
      {
        publishZero();
        confirm_start_ = now;
        confirm_last_rx_ = {};
        confirm_have_rx_ = false;
        confirm_hits_ = 0;
        confirm_rejected_ = false;
        phase_ = Phase::kConfirmSuitable;
        ROS_INFO("[CaptureSearch:%s] suitable during micro move; stop and "
                 "confirm %.2f s", name().c_str(), suitable_dwell_);
        return BT::NodeStatus::RUNNING;
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= micro_step_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kMicroSettle;
        ROS_INFO("[CaptureSearch:%s] micro step done: %.3f / %.3f m",
                 name().c_str(), moved, micro_step_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(micro_speed_ * dir_x_, micro_speed_ * dir_y_);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[CaptureSearch:%s] micro moving %.3f / %.3f m, cmd=(%.3f, "
                 "%.3f)", name().c_str(), moved, micro_step_distance_,
                 micro_speed_ * dir_x_, micro_speed_ * dir_y_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kMicroSettle:
      publishZero();
      if (secondsSince(phase_start_) >= micro_settle_)
      {
        phase_ = Phase::kCheck;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kConfirmSuitable:
    {
      publishZero();
      if (!fresh)
      {
        return finish(false, "frame gate stale while confirming suitable");
      }

      if (gate.valid && (!confirm_have_rx_ ||
                         gate.last_rx != confirm_last_rx_))
      {
        confirm_have_rx_ = true;
        confirm_last_rx_ = gate.last_rx;
        const int in_frame = static_cast<int>(gate.inside_target_count) +
                             static_cast<int>(gate.partial_target_count);
        if (in_frame >= 2 || gate.inside_other_count > 0 ||
            gate.forbidden_blocked)
        {
          ROS_WARN("[CaptureSearch:%s] suitable rejected: in_frame=%d "
                   "(inside=%d partial=%d) other=%d forbidden=%d; continue "
                   "search", name().c_str(), in_frame,
                   static_cast<int>(gate.inside_target_count),
                   static_cast<int>(gate.partial_target_count),
                   static_cast<int>(gate.inside_other_count),
                   gate.forbidden_blocked ? 1 : 0);
          confirm_rejected_ = true;
          allow_suitable_ = false;
          phase_ = Phase::kCheck;
          return BT::NodeStatus::RUNNING;
        }
        if (gate.suitable)
        {
          ++confirm_hits_;
        }
      }

      if (secondsSince(confirm_start_) >= suitable_dwell_)
      {
        if (confirm_hits_ >= confirm_min_hits_)
        {
          char reason[96];
          std::snprintf(reason, sizeof(reason),
                        "suitable confirmed: %d hits in %.2f s", confirm_hits_,
                        secondsSince(confirm_start_));
          return finish(true, reason);
        }
        ROS_INFO("[CaptureSearch:%s] only %d/%d suitable hits in %.2f s; "
                 "continue search", name().c_str(), confirm_hits_,
                 confirm_min_hits_, secondsSince(confirm_start_));
        allow_suitable_ = false;
        phase_ = Phase::kCheck;
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kScatterBackoff:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during scatter backoff");
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= backoff_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kScatterBackoffSettle;
        ROS_INFO("[CaptureSearch:%s] scatter backoff done: %.3f / %.3f m",
                 name().c_str(), moved, backoff_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(-backoff_speed_, 0.0);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kScatterBackoffSettle:
      publishZero();
      if (secondsSince(phase_start_) >= backoff_settle_)
      {
        sendServo(scatter_mid_angle_deg_);
        servo_settle_start_ = now;
        phase_ = Phase::kScatterMidSettle;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kScatterMidSettle:
      publishZero();
      if (secondsSince(servo_settle_start_) >= scatter_mid_settle_)
      {
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        phase_ = Phase::kPush;
        ROS_INFO("[CaptureSearch:%s] frame lowered to %.1f deg; push %.3f m "
                 "at %.3f m/s", name().c_str(), scatter_mid_angle_deg_,
                 push_distance_, push_speed_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during push");
      }
      if (fresh && gate.valid && gate.suitable)
      {
        publishZero();
        confirm_start_ = now;
        confirm_last_rx_ = {};
        confirm_have_rx_ = false;
        confirm_hits_ = 0;
        confirm_rejected_ = false;
        phase_ = Phase::kConfirmSuitable;
        ROS_INFO("[CaptureSearch:%s] suitable during push; stop and confirm "
                 "%.2f s", name().c_str(), suitable_dwell_);
        return BT::NodeStatus::RUNNING;
      }
      if (fresh && gate.valid && gate.separable)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kMicroSettle;
        ROS_INFO("[CaptureSearch:%s] separable during push; stop and "
                 "re-evaluate (inside=%d partial=%d gap=%+.3f)",
                 name().c_str(),
                 static_cast<int>(gate.inside_target_count),
                 static_cast<int>(gate.partial_target_count), gate.pair_gap);
        return BT::NodeStatus::RUNNING;
      }
      const double moved = movedSince(move_x0_, move_y0_);
      if (moved >= push_distance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kPushSettle;
        ROS_INFO("[CaptureSearch:%s] push done: %.3f / %.3f m", name().c_str(),
                 moved, push_distance_);
        return BT::NodeStatus::RUNNING;
      }
      publish(push_speed_, 0.0);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPushSettle:
      publishZero();
      if (secondsSince(phase_start_) >= push_settle_)
      {
        spin_last_yaw_ = world_->odom().yaw;
        spin_accum_rad_ = 0.0;
        spin_start_time_ = now;
        phase_ = Phase::kScatterSpin;
        ROS_INFO("[CaptureSearch:%s] spin %.1f deg in place at %.2f rad/s",
                 name().c_str(), scatter_turn_deg_, scatter_turn_wz_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kScatterSpin:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return finish(false, "odometry stale during scatter spin");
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
        sendServo(scatter_rest_angle_deg_);
        servo_settle_start_ = now;
        phase_ = Phase::kScatterRestSettle;
        ROS_INFO("[CaptureSearch:%s] scatter spin done: %.1f deg in %.2f s; "
                 "frame -> %.1f deg", name().c_str(),
                 spin_accum_rad_ * 180.0 / M_PI,
                 secondsSince(spin_start_time_), scatter_rest_angle_deg_);
        return BT::NodeStatus::RUNNING;
      }

      if (secondsSince(spin_start_time_) >= scatter_turn_timeout_)
      {
        char reason[96];
        std::snprintf(reason, sizeof(reason),
                      "scatter spin timeout at %.1f deg",
                      spin_accum_rad_ * 180.0 / M_PI);
        return finish(false, reason);
      }

      publish(0.0, 0.0, scatter_turn_dir_ * scatter_turn_wz_);
      if (secondsSince(last_log_) >= 0.2)
      {
        last_log_ = now;
        ROS_INFO("[CaptureSearch:%s] scatter spin %.1f / %.1f deg, cmd wz=%.3f",
                 name().c_str(), spin_accum_rad_ * 180.0 / M_PI,
                 scatter_turn_deg_, scatter_turn_dir_ * scatter_turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kScatterRestSettle:
      publishZero();
      if (secondsSince(servo_settle_start_) >= scatter_rest_settle_)
      {
        phase_ = Phase::kCheck;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void AdaptiveCaptureSearch::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[CaptureSearch:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void AdaptiveCaptureSearch::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  cmd_vel_pub_->publish(msg);
}

void AdaptiveCaptureSearch::publishZero()
{
  publish(0.0, 0.0);
}

void AdaptiveCaptureSearch::sendServo(double angle_deg)
{
  rescue_control::ServoCommand msg;
  msg.id = static_cast<uint8_t>(servo_id_);
  msg.angle_deg = static_cast<float>(angle_deg);
  servo_pub_->publish(msg);
  ROS_INFO("[CaptureSearch:%s] command servo %d -> %.1f deg", name().c_str(),
           servo_id_, angle_deg);
}

double AdaptiveCaptureSearch::movedSince(double x0, double y0) const
{
  const OdomInfo& odom = world_->odom();
  return std::hypot(odom.x - x0, odom.y - y0);
}

BT::NodeStatus AdaptiveCaptureSearch::finish(bool success,
                                             const std::string& reason)
{
  publishZero();
  phase_ = Phase::kDone;
  if (success)
  {
    ROS_INFO("[CaptureSearch:%s] success: %s (micro=%d cycles=%d)",
             name().c_str(), reason.c_str(), micro_steps_, cycles_);
    return BT::NodeStatus::SUCCESS;
  }
  ROS_WARN("[CaptureSearch:%s] failure: %s (micro=%d cycles=%d)",
           name().c_str(), reason.c_str(), micro_steps_, cycles_);
  return BT::NodeStatus::FAILURE;
}

AdaptiveCaptureSearch::Decision AdaptiveCaptureSearch::decide(
    const FrameGateInfo& gate, std::string& reason) const
{
  if (!gate.valid)
  {
    if (gate.state == "not_135" || gate.state == "servo_unknown" ||
        gate.state == "servo_settling")
    {
      reason = "waiting for frame gate at 135 deg";
      return Decision::kWait;
    }
    reason = "frame gate invalid";
    return Decision::kFail;
  }
  if (!gate.frame_known)
  {
    reason = "frame polygon not calibrated";
    return Decision::kFail;
  }
  if (gate.forbidden_blocked)
  {
    reason = "danger block intersects frame";
    return Decision::kFail;
  }
  if (gate.suitable && allow_suitable_)
  {
    return Decision::kSuitable;
  }
  if (gate.separable && micro_steps_ < micro_max_steps_)
  {
    return Decision::kMicro;
  }
  if (cycles_ < max_cycles_)
  {
    return Decision::kScatter;
  }
  reason = "capture search exhausted";
  return Decision::kFail;
}

}  // namespace rescue_control
