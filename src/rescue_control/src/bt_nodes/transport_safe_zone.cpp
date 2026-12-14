#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/transport_safe_zone.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/ServoCommand.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
// 末端对位的最小速度：低于这个值三轮底盘可能克服不了静摩擦，
// 会在离目标几厘米处停住，最后被 align_timeout 判失败。
constexpr double kMinApproachSpeed = 0.05;  // m/s
// 135° 推入前的近端对中（复用 /decision/fine_align_feedback）。
constexpr double kFineFeedbackTimeout = 0.3;  // s，反馈新鲜度
constexpr double kFineWaitTimeout = 2.0;      // s，完全没有反馈就失败
constexpr double kFineAlignTimeout = 4.0;     // s，对中总超时；超时仍有反馈则告警并推进
constexpr double kFineMaxSpeed = 0.08;        // m/s，对中平移限速
constexpr double kFineMaxWz = 0.30;           // rad/s，对中转向限速
constexpr double kFineMinConfidence = 0.30;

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

TransportToSafeZone::TransportToSafeZone(const std::string& name,
                                         const BT::NodeConfig& config,
                                         ros::Publisher* cmd_vel_pub,
                                         ros::Publisher* servo_pub,
                                         const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , cmd_vel_pub_(cmd_vel_pub)
  , servo_pub_(servo_pub)
  , world_(world)
{}

BT::PortsList TransportToSafeZone::providedPorts()
{
  return { BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<int>("target_class", 0,
                              "captured block class: 0 material, 2 core, "
                              "3 casualty"),
           BT::InputPort<double>("stage_distance", 0.38,
                                 "distance from the safe-zone entrance to the "
                                 "staging point, m"),
           BT::InputPort<double>("push_distance", 0.35,
                                 "forward push distance from the staging point, m"),
           BT::InputPort<double>("sub_area_offset", 0.22,
                                 "lateral offset of the supply/injured half-area "
                                 "from the center line, m"),
           BT::InputPort<double>("zone_margin", 0.10,
                                 "own safe-zone AABB expansion for filtering, m"),
           BT::InputPort<double>("map_rotation_deg", 0.0,
                                 "extra CCW rotation of the planned route in "
                                 "the map frame, deg"),
           BT::InputPort<double>("pre_push_distance", 0.12,
                                 "pre-push distance before lifting, m"),
           BT::InputPort<double>("pre_push_speed", 0.08,
                                 "pre-push speed, m/s"),
           BT::InputPort<double>("transport_speed", 0.30,
                                 "max translation speed during transport, m/s"),
           BT::InputPort<double>("transport_pos_gain", 1.5,
                                 "position error to velocity gain, 1/s"),
           BT::InputPort<double>("transport_yaw_gain", 2.0,
                                 "yaw error to angular velocity gain, 1/s"),
           BT::InputPort<double>("transport_max_wz", 0.8,
                                 "angular velocity clamp while transporting, rad/s"),
           BT::InputPort<double>("slow_radius", 0.15,
                                 "position error below which translation slows, m"),
           BT::InputPort<double>("pos_tol", 0.03,
                                 "staging position tolerance, m"),
           BT::InputPort<double>("yaw_tol_deg", 3.0,
                                 "staging yaw tolerance, deg"),
           BT::InputPort<double>("align_timeout", 12.0,
                                 "staging pose timeout, s"),
           BT::InputPort<double>("align_dwell", 0.2,
                                 "pose must stay in tolerance this long, s"),
           BT::InputPort<double>("pose_settle", 0.3,
                                 "zero-speed settle after staging, s"),
           BT::InputPort<double>("lift_settle", 0.5,
                                 "settle after transport command, s"),
           BT::InputPort<double>("transport_angle_deg", 145.0,
                                 "servo angle while transporting, degrees"),
           BT::InputPort<double>("push_angle_deg", 135.0,
                                 "servo angle for the final push, deg"),
           BT::InputPort<double>("push_speed", 0.12,
                                 "final push speed, m/s"),
           BT::InputPort<double>("push_timeout", 8.0,
                                 "final push timeout, s"),
           BT::InputPort<double>("push_servo_settle", 0.5,
                                 "settle after servo push angle, s"),
           BT::InputPort<double>("push_settle", 0.2,
                                 "zero-speed settle after push, s"),
           BT::InputPort<double>("stall_window", 1.0,
                                 "push progress check window, s"),
           BT::InputPort<double>("stall_min_progress", 0.01,
                                 "minimum progress per stall window, m"),
           BT::InputPort<double>("handoff_distance", 0.45,
                                 "reverse distance before handing back to flow2, m"),
           BT::InputPort<double>("handoff_speed", 0.15,
                                 "handoff reverse speed, m/s"),
           BT::InputPort<double>("handoff_settle", 0.2,
                                 "settle after handoff reverse, s"),
           BT::InputPort<bool>("return_to_center", false,
                               "return toward the field center after handoff"),
           BT::InputPort<double>("center_return_offset", 0.35,
                                 "stop this far from center on our side, m"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s"),
           BT::InputPort<double>("timeout", 40.0,
                                 "overall transport timeout, s"),
           BT::OutputPort<bool>("zone_valid",
                                "true once the own safe-zone rectangle is known"),
           BT::OutputPort<bool>("delivery_push_complete",
                                "first delivery reached its push distance"),
           BT::OutputPort<double>("zone_x_min", "own safe-zone map x min"),
           BT::OutputPort<double>("zone_x_max", "own safe-zone map x max"),
           BT::OutputPort<double>("zone_y_min", "own safe-zone map y min"),
           BT::OutputPort<double>("zone_y_max", "own safe-zone map y max") };
}

BT::NodeStatus TransportToSafeZone::onStart()
{
  if (delivery_committed_)
  {
    if (phase_ == Phase::kDone)
    {
      return BT::NodeStatus::SUCCESS;
    }
    // 主树守卫暂停后，同一个首轮实例从已完成投放的阶段继续。
    restartCompletion(std::chrono::steady_clock::now());
    return BT::NodeStatus::RUNNING;
  }

  auto need = [this](const char* key, auto& out) {
    if (!getInput(key, out))
    {
      ROS_ERROR("[TransportToSafeZone:%s] missing input port: %s",
                name().c_str(), key);
      return false;
    }
    return true;
  };

  if (!need("servo_id", servo_id_) ||
      !need("target_class", target_class_) ||
      !need("stage_distance", stage_distance_) ||
      !need("push_distance", push_distance_) ||
      !need("sub_area_offset", sub_area_offset_) ||
      !need("zone_margin", zone_margin_) ||
      !need("map_rotation_deg", map_rotation_deg_) ||
      !need("pre_push_distance", pre_push_distance_) ||
      !need("pre_push_speed", pre_push_speed_) ||
      !need("transport_speed", transport_speed_) ||
      !need("transport_pos_gain", transport_pos_gain_) ||
      !need("transport_yaw_gain", transport_yaw_gain_) ||
      !need("transport_max_wz", transport_max_wz_) ||
      !need("slow_radius", slow_radius_) ||
      !need("pos_tol", pos_tol_) ||
      !need("yaw_tol_deg", yaw_tol_deg_) ||
      !need("align_timeout", align_timeout_) ||
      !need("align_dwell", align_dwell_) ||
      !need("pose_settle", pose_settle_) ||
      !need("lift_settle", lift_settle_) ||
      !need("transport_angle_deg", transport_angle_deg_) ||
      !need("push_angle_deg", push_angle_deg_) ||
      !need("push_speed", push_speed_) ||
      !need("push_timeout", push_timeout_) ||
      !need("push_servo_settle", push_servo_settle_) ||
      !need("push_settle", push_settle_) ||
      !need("stall_window", stall_window_) ||
      !need("stall_min_progress", stall_min_progress_) ||
      !need("handoff_distance", handoff_distance_) ||
      !need("handoff_speed", handoff_speed_) ||
      !need("handoff_settle", handoff_settle_) ||
      !need("return_to_center", return_to_center_) ||
      !need("center_return_offset", center_return_offset_) ||
      !need("odom_timeout", odom_timeout_) ||
      !need("timeout", timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  const bool valid =
      std::isfinite(stage_distance_) && std::isfinite(push_distance_) &&
      std::isfinite(sub_area_offset_) && std::isfinite(zone_margin_) &&
      std::isfinite(map_rotation_deg_) &&
      std::isfinite(pre_push_distance_) &&
      std::isfinite(pre_push_speed_) && std::isfinite(transport_speed_) &&
      std::isfinite(transport_pos_gain_) &&
      std::isfinite(transport_yaw_gain_) &&
      std::isfinite(transport_max_wz_) && std::isfinite(slow_radius_) &&
      std::isfinite(pos_tol_) && std::isfinite(yaw_tol_deg_) &&
      std::isfinite(align_timeout_) &&
      std::isfinite(align_dwell_) && std::isfinite(pose_settle_) &&
      std::isfinite(lift_settle_) && std::isfinite(push_angle_deg_) &&
      std::isfinite(push_speed_) && std::isfinite(push_timeout_) &&
      std::isfinite(push_servo_settle_) && std::isfinite(push_settle_) &&
      std::isfinite(stall_window_) && std::isfinite(stall_min_progress_) &&
      std::isfinite(handoff_distance_) && std::isfinite(handoff_speed_) &&
      std::isfinite(handoff_settle_) && std::isfinite(odom_timeout_) &&
      std::isfinite(timeout_) && stage_distance_ > 0.0 &&
      push_distance_ > 0.0 && sub_area_offset_ >= 0.0 &&
      sub_area_offset_ <= 0.30 && zone_margin_ >= 0.0 &&
      pre_push_distance_ >= 0.0 && pre_push_speed_ > 0.0 &&
      transport_speed_ > 0.0 && transport_pos_gain_ > 0.0 &&
      transport_yaw_gain_ > 0.0 && transport_max_wz_ > 0.0 &&
      slow_radius_ > 0.0 && pos_tol_ > 0.0 && yaw_tol_deg_ > 0.0 &&
      yaw_tol_deg_ < 90.0 &&
      align_timeout_ > 0.0 && align_dwell_ >= 0.0 && pose_settle_ >= 0.0 &&
      lift_settle_ >= 0.0 && push_speed_ > 0.0 && push_timeout_ > 0.0 &&
      push_servo_settle_ >= 0.0 && push_settle_ >= 0.0 &&
      stall_window_ > 0.0 && stall_min_progress_ >= 0.0 &&
      handoff_distance_ >= 0.0 && handoff_speed_ > 0.0 &&
      handoff_settle_ >= 0.0 && odom_timeout_ > 0.0 && timeout_ > 0.0;

  if (!valid)
  {
    ROS_ERROR("[TransportToSafeZone:%s] invalid parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (!servoAngleAllowed(servo_id_, transport_angle_deg_) ||
      !servoAngleAllowed(servo_id_, push_angle_deg_))
  {
    ROS_ERROR("[%s] invalid servo id or angle for servo %d", name().c_str(), servo_id_);
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  phase_start_ = now;
  last_log_ = now;
  push_start_ = now;
  stall_time_ = now;
  stable_since_ = now;
  move_x0_ = 0.0;
  move_y0_ = 0.0;
  yaw0_ = 0.0;
  push_x0_ = 0.0;
  push_y0_ = 0.0;
  last_progress_ = 0.0;
  stable_started_ = false;
  pre_push_started_ = false;
  handoff_done_ = false;
  plan_ = SafeZonePlan();
  phase_ = Phase::kPrePush;
  publishZero();

  setOutput("zone_valid", false);

  ROS_INFO("[TransportToSafeZone:%s] params: class=%d stage=%.3f m "
           "push=%.3f m sub=%.3f m margin=%.2f rot=%.1f deg; pre-push %.3f m "
           "at %.3f m/s; transport %.3f m/s gain=(%.2f, %.2f) yaw_tol=%.1f "
           "deg; push %.2f deg at %.3f m/s; handoff %.3f m at %.3f m/s; "
           "timeout=%.1f s", name().c_str(), target_class_, stage_distance_,
           push_distance_, sub_area_offset_, zone_margin_, map_rotation_deg_,
           pre_push_distance_, pre_push_speed_, transport_speed_,
           transport_pos_gain_, transport_yaw_gain_, yaw_tol_deg_,
           push_angle_deg_, push_speed_, handoff_distance_, handoff_speed_,
           timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TransportToSafeZone::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (delivery_committed_ && !world_->odomFresh(odom_timeout_))
  {
    restartCompletion(now);
    if (secondsSince(last_log_) >= 1.0)
    {
      last_log_ = now;
      ROS_WARN("[TransportToSafeZone:%s] first push completed; waiting for "
               "odometry to finish the return", name().c_str());
    }
    return BT::NodeStatus::RUNNING;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    return fail("transport timeout");
  }

  switch (phase_)
  {
    case Phase::kPrePush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale before pre-push");
      }
      if (!pre_push_started_)
      {
        pre_push_started_ = true;
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        yaw0_ = world_->odom().yaw;
        ROS_INFO("[TransportToSafeZone:%s] pre-push %.3f m at %.3f m/s "
                 "with frame enclosed", name().c_str(), pre_push_distance_,
                 pre_push_speed_);
      }

      const double moved =
          std::hypot(world_->odom().x - move_x0_, world_->odom().y - move_y0_);
      if (moved >= pre_push_distance_)
      {
        publishZero();
        sendServo(transport_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kTransportSettle;
        ROS_INFO("[TransportToSafeZone:%s] pre-push done: %.3f / %.3f m; "
                 "frame -> %.1f deg", name().c_str(), moved,
                 pre_push_distance_, transport_angle_deg_);
        return BT::NodeStatus::RUNNING;
      }

      const double yaw_err = wrapPi(yaw0_ - world_->odom().yaw);
      const double wz = std::clamp(transport_yaw_gain_ * yaw_err,
                                   -transport_max_wz_, transport_max_wz_);
      publish(pre_push_speed_, 0.0, wz);
      if (secondsSince(last_log_) >= 0.5)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pre-pushing %.3f / %.3f m",
                 name().c_str(), moved, pre_push_distance_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kTransportSettle:
      publishZero();
      if (secondsSince(phase_start_) >= lift_settle_)
      {
        phase_ = Phase::kPlan;
        phase_start_ = now;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPlan:
    {
      const FieldInfo& field = world_->field();
      if (!field.known)
      {
        return fail("field status unknown");
      }
      if (!world_->hasInitialYaw())
      {
        return fail("initial odometry yaw unavailable");
      }
      const double start_chassis_map_yaw = world_->initialChassisYaw();
      const auto center_return_offset = return_to_center_
          ? std::make_optional(center_return_offset_) : std::nullopt;
      plan_ = planSafeZoneRoute(field.spawn_id, field.safe_zone,
                                target_class_, stage_distance_, push_distance_,
                                sub_area_offset_, zone_margin_,
                                start_chassis_map_yaw,
                                map_rotation_deg_ * kDegToRad,
                                center_return_offset);
      if (!plan_.valid)
      {
        return fail("route invalid: " + plan_.reason);
      }
      if (!setOutput("zone_valid", true) ||
          !setOutput("zone_x_min", plan_.zone_x_min) ||
          !setOutput("zone_x_max", plan_.zone_x_max) ||
          !setOutput("zone_y_min", plan_.zone_y_min) ||
          !setOutput("zone_y_max", plan_.zone_y_max))
      {
        return fail("failed to write safe-zone outputs");
      }

      stable_started_ = false;
      phase_start_ = now;
      // 先走位置，到位后再原地转向。
      phase_ = Phase::kTranslate;
      ROS_INFO("[TransportToSafeZone:%s] plan: spawn=%u zone=%u class=%d "
               "start_chassis_yaw_map=%.1f deg rot=%.1f deg -> stage=(%.3f, "
               "%.3f) yaw=%.1f deg push_end=(%.3f, %.3f); zone rect map "
               "x[%.2f, %.2f] y[%.2f, %.2f]",
               name().c_str(), field.spawn_id, field.safe_zone,
               target_class_, start_chassis_map_yaw * 180.0 / kPi,
               map_rotation_deg_, plan_.stage.x, plan_.stage.y,
               plan_.entry_yaw_map * 180.0 / kPi, plan_.push_end.x,
               plan_.push_end.y, plan_.zone_x_min, plan_.zone_x_max,
               plan_.zone_y_min, plan_.zone_y_max);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kRotateToEntry:
    case Phase::kRotateToCenter:
    {
      const bool returning = phase_ == Phase::kRotateToCenter;
      const char* destination = returning ? "center" : "entry";
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail(std::string("odometry stale during rotation toward ") +
                    destination);
      }
      const double goal_yaw = returning ? plan_.center_return.yaw
                                        : plan_.entry_yaw_map;
      const double yaw_err = wrapPi(goal_yaw - chassisYaw());
      const double yaw_tol_rad = yaw_tol_deg_ * kDegToRad;
      if (std::fabs(yaw_err) <= yaw_tol_rad)
      {
        publishZero();
        stable_started_ = false;
        phase_start_ = now;
        phase_ = returning ? Phase::kCenterSettle : Phase::kPoseSettle;
        ROS_INFO("[TransportToSafeZone:%s] %s yaw reached: err=%+.1f deg",
                 name().c_str(), destination, yaw_err * 180.0 / kPi);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(phase_start_) >= align_timeout_)
      {
        char reason[128];
        std::snprintf(reason, sizeof(reason),
                      "rotation toward %s timed out: yaw_err=%+.1f deg",
                      destination, yaw_err * 180.0 / kPi);
        return fail(reason);
      }
      const double wz = std::clamp(transport_yaw_gain_ * yaw_err,
                                   -transport_max_wz_, transport_max_wz_);
      publish(0.0, 0.0, wz);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] rotate toward %s: yaw_err=%+.1f "
                 "deg cmd wz=%.3f", name().c_str(), destination,
                 yaw_err * 180.0 / kPi, wz);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kTranslate:
    case Phase::kReturnToCenter:
    {
      const bool returning = phase_ == Phase::kReturnToCenter;
      const char* destination = returning ? "center waypoint" : "staging point";
      const Pose2D& goal = returning ? plan_.center_return : plan_.stage;
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail(std::string("odometry stale on the way to ") + destination);
      }
      const OdomInfo& odom = world_->odom();
      const double ex = goal.x - odom.x;
      const double ey = goal.y - odom.y;
      const double dist = std::hypot(ex, ey);
      if (dist <= pos_tol_)
      {
        if (!stable_started_)
        {
          stable_started_ = true;
          stable_since_ = now;
        }
        if (secondsSince(stable_since_) >= align_dwell_)
        {
          publishZero();
          // 位置到位，转到入口朝向阶段重新计时。
          phase_start_ = now;
          phase_ = returning ? Phase::kRotateToCenter : Phase::kRotateToEntry;
          ROS_INFO("[TransportToSafeZone:%s] %s reached: "
                   "err=(%+.3f, %+.3f) m; start rotation", name().c_str(),
                   destination, ex, ey);
          return BT::NodeStatus::RUNNING;
        }
        publishZero();
        return BT::NodeStatus::RUNNING;
      }
      stable_started_ = false;

      if (secondsSince(phase_start_) >= align_timeout_)
      {
        char reason[128];
        std::snprintf(reason, sizeof(reason),
                      "translation to %s timed out: err=(%+.3f, %+.3f) m",
                      destination, ex, ey);
        return fail(reason);
      }

      const double c = std::cos(chassisYaw());
      const double s = std::sin(chassisYaw());
      const double ex_b = c * ex + s * ey;
      const double ey_b = -s * ex + c * ey;
      const double scale = std::min(1.0, dist / slow_radius_);
      // 末端保持一个能克服静摩擦的最小速度，避免最后几厘米爬不动。
      const double speed =
          std::clamp(transport_pos_gain_ * dist * scale, kMinApproachSpeed,
                     transport_speed_);
      const double ux = ex_b / std::max(dist, 1e-6);
      const double uy = ey_b / std::max(dist, 1e-6);
      const double vx =
          std::clamp(speed * ux, -transport_speed_, transport_speed_);
      const double vy =
          std::clamp(speed * uy, -transport_speed_, transport_speed_);
      // 平移到位后再单独原地转向。
      publish(vx, vy, 0.0);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] translate: err=(%+.3f, %+.3f) m "
                 "cmd=(%.3f, %.3f)", name().c_str(), ex, ey, vx, vy);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPoseSettle:
      publishZero();
      if (secondsSince(phase_start_) >= pose_settle_)
      {
        sendServo(push_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kPushArm;
        ROS_INFO("[TransportToSafeZone:%s] frame -> %.1f deg; waiting %.2f s "
                 "before push", name().c_str(), push_angle_deg_,
                 push_servo_settle_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPushArm:
      publishZero();
      if (secondsSince(phase_start_) >= push_servo_settle_)
      {
        phase_start_ = now;
        phase_ = Phase::kFineAlign;
        ROS_INFO("[TransportToSafeZone:%s] frame at %.1f deg; aligning block "
                 "to frame center before push", name().c_str(),
                 push_angle_deg_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kFineAlign:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale during push alignment");
      }
      const FineAlignInfo& feedback = world_->fineAlign();
      const bool fresh = world_->fineAlignFresh(kFineFeedbackTimeout);

      if (!fresh)
      {
        publishZero();
        if (secondsSince(phase_start_) >= kFineWaitTimeout)
        {
          return fail("no near feedback during push alignment");
        }
        if (secondsSince(last_log_) >= 1.0)
        {
          last_log_ = now;
          ROS_WARN("[TransportToSafeZone:%s] waiting for near feedback "
                   "during push alignment", name().c_str());
        }
        return BT::NodeStatus::RUNNING;
      }

      if (feedback.valid && (feedback.centered || feedback.ready) &&
          feedback.confidence >= kFineMinConfidence)
      {
        publishZero();
        ROS_INFO("[TransportToSafeZone:%s] push alignment done: state=%s "
                 "centered=%d ready=%d confidence=%.2f; start push",
                 name().c_str(), feedback.state.c_str(),
                 feedback.centered ? 1 : 0, feedback.ready ? 1 : 0,
                 feedback.confidence);
        return beginPush();
      }

      if (secondsSince(phase_start_) >= kFineAlignTimeout)
      {
        publishZero();
        ROS_WARN("[TransportToSafeZone:%s] push alignment timeout "
                 "(state=%s centered=%d ready=%d confidence=%.2f); start push "
                 "anyway", name().c_str(), feedback.state.c_str(),
                 feedback.centered ? 1 : 0, feedback.ready ? 1 : 0,
                 feedback.confidence);
        return beginPush();
      }

      if (feedback.valid)
      {
        const double vx =
            std::clamp(feedback.vx, -kFineMaxSpeed, kFineMaxSpeed);
        const double vy =
            std::clamp(feedback.vy, -kFineMaxSpeed, kFineMaxSpeed);
        const double wz = std::clamp(feedback.wz, -kFineMaxWz, kFineMaxWz);
        publish(vx, vy, wz);
        if (secondsSince(last_log_) >= 0.5)
        {
          last_log_ = now;
          ROS_INFO("[TransportToSafeZone:%s] push align: state=%s conf=%.2f "
                   "cmd=(%.3f, %.3f, %.3f)", name().c_str(),
                   feedback.state.c_str(), feedback.confidence, vx, vy, wz);
        }
      }
      else
      {
        publishZero();
        if (secondsSince(last_log_) >= 1.0)
        {
          last_log_ = now;
          ROS_WARN("[TransportToSafeZone:%s] push align feedback invalid "
                   "(state=%s), holding zero", name().c_str(),
                   feedback.state.c_str());
        }
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale during push");
      }
      const OdomInfo& odom = world_->odom();
      const double progress =
          (odom.x - push_x0_) * std::cos(plan_.entry_yaw_map) +
          (odom.y - push_y0_) * std::sin(plan_.entry_yaw_map);

      if (progress >= push_distance_)
      {
        publishZero();
        if (return_to_center_)
        {
          delivery_committed_ = true;
          setOutput("delivery_push_complete", true);
        }
        phase_start_ = now;
        phase_ = Phase::kPushSettle;
        ROS_INFO("[TransportToSafeZone:%s] push done: %.3f / %.3f m",
                 name().c_str(), progress, push_distance_);
        return BT::NodeStatus::RUNNING;
      }

      if (secondsSince(push_start_) >= push_timeout_)
      {
        char reason[96];
        std::snprintf(reason, sizeof(reason),
                      "push timeout at %.3f / %.3f m", progress,
                      push_distance_);
        return fail(reason);
      }

      if (secondsSince(stall_time_) >= stall_window_)
      {
        const double delta = progress - last_progress_;
        if (delta < stall_min_progress_)
        {
          char reason[96];
          std::snprintf(reason, sizeof(reason),
                        "push stalled at %.3f m (progress %.3f m in %.2f s)",
                        progress, delta, stall_window_);
          return fail(reason);
        }
        last_progress_ = progress;
        stall_time_ = now;
      }

      const double yaw_err = wrapPi(plan_.entry_yaw_map - chassisYaw());
      const double wz = std::clamp(transport_yaw_gain_ * yaw_err,
                                   -transport_max_wz_, transport_max_wz_);
      publish(push_speed_, 0.0, wz);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pushing %.3f / %.3f m yaw_err="
                 "%+.1f deg", name().c_str(), progress, push_distance_,
                 yaw_err * 180.0 / kPi);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPushSettle:
      publishZero();
      if (secondsSince(phase_start_) >= push_settle_)
      {
        if (!world_->odomFresh(odom_timeout_))
        {
          return fail("odometry stale after push");
        }
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        handoff_done_ = false;
        phase_start_ = now;
        phase_ = Phase::kHandoff;
        ROS_INFO("[TransportToSafeZone:%s] handoff backoff %.3f m at %.3f m/s",
                 name().c_str(), handoff_distance_, handoff_speed_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kHandoff:
    {
      if (handoff_done_)
      {
        publishZero();
        if (secondsSince(phase_start_) >= handoff_settle_)
        {
          if (return_to_center_)
          {
            stable_started_ = false;
            phase_start_ = now;
            phase_ = Phase::kReturnToCenter;
            ROS_INFO("[TransportToSafeZone:%s] delivered; returning to "
                     "(%.3f, %.3f)", name().c_str(), plan_.center_return.x,
                     plan_.center_return.y);
            return BT::NodeStatus::RUNNING;
          }
          phase_ = Phase::kDone;
          ROS_INFO("[TransportToSafeZone:%s] transport done in %.2f s; "
                   "handing back to flow2 search", name().c_str(),
                   secondsSince(start_time_));
          return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
      }

      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale during handoff");
      }
      const double moved =
          std::hypot(world_->odom().x - move_x0_, world_->odom().y - move_y0_);
      if (moved >= handoff_distance_)
      {
        publishZero();
        handoff_done_ = true;
        phase_start_ = now;
        return BT::NodeStatus::RUNNING;
      }

      const double yaw_err = wrapPi(plan_.entry_yaw_map - chassisYaw());
      const double wz = std::clamp(transport_yaw_gain_ * yaw_err,
                                   -transport_max_wz_, transport_max_wz_);
      publish(-handoff_speed_, 0.0, wz);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kCenterSettle:
      publishZero();
      if (secondsSince(phase_start_) >= pose_settle_)
      {
        phase_ = Phase::kDone;
        ROS_INFO("[TransportToSafeZone:%s] back near center; start search",
                 name().c_str());
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void TransportToSafeZone::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[TransportToSafeZone:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  if (!delivery_committed_)
  {
    phase_ = Phase::kDone;
  }
}

void TransportToSafeZone::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  cmd_vel_pub_->publish(msg);
}

void TransportToSafeZone::publishZero()
{
  publish(0.0, 0.0, 0.0);
}

void TransportToSafeZone::sendServo(double angle_deg)
{
  rescue_control::ServoCommand msg;
  msg.id = static_cast<uint8_t>(servo_id_);
  msg.angle_deg = static_cast<float>(angle_deg);
  servo_pub_->publish(msg);
  ROS_INFO("[TransportToSafeZone:%s] command servo %d -> %.1f deg",
           name().c_str(), servo_id_, angle_deg);
}

double TransportToSafeZone::chassisYaw() const
{
  return wrapPi(world_->odom().yaw + world_->chassisYawOffset());
}

BT::NodeStatus TransportToSafeZone::beginPush()
{
  const auto now = std::chrono::steady_clock::now();
  if (!world_->odomFresh(odom_timeout_))
  {
    return fail("odometry stale before push");
  }
  push_x0_ = world_->odom().x;
  push_y0_ = world_->odom().y;
  last_progress_ = 0.0;
  stall_time_ = now;
  push_start_ = now;
  phase_ = Phase::kPush;
  ROS_INFO("[TransportToSafeZone:%s] push %.3f m at %.3f m/s",
           name().c_str(), push_distance_, push_speed_);
  return BT::NodeStatus::RUNNING;
}

void TransportToSafeZone::restartCompletion(
    std::chrono::steady_clock::time_point now)
{
  publishZero();
  if (phase_ == Phase::kRotateToCenter || phase_ == Phase::kCenterSettle)
  {
    phase_ = Phase::kReturnToCenter;
  }
  start_time_ = phase_start_ = now;
  stable_started_ = false;
}

BT::NodeStatus TransportToSafeZone::fail(const std::string& reason)
{
  if (delivery_committed_)
  {
    restartCompletion(std::chrono::steady_clock::now());
    ROS_WARN("[TransportToSafeZone:%s] first push completed; retrying "
             "handoff or return: %s", name().c_str(), reason.c_str());
    return BT::NodeStatus::RUNNING;
  }
  publishZero();
  phase_ = Phase::kDone;
  ROS_ERROR("[TransportToSafeZone:%s] failure: %s", name().c_str(),
            reason.c_str());
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
