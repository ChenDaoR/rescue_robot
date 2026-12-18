#include <rescue_control/servo_limits.h>
#include <rescue_control/bt_nodes/transport_safe_zone.h>

#include <geometry_msgs/Twist.h>
#include <rescue_control/PoseCommand.h>
#include <rescue_control/ServoCommand.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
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
                                         MotionPlanner* motion_planner,
                                         ros::Publisher* servo_pub,
                                         WorldModel* world,
                                         const TransportPushConfig* push_config)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , servo_pub_(servo_pub)
  , world_(world)
  , push_config_(push_config)
{}

BT::PortsList TransportToSafeZone::providedPorts()
{
  return { BT::InputPort<bool>("alignment_only", false,
                              "stop after entry pose and servo settle; no final push"),
           BT::InputPort<int>("servo_id", 2, "servo id, 1 or 2"),
           BT::InputPort<int>("target_class", 0,
                              "captured block class: 0 material, 2 core, "
                              "3 casualty"),
           BT::InputPort<int>("capture_target_count", 1,
                              "number of blocks enclosed by the capture frame"),
           BT::InputPort<bool>("content_check_enable", true,
                               "verify enclosed frame content before transport"),
           BT::InputPort<int>("enclose_max_attempts", 3,
                              "max failed enclose/content-check attempts before "
                              "skipping the current target"),
           BT::InputPort<int>("target_class_mask", 13,
                              "allowed block class bitmask for content check"),
           BT::InputPort<double>("content_check_min_score", 0.5,
                                 "minimum detection confidence for content check"),
           BT::InputPort<double>("content_check_window", 0.5,
                                 "observation window for content check, s"),
           BT::InputPort<double>("content_check_wait_timeout", 1.0,
                                 "max wait for fresh camera detections, s"),
           BT::InputPort<int>("content_check_min_hits", 2,
                              "minimum frames confirming allowed content"),
           BT::InputPort<double>("content_check_center_u", 0.5,
                                 "image column of enclosed block, 0..1"),
           BT::InputPort<double>("content_check_center_v", 0.77,
                                 "image row of enclosed block, 0..1"),
           BT::InputPort<double>("content_check_min_v", 0.52,
                                 "minimum normalized image row for check"),
           BT::InputPort<double>("content_check_u_tol", 0.35,
                                 "horizontal half-window around center_u, 0..1"),
           BT::InputPort<double>("content_check_detect_timeout", 0.3,
                                 "max accepted camera detection age, s"),
           BT::InputPort<double>("stage_distance", 0.38,
                                 "distance from the safe-zone entrance to the "
                                 "staging point, m"),
           BT::InputPort<double>("push_distance", 0.5,
                                 "forward push distance from the staging point, m"),
           BT::InputPort<double>("sub_area_offset", 0.19,
                                 "absolute distance from the center line, m; class selects side"),
           BT::InputPort<double>("casualty_stage_distance", 0.38,
                                 "staging distance override for casualty, m"),
           BT::InputPort<double>("casualty_push_distance", 0.5,
                                 "push distance override for casualty, m"),
           BT::InputPort<double>("casualty_sub_area_offset", 0.19,
                                 "absolute casualty offset from the center line, m"),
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
           BT::InputPort<double>("pos_tol", 0.03,
                                 "staging position tolerance, m"),
           BT::InputPort<double>("yaw_tol_deg", 3.0,
                                 "staging yaw tolerance, deg"),
           BT::InputPort<double>("align_timeout", 12.0,
                                 "staging pose timeout, s"),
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
           BT::InputPort<double>("handoff_lift_angle_deg", 120.0,
                                 "servo angle to lift the frame after push "
                                 "before backing off, deg"),
           BT::InputPort<double>("handoff_lift_settle", 0.5,
                                 "settle after lifting the frame before "
                                 "handoff backoff, s"),
           BT::InputPort<double>("handoff_distance", 0.45,
                                 "reverse distance before handing back to flow2, m"),
           BT::InputPort<double>("handoff_speed", 0.15,
                                 "handoff reverse speed, m/s"),
           BT::InputPort<double>("handoff_spin_wz", 1.0,
                                 "yaw rate during spinning exit, rad/s"),
           BT::InputPort<double>("handoff_settle", 0.2,
                                 "settle after handoff reverse, s"),
           BT::InputPort<bool>("swing_enable", true,
                               "perform chassis left/right swing before "
                               "transport and before push on every delivery"),
           BT::InputPort<double>("swing_amplitude_deg", 60.0,
                                 "first-delivery left/right swing angle, deg"),
           BT::InputPort<double>("swing_wz_max", 2.0,
                                 "first-delivery max swing angular speed, rad/s"),
           BT::InputPort<double>("swing_tol_deg", 1.5,
                                 "first-delivery swing target tolerance, deg"),
           BT::InputPort<double>("swing_timeout", 8.0,
                                 "first-delivery swing timeout, s"),
           BT::InputPort<double>("swing_normal_amplitude_deg", 30.0,
                                 "later-delivery left/right swing angle, deg"),
           BT::InputPort<double>("swing_normal_wz_max", 1.5,
                                 "later-delivery max swing angular speed, rad/s"),
           BT::InputPort<double>("swing_normal_tol_deg", 1.5,
                                 "later-delivery swing target tolerance, deg"),
           BT::InputPort<double>("swing_normal_timeout", 8.0,
                                 "later-delivery swing timeout, s"),
           BT::InputPort<double>("swing_nearby_radius", 0.3,
                                 "only swing when another front block is within "
                                 "this radius around the captured target; 0 "
                                 "disables the check, m"),
           BT::InputPort<double>("pre_push_swing_advance", 0.13,
                                 "map-frame advance toward the safe zone after "
                                 "the pre-push left swing, counted in push "
                                 "distance, m"),
           BT::InputPort<double>("pre_push_swing_overshoot_deg", 15.0,
                                 "pre-push recenter overshoot past center "
                                 "before returning to center, deg"),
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
           BT::OutputPort<bool>("delivery_complete",
                                "first delivery and return finished"),
           BT::OutputPort<double>("zone_x_min", "own safe-zone map x min"),
           BT::OutputPort<double>("zone_x_max", "own safe-zone map x max"),
           BT::OutputPort<double>("zone_y_min", "own safe-zone map y min"),
           BT::OutputPort<double>("zone_y_max", "own safe-zone map y max") };
}

BT::NodeStatus TransportToSafeZone::onStart()
{
  auto need = [this](const char* key, auto& out) {
    if (!getInput(key, out))
    {
      ROS_ERROR("[TransportToSafeZone:%s] missing input port: %s",
                name().c_str(), key);
      return false;
    }
    return true;
  };

  if (!need("alignment_only", alignment_only_) ||
      !need("servo_id", servo_id_) ||
      !need("target_class", target_class_) ||
      !need("capture_target_count", capture_target_count_) ||
      !need("content_check_enable", content_check_enable_) ||
      !need("enclose_max_attempts", enclose_max_attempts_) ||
      !need("target_class_mask", target_class_mask_) ||
      !need("content_check_min_score", content_check_min_score_) ||
      !need("content_check_window", content_check_window_) ||
      !need("content_check_wait_timeout", content_check_wait_timeout_) ||
      !need("content_check_min_hits", content_check_min_hits_) ||
      !need("content_check_center_u", content_check_center_u_) ||
      !need("content_check_center_v", content_check_center_v_) ||
      !need("content_check_min_v", content_check_min_v_) ||
      !need("content_check_u_tol", content_check_u_tol_) ||
      !need("content_check_detect_timeout", content_check_detect_timeout_) ||
      !need("stage_distance", stage_distance_) ||
      !need("push_distance", push_distance_) ||
      !need("sub_area_offset", sub_area_offset_) ||
      !need("casualty_stage_distance", casualty_stage_distance_) ||
      !need("casualty_push_distance", casualty_push_distance_) ||
      !need("casualty_sub_area_offset", casualty_sub_area_offset_) ||
      !need("zone_margin", zone_margin_) ||
      !need("map_rotation_deg", map_rotation_deg_) ||
      !need("pre_push_distance", pre_push_distance_) ||
      !need("pre_push_speed", pre_push_speed_) ||
      !need("transport_speed", transport_speed_) ||
      !need("transport_pos_gain", transport_pos_gain_) ||
      !need("transport_yaw_gain", transport_yaw_gain_) ||
      !need("transport_max_wz", transport_max_wz_) ||
      !need("pos_tol", pos_tol_) ||
      !need("yaw_tol_deg", yaw_tol_deg_) ||
      !need("align_timeout", align_timeout_) ||
      !need("pose_settle", pose_settle_) ||
      !need("lift_settle", lift_settle_) ||
      !need("transport_angle_deg", transport_angle_deg_) ||
      !need("push_angle_deg", push_angle_deg_) ||
      !need("push_speed", push_speed_) ||
      !need("push_timeout", push_timeout_) ||
      !need("push_servo_settle", push_servo_settle_) ||
      !need("push_settle", push_settle_) ||
      !need("handoff_lift_angle_deg", handoff_lift_angle_deg_) ||
      !need("handoff_lift_settle", handoff_lift_settle_) ||
      !need("handoff_distance", handoff_distance_) ||
      !need("handoff_speed", handoff_speed_) ||
      !need("handoff_spin_wz", handoff_spin_wz_) ||
      !need("handoff_settle", handoff_settle_) ||
      !need("swing_enable", swing_enable_) ||
      !need("swing_amplitude_deg", swing_amplitude_deg_) ||
      !need("swing_wz_max", swing_wz_max_) ||
      !need("swing_tol_deg", swing_tol_deg_) ||
      !need("swing_timeout", swing_timeout_) ||
      !need("swing_normal_amplitude_deg", swing_normal_amplitude_deg_) ||
      !need("swing_normal_wz_max", swing_normal_wz_max_) ||
      !need("swing_normal_tol_deg", swing_normal_tol_deg_) ||
      !need("swing_normal_timeout", swing_normal_timeout_) ||
      !need("swing_nearby_radius", swing_nearby_radius_) ||
      !need("pre_push_swing_advance", pre_push_swing_advance_) ||
      !need("pre_push_swing_overshoot_deg", pre_push_swing_overshoot_deg_) ||
      !need("return_to_center", return_to_center_) ||
      !need("center_return_offset", center_return_offset_) ||
      !need("odom_timeout", odom_timeout_) ||
      !need("timeout", timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }

  const bool content_check_valid =
      std::isfinite(content_check_min_score_) &&
      content_check_min_score_ >= 0.0 && content_check_min_score_ <= 1.0 &&
      std::isfinite(content_check_window_) && content_check_window_ > 0.0 &&
      std::isfinite(content_check_wait_timeout_) &&
      content_check_wait_timeout_ > 0.0 && content_check_min_hits_ >= 1 &&
      std::isfinite(content_check_center_u_) &&
      content_check_center_u_ >= 0.0 && content_check_center_u_ <= 1.0 &&
      std::isfinite(content_check_center_v_) &&
      content_check_center_v_ >= 0.0 && content_check_center_v_ <= 1.0 &&
      std::isfinite(content_check_min_v_) && content_check_min_v_ >= 0.0 &&
      content_check_min_v_ <= 1.0 && std::isfinite(content_check_u_tol_) &&
      content_check_u_tol_ > 0.0 && content_check_u_tol_ <= 1.0 &&
      std::isfinite(content_check_detect_timeout_) &&
      content_check_detect_timeout_ > 0.0;

  if (enclose_max_attempts_ < 1)
  {
    ROS_WARN("[TransportToSafeZone:%s] invalid enclose_max_attempts %d, using 3",
             name().c_str(), enclose_max_attempts_);
    enclose_max_attempts_ = 3;
  }

  const bool valid =
      target_class_mask_ >= 0 && content_check_valid &&
      std::isfinite(stage_distance_) && std::isfinite(push_distance_) &&
      std::isfinite(sub_area_offset_) &&
      std::isfinite(casualty_stage_distance_) &&
      std::isfinite(casualty_push_distance_) &&
      std::isfinite(casualty_sub_area_offset_) &&
      std::isfinite(zone_margin_) &&
      std::isfinite(map_rotation_deg_) &&
      std::isfinite(pre_push_distance_) &&
      std::isfinite(pre_push_speed_) && std::isfinite(transport_speed_) &&
      std::isfinite(transport_pos_gain_) &&
      std::isfinite(transport_yaw_gain_) &&
      std::isfinite(transport_max_wz_) &&
      std::isfinite(pos_tol_) && std::isfinite(yaw_tol_deg_) &&
      std::isfinite(align_timeout_) && std::isfinite(pose_settle_) &&
      std::isfinite(lift_settle_) && std::isfinite(push_speed_) &&
      std::isfinite(push_timeout_) && std::isfinite(push_servo_settle_) &&
      std::isfinite(push_settle_) && std::isfinite(handoff_lift_settle_) &&
      std::isfinite(handoff_distance_) && std::isfinite(handoff_speed_) &&
      std::isfinite(handoff_spin_wz_) && std::isfinite(handoff_settle_) &&
      std::isfinite(swing_amplitude_deg_) && std::isfinite(swing_wz_max_) &&
      std::isfinite(swing_tol_deg_) && std::isfinite(swing_timeout_) &&
      std::isfinite(swing_normal_amplitude_deg_) &&
      std::isfinite(swing_normal_wz_max_) &&
      std::isfinite(swing_normal_tol_deg_) &&
      std::isfinite(swing_normal_timeout_) &&
      std::isfinite(swing_nearby_radius_) &&
      std::isfinite(pre_push_swing_advance_) &&
      std::isfinite(pre_push_swing_overshoot_deg_) &&
      std::isfinite(odom_timeout_) &&
      std::isfinite(timeout_) && stage_distance_ > 0.0 &&
      push_distance_ > 0.0 && std::fabs(sub_area_offset_) <= 0.30 &&
      casualty_stage_distance_ > 0.0 && casualty_push_distance_ > 0.0 &&
      std::fabs(casualty_sub_area_offset_) <= 0.30 && zone_margin_ >= 0.0 &&
      pre_push_distance_ >= 0.0 && pre_push_speed_ > 0.0 &&
      transport_speed_ > 0.0 && transport_pos_gain_ > 0.0 &&
      transport_yaw_gain_ > 0.0 && transport_max_wz_ > 0.0 &&
      pos_tol_ > 0.0 && yaw_tol_deg_ > 0.0 && yaw_tol_deg_ < 90.0 &&
      align_timeout_ > 0.0 && pose_settle_ >= 0.0 && lift_settle_ >= 0.0 &&
      push_speed_ > 0.0 && push_timeout_ > 0.0 && push_servo_settle_ >= 0.0 &&
      push_settle_ >= 0.0 && handoff_lift_settle_ >= 0.0 &&
      handoff_distance_ >= 0.0 && handoff_speed_ > 0.0 && handoff_settle_ >= 0.0 &&
      swing_amplitude_deg_ >= 0.0 && swing_amplitude_deg_ <= 120.0 &&
      swing_wz_max_ > 0.0 && swing_tol_deg_ > 0.0 && swing_timeout_ > 0.0 &&
      swing_normal_amplitude_deg_ >= 0.0 &&
      swing_normal_amplitude_deg_ <= 120.0 && swing_normal_wz_max_ > 0.0 &&
      swing_normal_tol_deg_ > 0.0 && swing_normal_timeout_ > 0.0 &&
      swing_nearby_radius_ >= 0.0 && pre_push_swing_advance_ >= 0.0 &&
      odom_timeout_ > 0.0 && timeout_ > 0.0;

  const auto& push_config = *push_config_;
  if (!valid ||
      !std::isfinite(push_config.lateral_scale) || push_config.lateral_scale < 0.0 ||
      !std::isfinite(push_config.stall_window) || push_config.stall_window <= 0.0 ||
      !std::isfinite(push_config.stall_min_displacement) ||
      push_config.stall_min_displacement < 0.0)
  {
    ROS_ERROR("[TransportToSafeZone:%s] invalid transport parameter", name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::FAILURE;
  }
  if (!servoAngleAllowed(servo_id_, transport_angle_deg_) ||
      !servoAngleAllowed(servo_id_, push_angle_deg_) ||
      !servoAngleAllowed(servo_id_, handoff_lift_angle_deg_))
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
  publishZero();
  setOutput("zone_valid", false);
  phase_ = Phase::kVerifyContent;
  const auto& field = world_->field();
  if (!field.known || field.spawn_id < 1 || field.spawn_id > 4 ||
      (field.safe_zone != 1 && field.safe_zone != 2) ||
      (target_class_ != 0 && target_class_ != 2 && target_class_ != 3))
    return fail("invalid field or non-transportable target before pre-push");
  if (!world_->odomFresh(odom_timeout_) || !world_->hasInitialYaw())
    return fail("odometry unavailable before pre-push");

  if (!content_check_enable_)
  {
    ROS_INFO("[TransportToSafeZone:%s] content check disabled; skip",
             name().c_str());
    return beginPrePush(now);
  }

  verify_wait_start_ = now;
  verify_observing_ = false;
  verify_last_seq_ = 0;
  verify_good_hits_ = 0;
  ROS_INFO("[TransportToSafeZone:%s] content check: mask=0x%02x score>=%.2f "
           "region u=%.2f+-%.2f v>=%.2f window=%.2f s hits>=%d",
           name().c_str(), target_class_mask_, content_check_min_score_,
           content_check_center_u_, content_check_u_tol_,
           content_check_min_v_, content_check_window_,
           content_check_min_hits_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TransportToSafeZone::beginPrePush(
    const std::chrono::steady_clock::time_point& now)
{
  world_->resetEncloseFailCount();
  if (target_class_ == 3)
  {
    stage_distance_ = casualty_stage_distance_;
    push_distance_ = casualty_push_distance_;
    sub_area_offset_ = casualty_sub_area_offset_;
  }

  phase_start_ = now;
  last_log_ = now;
  push_start_ = now;
  move_x0_ = world_->odom().x;
  move_y0_ = world_->odom().y;
  yaw0_ = world_->chassisYaw();
  handoff_done_ = false;
  pre_push_origin_valid_ = false;
  push_target_left_ = 0.0;
  publishZero();

  ROS_INFO("[TransportToSafeZone:%s] params: class=%d stage=%.3f m "
           "push=%.3f m sub=%+.3f m margin=%.2f rot=%.1f deg "
           "(casualty params: stage=%.3f push=%.3f sub=%+.3f); pre-push %.3f m "
           "at %.3f m/s; transport %.3f m/s gain=(%.2f, %.2f) yaw_tol=%.1f "
           "deg; push %.2f deg at %.3f m/s; swing=%d first %.1f deg %.2f rad/s, "
           "later %.1f deg %.2f rad/s, nearby radius %.2f m, "
           "pre-push advance %.3f m, recenter overshoot %.1f deg; "
           "lift %.1f deg settle=%.2f s; "
           "handoff %.3f m at %.3f m/s; timeout=%.1f s",
           name().c_str(), target_class_, stage_distance_,
           push_distance_, sub_area_offset_, zone_margin_, map_rotation_deg_,
           casualty_stage_distance_, casualty_push_distance_,
           casualty_sub_area_offset_, pre_push_distance_, pre_push_speed_,
           transport_speed_, transport_pos_gain_, transport_yaw_gain_,
           yaw_tol_deg_, push_angle_deg_, push_speed_,
           swing_enable_ ? 1 : 0, swing_amplitude_deg_, swing_wz_max_,
           swing_normal_amplitude_deg_, swing_normal_wz_max_,
           swing_nearby_radius_, pre_push_swing_advance_,
           pre_push_swing_overshoot_deg_,
           handoff_lift_angle_deg_, handoff_lift_settle_, handoff_distance_,
           handoff_speed_, timeout_);
  ROS_INFO("[TransportToSafeZone:%s] pre-push from map=(%.3f,%.3f) "
           "chassis_yaw=%+.2f deg distance=%.3f m speed=%.3f m/s",
           name().c_str(), move_x0_, move_y0_, yaw0_ / kDegToRad,
           pre_push_distance_, pre_push_speed_);
  phase_ = Phase::kPrePush;
  return BT::NodeStatus::RUNNING;
}

bool TransportToSafeZone::hasNearbyOtherFrontBlock(double radius,
                                                    bool& fresh) const
{
  fresh = false;
  if (radius <= 0.0)
  {
    return true;
  }
  if (!world_->blocksFresh(odom_timeout_) || !world_->blocks())
  {
    return false;
  }
  fresh = true;
  const auto& detections = world_->blocks()->detections;
  auto forwardRange = [](const BlockDetection& d) -> double {
    if (!std::isfinite(d.forward_m) || !std::isfinite(d.left_m) ||
        !std::isfinite(d.range_m) || d.range_m <= 0.0)
    {
      return std::numeric_limits<double>::infinity();
    }
    if (d.forward_m <= 0.0)
    {
      return std::numeric_limits<double>::infinity();
    }
    return d.range_m;
  };

  int target_index = -1;
  double target_range = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < detections.size(); ++i)
  {
    const auto& d = detections[i];
    if (static_cast<int>(d.class_id) != target_class_)
    {
      continue;
    }
    const double r = forwardRange(d);
    if (std::isfinite(r) && r < target_range)
    {
      target_range = r;
      target_index = static_cast<int>(i);
    }
  }
  for (size_t i = 0; i < detections.size(); ++i)
  {
    if (static_cast<int>(i) == target_index)
    {
      continue;
    }
    const double r = forwardRange(detections[i]);
    if (std::isfinite(r) && r <= radius)
    {
      return true;
    }
  }
  return false;
}

bool TransportToSafeZone::beginSwing(
    const std::chrono::steady_clock::time_point& now,
    bool require_nearby)
{
  const bool first_round = return_to_center_;
  const double amp = first_round ? swing_amplitude_deg_
                                 : swing_normal_amplitude_deg_;
  if (!swing_enable_ || amp <= 0.0)
  {
    return false;
  }
  if (require_nearby && swing_nearby_radius_ > 0.0)
  {
    bool fresh = false;
    const bool nearby = hasNearbyOtherFrontBlock(swing_nearby_radius_, fresh);
    if (!nearby)
    {
      ROS_INFO("[TransportToSafeZone:%s] skip %s chassis swing: %s within "
               "%.2f m in front of target (target_class=%d)",
               name().c_str(), first_round ? "first" : "later",
               fresh ? "no other block" : "no fresh front detections",
               swing_nearby_radius_, target_class_);
      return false;
    }
  }
  swing_first_round_ = first_round;
  swing_active_amplitude_deg_ = amp;
  swing_active_wz_max_ = first_round ? swing_wz_max_ : swing_normal_wz_max_;
  swing_active_tol_deg_ = first_round ? swing_tol_deg_ : swing_normal_tol_deg_;
  swing_active_timeout_ = first_round ? swing_timeout_ : swing_normal_timeout_;
  swing_yaw0_ = wrapPi(world_->chassisYaw());
  swing_stage_ = 0;
  phase_start_ = last_log_ = now;
  return true;
}

BT::NodeStatus TransportToSafeZone::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    return fail("transport timeout");
  }

  switch (phase_)
  {
    case Phase::kVerifyContent:
    {
      if (!verify_observing_)
      {
        if (world_->nearBlocksFresh(content_check_detect_timeout_))
        {
          verify_last_seq_ = world_->nearBlocksSeq();
          verify_observe_start_ = now;
          verify_observing_ = true;
          verify_good_hits_ = 0;
          ROS_INFO("[TransportToSafeZone:%s] content check: camera detections "
                   "ready, observing %.2f s", name().c_str(),
                   content_check_window_);
          return BT::NodeStatus::RUNNING;
        }
        if (secondsSince(verify_wait_start_) >= content_check_wait_timeout_)
        {
          return fail("content check: no fresh camera detections");
        }
        return BT::NodeStatus::RUNNING;
      }

      const uint64_t seq = world_->nearBlocksSeq();
      if (seq != verify_last_seq_)
      {
        verify_last_seq_ = seq;
        bool good = false;
        std::string reason;
        const bool evaluated = evaluateContentFrame(good, reason);
        if (evaluated && !good)
        {
          return failContentCheck(reason);
        }
        if (evaluated && good)
        {
          ++verify_good_hits_;
          if (verify_good_hits_ == 1)
          {
            ROS_INFO("[TransportToSafeZone:%s] content check: allowed target "
                     "in frame (%s)", name().c_str(), reason.c_str());
          }
        }
      }

      if (secondsSince(verify_observe_start_) < content_check_window_)
      {
        return BT::NodeStatus::RUNNING;
      }

      if (verify_good_hits_ < content_check_min_hits_)
      {
        return failContentCheck(
            "content check: no valid target in frame (hits=" +
            std::to_string(verify_good_hits_) + "/" +
            std::to_string(content_check_min_hits_) + ")");
      }

      ROS_INFO("[TransportToSafeZone:%s] content check passed: hits=%d/%d; "
               "starting pre-push", name().c_str(), verify_good_hits_,
               content_check_min_hits_);
      return beginPrePush(now);
    }

    case Phase::kPrePush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale before pre-push");
      }
      const double moved =
          std::hypot(world_->odom().x - move_x0_, world_->odom().y - move_y0_);
      if (moved >= pre_push_distance_)
      {
        publishZero();
        if (beginSwing(now, true))
        {
          phase_ = Phase::kPreTransportSwing;
          ROS_INFO("[TransportToSafeZone:%s] pre-push done: %.3f / %.3f m; "
                   "%s delivery chassis swing %.1f deg before transport",
                   name().c_str(), moved, pre_push_distance_,
                   swing_first_round_ ? "first" : "later",
                   swing_active_amplitude_deg_);
          return BT::NodeStatus::RUNNING;
        }
        sendServo(transport_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kTransportSettle;
        ROS_INFO("[TransportToSafeZone:%s] pre-push done: %.3f / %.3f m; "
                 "frame -> %.1f deg", name().c_str(), moved,
                 pre_push_distance_, transport_angle_deg_);
        return BT::NodeStatus::RUNNING;
      }

      const double yaw_err = wrapPi(yaw0_ - world_->chassisYaw());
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

    case Phase::kPreTransportSwing:
    {
      const auto finishSwing = [&]() {
        publishZero();
        sendServo(transport_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kTransportSettle;
        ROS_INFO("[TransportToSafeZone:%s] pre-transport swing done; "
                 "frame -> %.1f deg", name().c_str(), transport_angle_deg_);
      };
      if (!world_->odomFresh(odom_timeout_))
      {
        ROS_WARN("[TransportToSafeZone:%s] odometry stale during "
                 "pre-transport swing; continue transport", name().c_str());
        finishSwing();
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(phase_start_) >= swing_active_timeout_)
      {
        ROS_WARN("[TransportToSafeZone:%s] pre-transport swing timeout after "
                 "%.2f s; continue transport", name().c_str(),
                 secondsSince(phase_start_));
        finishSwing();
        return BT::NodeStatus::RUNNING;
      }
      const double amp = swing_active_amplitude_deg_ * kDegToRad;
      // 左摆 → 右摆 → 回正；后续转运转向会再次对准入口。
      const double delta = swing_stage_ == 0 ? amp : (swing_stage_ == 1 ? -amp : 0.0);
      const double target = wrapPi(swing_yaw0_ + delta);
      const double err = wrapPi(target - world_->chassisYaw());
      if (std::fabs(err) <= swing_active_tol_deg_ * kDegToRad)
      {
        ++swing_stage_;
        if (swing_stage_ >= 3)
        {
          const double elapsed = secondsSince(phase_start_);
          finishSwing();
          ROS_INFO("[TransportToSafeZone:%s] pre-transport swing complete in "
                   "%.2f s", name().c_str(), elapsed);
        }
        return BT::NodeStatus::RUNNING;
      }
      const double wz = std::clamp(2.5 * err,
                                   -swing_active_wz_max_, swing_active_wz_max_);
      publish(0.0, 0.0, wz);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pre-transport swing stage=%d "
                 "yaw=%.1f target=%.1f err=%+.1f deg cmd wz=%+.3f",
                 name().c_str(), swing_stage_,
                 world_->chassisYaw() / kDegToRad, target / kDegToRad,
                 err / kDegToRad, wz);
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
      const double start_chassis_map_yaw = world_->fieldInitialChassisYaw();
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

      phase_start_ = now;
      last_log_ = now;
      phase_ = Phase::kRotateToEntry;
      const auto& odom = world_->odom();
      ROS_INFO("[TransportToSafeZone:%s] route frame: spawn=%u zone=%u class=%d "
               "spawn_world=(%.3f,%.3f,%+.2f deg) initial_odom_yaw=%+.2f deg "
               "chassis_offset=%+.2f deg initial_chassis_yaw=%+.2f deg "
               "map_rotation=%+.2f deg world_to_map=%+.2f deg",
               name().c_str(), field.spawn_id, field.safe_zone, target_class_,
               plan_.spawn_world.x, plan_.spawn_world.y,
               plan_.spawn_world.yaw / kDegToRad,
               world_->initialYaw() / kDegToRad,
               world_->chassisYawOffset() / kDegToRad,
               start_chassis_map_yaw / kDegToRad, map_rotation_deg_,
               -plan_.map_yaw_world / kDegToRad);
      ROS_INFO("[TransportToSafeZone:%s] staging plan: area=%s side=%s left=%+.3f m "
               "stage_world=(%.3f,%.3f,%+.2f deg) push_end_world=(%.3f,%.3f) "
               "stage_map=(%.3f,%.3f,%+.2f deg) push_end_map=(%.3f,%.3f) "
               "zone_map=x[%.3f,%.3f] y[%.3f,%.3f]",
               name().c_str(), plan_.supply_area ? "SUPPLY" : "CASUALTY",
               plan_.supply_area ? "LEFT" : "RIGHT", plan_.left_offset,
               plan_.stage_world.x, plan_.stage_world.y, plan_.stage_world.yaw / kDegToRad,
               plan_.push_end_world.x, plan_.push_end_world.y,
               plan_.stage.x, plan_.stage.y, plan_.entry_yaw_map / kDegToRad,
               plan_.push_end.x, plan_.push_end.y, plan_.zone_x_min,
               plan_.zone_x_max, plan_.zone_y_min, plan_.zone_y_max);
      ROS_INFO("[TransportToSafeZone:%s] staging start: current_map=(%.3f,%.3f) "
               "odom_yaw=%+.2f deg chassis_yaw=%+.2f deg pos_tol=%.3f m "
               "yaw_tol=%.2f deg phase_timeout=%.2f s",
               name().c_str(), odom.x, odom.y, odom.yaw / kDegToRad,
               world_->chassisYaw() / kDegToRad, pos_tol_, yaw_tol_deg_, align_timeout_);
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
      const double yaw_err = wrapPi(goal_yaw - world_->chassisYaw());
      const double yaw_tol_rad = yaw_tol_deg_ * kDegToRad;
      if (std::fabs(yaw_err) <= yaw_tol_rad)
      {
        publishZero();
        phase_start_ = now;
        phase_ = returning ? Phase::kCenterSettle : Phase::kTranslate;
        ROS_INFO("[TransportToSafeZone:%s] %s yaw reached: err=%+.1f deg; %s",
                 name().c_str(), destination, yaw_err * 180.0 / kPi,
                 returning ? "settling at center" : "start translation to staging point");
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
        publishZero();
        phase_start_ = now;
        phase_ = returning ? Phase::kRotateToCenter : Phase::kPoseSettle;
        ROS_INFO("[TransportToSafeZone:%s] %s reached: current_map=(%.3f,%.3f) "
                 "goal_map=(%.3f,%.3f) err_map=(%+.3f,%+.3f) dist=%.3f m "
                 "chassis_yaw=%+.2f deg target_yaw=%+.2f deg; %s",
                 name().c_str(), destination, odom.x, odom.y, goal.x, goal.y,
                 ex, ey, dist, world_->chassisYaw() / kDegToRad, goal.yaw / kDegToRad,
                 returning ? "start rotation" : "settling before release");
        return BT::NodeStatus::RUNNING;
      }

      if (secondsSince(phase_start_) >= align_timeout_)
      {
        char reason[128];
        std::snprintf(reason, sizeof(reason),
                      "translation to %s timed out: err=(%+.3f, %+.3f) m",
                      destination, ex, ey);
        return fail(reason);
      }

      const double chassis_yaw = world_->chassisYaw();
      const double c = std::cos(chassis_yaw);
      const double sn = std::sin(chassis_yaw);
      const double ex_b = c * ex + sn * ey;
      const double ey_b = -sn * ex + c * ey;
      const double speed = std::min(transport_pos_gain_ * dist, transport_speed_);
      const double vx = speed * ex_b / dist;
      const double vy = speed * ey_b / dist;
      publish(vx, vy, 0.0);
      if (motion_planner_->lastBlocked()) return fail("planning blocked translation");
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] translate %s: current_map=(%.3f,%.3f) "
                 "goal_map=(%.3f,%.3f) err_map=(%+.3f,%+.3f) dist=%.3f m "
                 "odom_yaw=%+.2f deg chassis_yaw=%+.2f deg "
                 "err_chassis=(%+.3f,%+.3f) cmd_chassis=(%+.3f,%+.3f,0) "
                 "elapsed=%.2f/%.2f s",
                 name().c_str(), destination, odom.x, odom.y, goal.x, goal.y,
                 ex, ey, dist, odom.yaw / kDegToRad, chassis_yaw / kDegToRad,
                 ex_b, ey_b, vx, vy, secondsSince(phase_start_), align_timeout_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPoseSettle:
      publishZero();
      if (secondsSince(phase_start_) >= pose_settle_)
      {
        if (beginSwing(now, false))
        {
          phase_ = Phase::kPrePushSwing;
          ROS_INFO("[TransportToSafeZone:%s] staging settled; %s delivery "
                   "chassis swing %.1f deg before push", name().c_str(),
                   swing_first_round_ ? "first" : "later",
                   swing_active_amplitude_deg_);
          return BT::NodeStatus::RUNNING;
        }
        return beginPushArm(now);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPushArm:
      publishZero();
      if (secondsSince(phase_start_) >= push_servo_settle_)
      {
        if (alignment_only_)
        {
          phase_ = Phase::kDone;
          ROS_INFO("[TransportToSafeZone:%s] alignment-only done; no final push", name().c_str());
          return BT::NodeStatus::SUCCESS;
        }
        ROS_INFO("[TransportToSafeZone:%s] release pose settled; start fixed-distance push without visual confirmation",
                 name().c_str());
        return beginPush();
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPush:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return fail("odometry stale during push");
      }
      const auto& odom = world_->odom();
      const double forward_x = std::cos(plan_.entry_yaw_map);
      const double forward_y = std::sin(plan_.entry_yaw_map);
      const double dx = odom.x - push_x0_;
      const double dy = odom.y - push_y0_;
      const double progress = dx * forward_x + dy * forward_y;
      const double lateral = -dx * forward_y + dy * forward_x;

      bool stalled = false;
      // 用里程计的接收时间累计窗口，断流不会成为停滞完成。
      const double stall_elapsed =
          std::chrono::duration<double>(odom.last_rx - push_stall_start_).count();
      if (progress < push_distance_ && stall_elapsed >= push_config_->stall_window)
      {
        const double moved = std::hypot(odom.x - push_stall_x_, odom.y - push_stall_y_);
        stalled = moved < push_config_->stall_min_displacement;
        if (stalled)
        {
          ROS_WARN("[TransportToSafeZone:%s] push stalled: moved %.3f m in %.2f s "
                   "(threshold %.3f m); complete push and lift frame",
                   name().c_str(), moved, stall_elapsed,
                   push_config_->stall_min_displacement);
        }
        push_stall_start_ = odom.last_rx;
        push_stall_x_ = odom.x;
        push_stall_y_ = odom.y;
      }
      if (progress >= push_distance_ || stalled)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kPushSettle;
        ROS_INFO("[TransportToSafeZone:%s] push done: %.3f / %.3f m reason=%s "
                 "lateral=%+.3f / %+.3f m actual_end_map=(%.3f,%.3f)",
                 name().c_str(), progress, push_distance_,
                 stalled ? "stalled" : "distance", lateral, push_target_left_, odom.x, odom.y);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(push_start_) >= push_timeout_)
      {
        char reason[128];
        std::snprintf(reason, sizeof(reason), "push timeout at %.3f / %.3f m",
                      progress, push_distance_);
        return fail(reason);
      }
      const double yaw_err = wrapPi(plan_.entry_yaw_map - world_->chassisYaw());
      const double wz = std::clamp(transport_yaw_gain_ * yaw_err,
                                   -transport_max_wz_, transport_max_wz_);
      double vx = push_speed_;
      double vy = 0.0;
      if (push_target_left_ != 0.0)
      {
        // 按纵向进度逐步完成横移，并用实际横移量修正误差。
        const double ratio = std::clamp(progress / push_distance_, 0.0, 1.0);
        const double left_speed = std::clamp(
            push_speed_ * push_target_left_ / push_distance_ +
                transport_pos_gain_ * (ratio * push_target_left_ - lateral),
            -transport_speed_, transport_speed_);
        const double c = std::cos(yaw_err);
        const double s = std::sin(yaw_err);
        vx = c * push_speed_ - s * left_speed;
        vy = s * push_speed_ + c * left_speed;
      }
      publish(vx, vy, wz);
      if (motion_planner_->lastBlocked()) return fail("planning blocked push");
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pushing %.3f / %.3f m yaw_err=%+.2f deg "
                 "lateral=%+.3f / %+.3f m cmd=(%+.3f,%+.3f)",
                 name().c_str(), progress, push_distance_, yaw_err / kDegToRad,
                 lateral, push_target_left_, vx, vy);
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
        sendServo(handoff_lift_angle_deg_);
        phase_start_ = now;
        phase_ = Phase::kHandoffLift;
        ROS_INFO("[TransportToSafeZone:%s] push finished; lift frame to "
                 "%.1f deg and settle %.2f s before handoff backoff",
                 name().c_str(), handoff_lift_angle_deg_,
                 handoff_lift_settle_);
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kPrePushAdvance:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        ROS_WARN("[TransportToSafeZone:%s] odometry stale during pre-push "
                 "swing advance; continue to push arm", name().c_str());
        publishZero();
        return beginPushArm(now);
      }
      if (secondsSince(phase_start_) >= swing_active_timeout_)
      {
        ROS_WARN("[TransportToSafeZone:%s] pre-push swing advance timeout after "
                 "%.2f s; continue to push arm", name().c_str(),
                 secondsSince(phase_start_));
        publishZero();
        return beginPushArm(now);
      }
      const auto& odom = world_->odom();
      const double forward_x = std::cos(plan_.entry_yaw_map);
      const double forward_y = std::sin(plan_.entry_yaw_map);
      const double moved =
          (odom.x - pre_push_origin_x_) * forward_x +
          (odom.y - pre_push_origin_y_) * forward_y;
      if (moved >= pre_push_swing_advance_)
      {
        publishZero();
        phase_start_ = now;
        phase_ = Phase::kPrePushSwing;
        ROS_INFO("[TransportToSafeZone:%s] pre-push swing advance done: "
                 "%.3f / %.3f m toward entry yaw %.1f deg; continue right swing",
                 name().c_str(), moved, pre_push_swing_advance_,
                 plan_.entry_yaw_map / kDegToRad);
        return BT::NodeStatus::RUNNING;
      }
      // 车体左摆后沿安全区入口方向（地图系）平移，而不是沿当前机体前向。
      const double yaw = world_->chassisYaw();
      const double c = std::cos(yaw);
      const double sn = std::sin(yaw);
      const double vx_w = pre_push_speed_ * forward_x;
      const double vy_w = pre_push_speed_ * forward_y;
      const double vx = c * vx_w + sn * vy_w;
      const double vy = -sn * vx_w + c * vy_w;
      publish(vx, vy, 0.0);
      if (motion_planner_->lastBlocked())
        return fail("planning blocked pre-push swing advance");
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pre-push swing advance %.3f / %.3f m "
                 "map_dir=(%+.2f,%+.2f) chassis_yaw=%.1f deg cmd_chassis=(%+.3f,%+.3f,0)",
                 name().c_str(), moved, pre_push_swing_advance_, forward_x,
                 forward_y, yaw / kDegToRad, vx, vy);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kPrePushSwing:
    {
      auto finishSwing = [&]() {
        publishZero();
        return beginPushArm(now);
      };
      if (!world_->odomFresh(odom_timeout_))
      {
        ROS_WARN("[TransportToSafeZone:%s] odometry stale during pre-push "
                 "swing; continue to push arm", name().c_str());
        return finishSwing();
      }
      if (secondsSince(phase_start_) >= swing_active_timeout_)
      {
        ROS_WARN("[TransportToSafeZone:%s] pre-push swing timeout after %.2f s; "
                 "continue to push arm", name().c_str(),
                 secondsSince(phase_start_));
        return finishSwing();
      }
      const double amp = swing_active_amplitude_deg_ * kDegToRad;
      // 左摆 → 右摆 → 回正并多过冲设定角度 → 回正；前推航向闭环继续修正。
      const double overshoot = pre_push_swing_overshoot_deg_ * kDegToRad;
      const double delta =
          swing_stage_ == 0 ? amp
                            : (swing_stage_ == 1
                                   ? -amp
                                   : (swing_stage_ == 2 ? overshoot : 0.0));
      const double target = wrapPi(swing_yaw0_ + delta);
      const double err = wrapPi(target - world_->chassisYaw());
      if (std::fabs(err) <= swing_active_tol_deg_ * kDegToRad)
      {
        if (swing_stage_ == 0 && !alignment_only_ &&
            pre_push_swing_advance_ > 0.0)
        {
          const auto& odom = world_->odom();
          ++swing_stage_;
          pre_push_origin_x_ = odom.x;
          pre_push_origin_y_ = odom.y;
          pre_push_origin_valid_ = true;
          publishZero();
          phase_start_ = now;
          phase_ = Phase::kPrePushAdvance;
          ROS_INFO("[TransportToSafeZone:%s] pre-push swing left reached at "
                   "map=(%.3f,%.3f); advance %.3f m toward entry yaw %.1f deg "
                   "before right swing", name().c_str(), odom.x, odom.y,
                   pre_push_swing_advance_, plan_.entry_yaw_map / kDegToRad);
          return BT::NodeStatus::RUNNING;
        }
        ++swing_stage_;
        if (swing_stage_ >= 4)
        {
          ROS_INFO("[TransportToSafeZone:%s] pre-push swing complete in "
                   "%.2f s; prepare frame lift and push", name().c_str(),
                   secondsSince(phase_start_));
          return finishSwing();
        }
        return BT::NodeStatus::RUNNING;
      }
      const double wz = std::clamp(2.5 * err,
                                   -swing_active_wz_max_, swing_active_wz_max_);
      publish(0.0, 0.0, wz);
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] pre-push swing stage=%d "
                 "yaw=%.1f target=%.1f err=%+.1f deg cmd wz=%+.3f",
                 name().c_str(), swing_stage_,
                 world_->chassisYaw() / kDegToRad, target / kDegToRad,
                 err / kDegToRad, wz);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kHandoffLift:
      publishZero();
      if (secondsSince(phase_start_) >= handoff_lift_settle_)
      {
        if (!world_->odomFresh(odom_timeout_))
        {
          return fail("odometry stale after handoff lift");
        }
        move_x0_ = world_->odom().x;
        move_y0_ = world_->odom().y;
        // 自转期间，沿入口反向在地图系持续平移。
        handoff_out_x_ = -std::cos(plan_.entry_yaw_map);
        handoff_out_y_ = -std::sin(plan_.entry_yaw_map);
        handoff_done_ = false;
        phase_start_ = last_log_ = now;
        phase_ = Phase::kHandoff;
        ROS_INFO("[TransportToSafeZone:%s] handoff spin start: map=(%.3f,%.3f) "
                 "out=(%+.3f,%+.3f) speed=%.3f m/s spin=%+.3f rad/s goal=%.3f m",
                 name().c_str(), move_x0_, move_y0_, handoff_out_x_, handoff_out_y_,
                 handoff_speed_, handoff_spin_wz_, handoff_distance_);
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
      const auto& odom = world_->odom();
      const double moved_out = (odom.x - move_x0_) * handoff_out_x_ +
                               (odom.y - move_y0_) * handoff_out_y_;
      if (moved_out >= handoff_distance_)
      {
        publishZero();
        handoff_done_ = true;
        phase_start_ = now;
        ROS_INFO("[TransportToSafeZone:%s] handoff spin done: outward=%.3f / %.3f m",
                 name().c_str(), moved_out, handoff_distance_);
        return BT::NodeStatus::RUNNING;
      }

      PoseCommand cmd;
      cmd.vx_w = static_cast<float>(handoff_speed_ * handoff_out_x_);
      cmd.vy_w = static_cast<float>(handoff_speed_ * handoff_out_y_);
      cmd.yaw = static_cast<float>(world_->chassisYaw());
      cmd.wz = static_cast<float>(handoff_spin_wz_);
      if (!motion_planner_->publish(cmd, rescue_planning::MotionMode::Retreat))
        return fail("planning blocked handoff");
      if (secondsSince(last_log_) >= 0.3)
      {
        last_log_ = now;
        ROS_INFO("[TransportToSafeZone:%s] handoff spinning: outward=%.3f / %.3f m "
                 "cmd_pose=(%+.3f,%+.3f,%+.3f,%+.3f)",
                 name().c_str(), moved_out, handoff_distance_,
                 cmd.vx_w, cmd.vy_w, cmd.yaw, cmd.wz);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kCenterSettle:
      publishZero();
      if (secondsSince(phase_start_) >= pose_settle_)
      {
        phase_ = Phase::kDone;
        setOutput("delivery_complete", true);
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
             name().c_str(), secondsSince(start_time_), static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void TransportToSafeZone::publish(double vx, double vy, double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  motion_planner_->publish(msg, phase_ == Phase::kPush ?
      rescue_planning::MotionMode::Push : rescue_planning::MotionMode::Normal);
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

bool TransportToSafeZone::evaluateContentFrame(bool& good,
                                               std::string& reason) const
{
  good = false;
  reason.clear();
  const auto& msg = world_->nearBlocks();
  if (!msg || msg->image_width <= 0 || msg->image_height <= 0)
  {
    return false;
  }

  const double width = static_cast<double>(msg->image_width);
  const double height = static_cast<double>(msg->image_height);
  struct Candidate
  {
    double u;
    double v;
    int class_id;
    double score;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(msg->detections.size());
  for (const auto& det : msg->detections)
  {
    if (det.x2 <= det.x1 || det.y2 <= det.y1 || det.score < content_check_min_score_)
    {
      continue;
    }
    const double u = 0.5 * (static_cast<double>(det.x1) + static_cast<double>(det.x2)) / width;
    const double v = 0.5 * (static_cast<double>(det.y1) + static_cast<double>(det.y2)) / height;
    if (u < 0.0 || u > 1.0 || v < content_check_min_v_ || v > 1.0 ||
        std::abs(u - content_check_center_u_) > content_check_u_tol_)
    {
      continue;
    }
    candidates.push_back({u, v, static_cast<int>(det.class_id), det.score});
  }
  if (candidates.empty())
  {
    return false;
  }

  const auto dangerous = std::find_if(
      candidates.begin(), candidates.end(),
      [](const Candidate& c) { return c.class_id == 1; });
  if (dangerous != candidates.end())
  {
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "content check: dangerous block in frame (u=%.2f, v=%.2f, score=%.2f)",
                  dangerous->u, dangerous->v, dangerous->score);
    reason = buf;
    return true;
  }

  int green_count = 0;
  int core_count = 0;
  int casualty_count = 0;
  int other_count = 0;
  int first_other_class = -1;
  for (const auto& candidate : candidates)
  {
    const bool allowed_class =
        candidate.class_id >= 0 && candidate.class_id < 32 &&
        ((target_class_mask_ >> candidate.class_id) & 1) != 0;
    if (!allowed_class)
    {
      ++other_count;
      if (first_other_class < 0)
      {
        first_other_class = candidate.class_id;
      }
      continue;
    }
    if (candidate.class_id == 0)
    {
      ++green_count;
    }
    else if (candidate.class_id == 2)
    {
      ++core_count;
    }
    else if (candidate.class_id == 3)
    {
      ++casualty_count;
    }
    else
    {
      ++other_count;
      if (first_other_class < 0)
      {
        first_other_class = candidate.class_id;
      }
    }
  }

  constexpr int kMaxMaterialCount = 3;
  constexpr int kMaxCasualtyCount = 1;
  const bool first_round = target_class_mask_ == 1;
  const int total = static_cast<int>(candidates.size());
  const int material_count = green_count + core_count;
  char buf[192];

  if (first_round)
  {
    if (total != 1 || green_count != 1)
    {
      std::snprintf(buf, sizeof(buf),
                    "content check: first round requires exactly one green "
                    "(blocks=%d green=%d core=%d casualty=%d)",
                    total, green_count, core_count, casualty_count);
      reason = buf;
      return true;
    }
    std::snprintf(buf, sizeof(buf), "first-round green=%d", green_count);
    reason = buf;
    good = true;
    return true;
  }

  if (other_count > 0)
  {
    std::snprintf(buf, sizeof(buf),
                  "content check: unexpected class %d in frame (blocks=%d)",
                  first_other_class, total);
    reason = buf;
    return true;
  }

  if (casualty_count > 0)
  {
    if (material_count > 0)
    {
      std::snprintf(buf, sizeof(buf),
                    "content check: material and casualty mixed "
                    "(material=%d casualty=%d)",
                    material_count, casualty_count);
      reason = buf;
      return true;
    }
    if (casualty_count > kMaxCasualtyCount)
    {
      std::snprintf(buf, sizeof(buf),
                    "content check: casualty count %d exceeds %d",
                    casualty_count, kMaxCasualtyCount);
      reason = buf;
      return true;
    }
    std::snprintf(buf, sizeof(buf), "casualty=%d", casualty_count);
    reason = buf;
    good = true;
    return true;
  }

  if (material_count < 1)
  {
    std::snprintf(buf, sizeof(buf),
                  "content check: no material or casualty in frame");
    reason = buf;
    return true;
  }
  if (material_count > kMaxMaterialCount)
  {
    std::snprintf(buf, sizeof(buf),
                  "content check: material count %d exceeds %d",
                  material_count, kMaxMaterialCount);
    reason = buf;
    return true;
  }

  std::snprintf(buf, sizeof(buf), "green=%d core=%d material=%d",
                green_count, core_count, material_count);
  reason = buf;
  good = true;
  return true;
}

std::optional<double> TransportToSafeZone::measurePushOffset() const
{
  const auto& config = *push_config_;
  const auto& blocks = world_->blocks();
  if (capture_target_count_ != 1 || !config.camera_available ||
      !std::isfinite(config.max_age) || config.max_age <= 0.0 ||
      !std::isfinite(config.max_left) || config.max_left <= 0.0 ||
      !std::isfinite(config.min_score) || !std::isfinite(config.max_range) ||
      !world_->blocksFresh(config.max_age) || !blocks ||
      blocks->header.frame_id != config.camera_frame)
  {
    return std::nullopt;
  }

  // 感知外参在雷达/IMU 车体系中，先把相机原点换到车头坐标系。
  const double offset = world_->chassisYawOffset();
  const double camera_forward = std::cos(offset) * config.camera_x +
                                std::sin(offset) * config.camera_y;
  const double camera_left = -std::sin(offset) * config.camera_x +
                              std::cos(offset) * config.camera_y;
  const double c = std::cos(config.camera_yaw - offset);
  const double s = std::sin(config.camera_yaw - offset);
  std::optional<double> result;
  double nearest = config.max_range;
  for (const auto& detection : blocks->detections)
  {
    if (detection.class_id != target_class_ ||
        !std::isfinite(detection.confidence) || detection.confidence < config.min_score ||
        !std::isfinite(detection.forward_m) || !std::isfinite(detection.left_m) ||
        !std::isfinite(detection.range_m) || detection.range_m <= 0.0 ||
        detection.range_m > nearest)
    {
      continue;
    }

    const double forward = camera_forward + c * detection.forward_m - s * detection.left_m;
    const double left = camera_left + s * detection.forward_m + c * detection.left_m;
    if (forward > 0.0 && std::abs(left) <= config.max_left)
    {
      nearest = detection.range_m;
      result = left;
    }
  }
  return result;
}

BT::NodeStatus TransportToSafeZone::beginPushArm(
    const std::chrono::steady_clock::time_point& now)
{
  if (!alignment_only_)
  {
    const auto block_left = measurePushOffset();
    push_target_left_ = -block_left.value_or(0.0) * push_config_->lateral_scale;
    ROS_INFO("[TransportToSafeZone:%s] push offset: measured=%d block_left=%+.3f m "
             "scale=%.2f target_left=%+.3f m",
             name().c_str(), block_left.has_value(), block_left.value_or(0.0),
             push_config_->lateral_scale, push_target_left_);
  }
  sendServo(push_angle_deg_);
  phase_start_ = now;
  phase_ = Phase::kPushArm;
  ROS_INFO("[TransportToSafeZone:%s] frame -> %.1f deg; waiting %.2f s "
           "before fixed-distance push", name().c_str(), push_angle_deg_,
           push_servo_settle_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TransportToSafeZone::beginPush()
{
  const auto now = std::chrono::steady_clock::now();
  if (!world_->odomFresh(odom_timeout_))
  {
    return fail("odometry stale before push");
  }
  const auto& odom = world_->odom();
  if (pre_push_origin_valid_)
  {
    push_x0_ = pre_push_origin_x_;
    push_y0_ = pre_push_origin_y_;
  }
  else
  {
    push_x0_ = odom.x;
    push_y0_ = odom.y;
  }
  push_stall_x_ = push_stall_y_ = odom.x;
  push_start_ = push_stall_start_ = now;
  phase_ = Phase::kPush;
  const double pre_advance =
      (odom.x - push_x0_) * std::cos(plan_.entry_yaw_map) +
      (odom.y - push_y0_) * std::sin(plan_.entry_yaw_map);
  ROS_INFO("[TransportToSafeZone:%s] push start: actual_map=(%.3f,%.3f) "
           "stage_map=(%.3f,%.3f) entry_yaw=%+.2f deg distance=%.3f m "
           "pre_advance=%+.3f m included; target_left=%+.3f m speed=%.3f m/s "
           "stall=(%.2f s,%.3f m)",
           name().c_str(), odom.x, odom.y, plan_.stage.x, plan_.stage.y,
           plan_.entry_yaw_map / kDegToRad, push_distance_, pre_advance,
           push_target_left_, push_speed_, push_config_->stall_window,
           push_config_->stall_min_displacement);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TransportToSafeZone::failContentCheck(
    const std::string& reason)
{
  if (world_->odomFresh(odom_timeout_))
  {
    const OdomInfo& odom = world_->odom();
    const double yaw = world_->chassisYaw();
    const int attempts = world_->incrementEncloseFailCount();
    if (attempts >= enclose_max_attempts_)
    {
      constexpr double kSkipAhead = 0.45;
      world_->setSkipTarget(odom.x + kSkipAhead * std::cos(yaw),
                            odom.y + kSkipAhead * std::sin(yaw));
      ROS_WARN("[TransportToSafeZone:%s] %s; enclose failed %d/%d times; "
               "skip current target near (%.2f, %.2f) and search next",
               name().c_str(), reason.c_str(), attempts,
               enclose_max_attempts_, world_->skipTargetX(),
               world_->skipTargetY());
    }
    else
    {
      ROS_WARN("[TransportToSafeZone:%s] %s; enclose failed %d/%d times",
               name().c_str(), reason.c_str(), attempts,
               enclose_max_attempts_);
    }
  }
  else
  {
    ROS_WARN("[TransportToSafeZone:%s] %s; enclose failed but odometry stale, "
             "cannot record skip point", name().c_str(), reason.c_str());
  }
  return fail(reason);
}

BT::NodeStatus TransportToSafeZone::fail(const std::string& reason)
{
  publishZero();
  ROS_ERROR("[TransportToSafeZone:%s] failure: %s (phase=%d, total=%.2f s)",
            name().c_str(), reason.c_str(), static_cast<int>(phase_),
            secondsSince(start_time_));
  phase_ = Phase::kDone;
  return BT::NodeStatus::FAILURE;
}

}  // namespace rescue_control
