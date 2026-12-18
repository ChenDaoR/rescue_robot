#include <rescue_control/servo_limits.h>
#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int32.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <string>

#include <rescue_control/PoseCommand.h>
#include <rescue_control/ServoCommand.h>
#include <rescue_control/bt_nodes/approach_block.h>
#include <rescue_control/bt_nodes/back_off.h>
#include <rescue_control/bt_nodes/bump_target.h>
#include <rescue_control/bt_nodes/capture_search.h>
#include <rescue_control/bt_nodes/departure.h>
#include <rescue_control/bt_nodes/dataset_capture.h>
#include <rescue_control/bt_nodes/fine_align.h>
#include <rescue_control/bt_nodes/frame_gate_guard.h>
#include <rescue_control/bt_nodes/gate_conditions.h>
#include <rescue_control/bt_nodes/guards.h>
#include <rescue_control/bt_nodes/log.h>
#include <rescue_control/bt_nodes/motion.h>
#include <rescue_control/bt_nodes/offset_capture.h>
#include <rescue_control/bt_nodes/post_enclose_turn.h>
#include <rescue_control/bt_nodes/retry_unless_hard_fail.h>
#include <rescue_control/bt_nodes/scatter_action.h>
#include <rescue_control/bt_nodes/search_for_target.h>
#include <rescue_control/bt_nodes/select_target.h>
#include <rescue_control/bt_nodes/servo.h>
#include <rescue_control/bt_nodes/servo_set.h>
#include <rescue_control/bt_nodes/target_source_is.h>
#include <rescue_control/bt_nodes/transport_safe_zone.h>
#include <rescue_control/decision/world_model.h>
#include <rescue_control/decision/motion_planner.h>

namespace rescue_control
{

namespace
{

const char* statusName(BT::NodeStatus status)
{
  switch (status)
  {
    case BT::NodeStatus::IDLE:
      return "IDLE";
    case BT::NodeStatus::RUNNING:
      return "RUNNING";
    case BT::NodeStatus::SUCCESS:
      return "SUCCESS";
    case BT::NodeStatus::FAILURE:
      return "FAILURE";
    case BT::NodeStatus::SKIPPED:
      return "SKIPPED";
  }
  return "UNKNOWN";
}

}  // namespace

class DecisionNode
{
public:
  DecisionNode()
    : nh_()
    , pnh_("~")
  {
    pnh_.param("tick_rate", tick_rate_, 20.0);
    pnh_.param("zero_on_abort", zero_on_abort_, true);

    // 流程零：越障出发（慢速直行 + 里程计航向闭环）。
    pnh_.param("departure_speed", departure_speed_, 0.25);
    pnh_.param("departure_reverse", departure_reverse_, true);
    world_.setDepartureReverse(departure_reverse_);
    pnh_.param("departure_distance", departure_distance_, 0.7);
    pnh_.param("departure_timeout", departure_timeout_, 20.0);
    pnh_.param("departure_yaw_kp", departure_yaw_kp_, 2.0);
    pnh_.param("departure_yaw_kd", departure_yaw_kd_, 0.10);
    pnh_.param("departure_yaw_rate_alpha", departure_yaw_rate_alpha_, 0.30);
    pnh_.param("departure_max_wz", departure_max_wz_, 0.5);
    pnh_.param("departure_deadband_deg", departure_deadband_deg_, 0.8);
    pnh_.param("departure_stop_threshold_deg", departure_stop_threshold_deg_, 8.0);
    pnh_.param("departure_rotate_max_wz", departure_rotate_max_wz_, 0.4);
    pnh_.param("departure_stop_settle", departure_stop_settle_, 0.15);
    pnh_.param("departure_exit_tol_deg", departure_exit_tol_deg_, 3.0);
    pnh_.param("departure_align_timeout", departure_align_timeout_, 5.0);

    pnh_.param("odom_topic", odom_topic_,
               std::string("/block_perception/odom_aligned"));
    pnh_.param("odom_timeout", odom_timeout_, 0.5);
    pnh_.param("chassis_yaw_offset_deg", chassis_yaw_offset_deg_, 45.5);
    world_.setChassisYawOffset(chassis_yaw_offset_deg_ * M_PI / 180.0);
    pnh_.param("cruise_speed", cruise_speed_, 0.3);
    pnh_.param("charge_distance", charge_distance_, 2.0);
    pnh_.param("servo_id", servo_id_, 2);
    pnh_.param("init_angle_deg", init_angle_deg_, 110.0);
    pnh_.param("flow3_transport_angle_deg", flow3_transport_angle_deg_, 145.0);
    pnh_.param("slam_lift_angle_deg", slam_lift_angle_deg_, 110.0);
    pnh_.param("slam_down_angle_deg", slam_down_angle_deg_, 145.0);
    pnh_.param("slam_lift_settle", slam_lift_settle_, 0.6);
    pnh_.param("slam_down_settle", slam_down_settle_, 0.8);
    pnh_.param("slam_cycles", slam_cycles_, 1);
    pnh_.param("lift_angle_deg", lift_angle_deg_, 110.0);
    pnh_.param("lift_settle", lift_settle_, 1.0);
    pnh_.param("blocks_topic", blocks_topic_,
               std::string("/block_perception/blocks_camera"));
    pnh_.param("blocks_timeout", blocks_timeout_, 0.4);
    pnh_.param("servo_gain", servo_gain_, 1.5);
    pnh_.param("servo_max_wz", servo_max_wz_, 1.0);
    pnh_.param("servo_yaw_offset_deg", servo_yaw_offset_deg_, 0.0);
    pnh_.param("servo_range_min", servo_range_min_, 0.4);
    pnh_.param("servo_range_max", servo_range_max_, 1.5);
    pnh_.param("servo_hold_gain", servo_hold_gain_, 1.0);
    pnh_.param("servo_hold_max_wz", servo_hold_max_wz_, 0.5);
    pnh_.param("near_lateral_gain", near_lateral_gain_, 1.0);
    pnh_.param("near_max_vy", near_max_vy_, 0.2);
    pnh_.param("near_vy_deadband", near_vy_deadband_, 0.01);
    pnh_.param("near_trigger_dwell", near_trigger_dwell_, 0.05);
    pnh_.param("scatter_extra_distance", scatter_extra_distance_, 0.2);
    pnh_.param("scatter_speed", scatter_speed_, 0.4);
    pnh_.param("scatter_push_timeout", scatter_push_timeout_, 3.0);

    // 打散动作：框降中间角 -> 前进 -> 原地自转一周 -> 抬回常态角。
    pnh_.param("scatter_mid_angle_deg", scatter_mid_angle_deg_, 145.0);
    pnh_.param("scatter_mid_settle", scatter_mid_settle_, 0.5);
    pnh_.param("scatter_turn_deg", scatter_turn_deg_, 360.0);
    pnh_.param("scatter_turn_wz", scatter_turn_wz_, 1.0);
    pnh_.param("scatter_turn_dir", scatter_turn_dir_, 1);
    pnh_.param("scatter_turn_timeout", scatter_turn_timeout_, 8.0);
    pnh_.param("scatter_rest_angle_deg", scatter_rest_angle_deg_, 110.0);
    pnh_.param("scatter_rest_settle", scatter_rest_settle_, 0.5);
    pnh_.param("impact_turn_west", impact_turn_west_, false);
    pnh_.param("impact_yaw_world_deg", impact_yaw_world_deg_, 180.0);
    pnh_.param("impact_turn_gain", impact_turn_gain_, 2.0);
    pnh_.param("impact_turn_tol_deg", impact_turn_tol_deg_, 3.0);

    // 流程二：后退到观测位、选目标、粗靠近。
    pnh_.param("backoff_speed", backoff_speed_, 0.15);
    pnh_.param("backoff_max_distance", backoff_max_distance_, 1.0);
    pnh_.param("backoff_view_range_min", backoff_view_range_min_, 0.7);
    pnh_.param("backoff_view_range_max", backoff_view_range_max_, 1.2);
    pnh_.param("backoff_view_lateral", backoff_view_lateral_, 0.6);
    pnh_.param("backoff_view_stable", backoff_view_stable_, 0.3);
    pnh_.param("backoff_segment_distance", backoff_segment_distance_, 0.10);
    pnh_.param("backoff_segment_settle", backoff_segment_settle_, 0.30);
    pnh_.param("backoff_view_window", backoff_view_window_, 0.60);
    pnh_.param("backoff_view_hits", backoff_view_hits_, 2);
    pnh_.param("bump_backoff_distance", bump_backoff_distance_, 0.12);
    pnh_.param("bump_backoff_speed", bump_backoff_speed_, 0.15);
    pnh_.param("bump_align_tol", bump_align_tol_, 0.05);
    pnh_.param("bump_align_timeout", bump_align_timeout_, 4.0);
    pnh_.param("bump_servo_settle", bump_servo_settle_, 0.50);
    pnh_.param("bump_distance", bump_distance_, 0.20);
    pnh_.param("bump_speed", bump_speed_, 0.35);
    pnh_.param("bump_exit_backoff", bump_exit_backoff_, 0.03);
    pnh_.param("bump_timeout", bump_timeout_, 35.0);
    pnh_.param("bump_rest_settle", bump_rest_settle_, 0.40);
    pnh_.param("bump_clear_backoff_speed", bump_clear_backoff_speed_, 0.20);
    pnh_.param("bump_clear_backoff_max", bump_clear_backoff_max_, 0.08);
    pnh_.param("bump_clear_fixed_backoff", bump_clear_fixed_backoff_, 0.08);
    pnh_.param("bump_clear_dwell", bump_clear_dwell_, 0.15);
    pnh_.param("bump_max_attempts", bump_max_attempts_, 3);
    pnh_.param("backoff_unwind_wz", backoff_unwind_wz_, 0.5);
    pnh_.param("backoff_unwind_tol_deg", backoff_unwind_tol_deg_, 1.0);
    pnh_.param("target_class_mask", target_class_mask_, 13);
    pnh_.param("capture_max_targets", capture_max_targets_, 3);
    pnh_.param("target_min_conf", target_min_conf_, 0.5);
    pnh_.param("target_range_min", target_range_min_, 0.5);
    pnh_.param("target_range_max", target_range_max_, 1.3);
    pnh_.param("target_corridor_deg", target_corridor_deg_, 35.0);
    pnh_.param("isolation_radius", isolation_radius_, 0.3);
    pnh_.param("spin_scan_class_mask", spin_scan_class_mask_, 1);
    pnh_.param("spin_scan_min_conf", spin_scan_min_conf_, 0.5);
    pnh_.param("approach_speed", approach_speed_, 0.12);
    pnh_.param("approach_gain", approach_gain_, 1.0);
    pnh_.param("approach_max_wz", approach_max_wz_, 0.6);
    pnh_.param("approach_standoff", approach_standoff_, 0.55);
    pnh_.param("approach_align_tol_deg", approach_align_tol_deg_, 5.0);
    pnh_.param("approach_align_dwell", approach_align_dwell_, 0.2);
    pnh_.param("lock_gate", lock_gate_, 0.15);
    pnh_.param("lock_timeout", lock_timeout_, 1.5);
    pnh_.param("approach_timeout", approach_timeout_, 20.0);

    // 流程二：近距校准反馈与最终套取。
    pnh_.param("fine_align_topic", fine_align_topic_,
               std::string("/decision/fine_align_feedback"));
    pnh_.param("fine_feedback_timeout", fine_feedback_timeout_, 0.3);
    pnh_.param("fine_wait_timeout", fine_wait_timeout_, 3.0);
    pnh_.param("fine_timeout", fine_timeout_, 15.0);
    pnh_.param("fine_vx_max", fine_vx_max_, 0.08);
    pnh_.param("fine_vy_max", fine_vy_max_, 0.08);
    pnh_.param("fine_wz_max", fine_wz_max_, 0.5);
    pnh_.param("fine_min_confidence", fine_min_confidence_, 0.0);
    pnh_.param("fine_stop_settle", fine_stop_settle_, 0.2);
    pnh_.param("fine_stall_window", fine_stall_window_, 1.2);
    pnh_.param("fine_stall_min_progress", fine_stall_min_progress_, 0.015);
    pnh_.param("fine_stall_pause", fine_stall_pause_, 0.8);
    pnh_.param("fine_stall_max_pauses", fine_stall_max_pauses_, 1);
    pnh_.param("fine_stall_lateral_tol", fine_stall_lateral_tol_, 0.2);
    pnh_.param("fine_blocked_backoff_distance",
               fine_blocked_backoff_distance_, 0.12);
    pnh_.param("fine_blocked_backoff_speed", fine_blocked_backoff_speed_, 0.15);
    pnh_.param("fine_blocked_backoff_timeout",
               fine_blocked_backoff_timeout_, 2.0);
    pnh_.param("gate_guard_window", gate_guard_window_, 0.5);
    pnh_.param("gate_guard_min_suitable", gate_guard_min_suitable_, 2);
    pnh_.param("gate_guard_timeout", gate_guard_timeout_, 3.0);
    pnh_.param("enclose_angle_deg", enclose_angle_deg_, 145.0);
    pnh_.param("enclose_settle", enclose_settle_, 1.0);
    pnh_.param("enclose_max_attempts", enclose_max_attempts_, 3);

    // 流程二：框内数量判定 + 自适应搜索（微调 / 前推打散 / 后退重找）。
    pnh_.param("frame_gate_topic", frame_gate_topic_,
               std::string("/decision/frame_gate_feedback"));
    pnh_.param("capture_hold_settle", capture_hold_settle_, 0.3);
    pnh_.param("capture_micro_speed", capture_micro_speed_, 0.04);
    pnh_.param("capture_micro_step_distance",
               capture_micro_step_distance_, 0.02);
    pnh_.param("capture_micro_max_steps", capture_micro_max_steps_, 3);
    pnh_.param("capture_micro_settle", capture_micro_settle_, 0.3);
    pnh_.param("capture_suitable_dwell", capture_suitable_dwell_, 0.2);
    pnh_.param("capture_confirm_min_hits", capture_confirm_min_hits_, 2);
    pnh_.param("capture_push_speed", capture_push_speed_, 0.12);
    pnh_.param("capture_push_distance", capture_push_distance_, 0.06);
    pnh_.param("capture_push_settle", capture_push_settle_, 0.2);
    pnh_.param("capture_backoff_speed", capture_backoff_speed_, 0.10);
    pnh_.param("capture_backoff_distance", capture_backoff_distance_, 0.10);
    pnh_.param("capture_backoff_settle", capture_backoff_settle_, 0.2);
    pnh_.param("capture_max_cycles", capture_max_cycles_, 3);
    pnh_.param("capture_timeout", capture_timeout_, 30.0);

    // 流程二：固定后退 + 分步扫描 + 简化框口分支。
    pnh_.param("search_turn_step_deg", search_turn_step_deg_, 0.0);
    pnh_.param("search_turn_wz", search_turn_wz_, 0.8);
    pnh_.param("search_turn_dir", search_turn_dir_, 1);
    pnh_.param("search_turn_timeout", search_turn_timeout_, 3.0);
    pnh_.param("search_scan_timeout", search_scan_timeout_, 45.0);
    pnh_.param("search_wait_timeout", search_wait_timeout_, 3.0);
    pnh_.param("gate_wait_timeout", gate_wait_timeout_, 0.5);
    pnh_.param("fine_forbidden_dwell", fine_forbidden_dwell_, 0.3);
    pnh_.param("near_search_min_conf", near_search_min_conf_, 0.4);
    pnh_.param("near_confirm_dwell", near_confirm_dwell_, 0.2);
    pnh_.param("search_lock_extra_turn_deg", search_lock_extra_turn_deg_, 10.0);
    pnh_.param("search_eval_extra_deg", search_eval_extra_deg_, 30.0);
    pnh_.param("search_eval_hfov_deg", search_eval_hfov_deg_, 86.25);
    pnh_.param("search_face_tol_deg", search_face_tol_deg_, 2.0);

    // 流程二：落框后朝其他物块反方向微转（防止框边蹭到邻块把车撑起）。
    pnh_.param("near_detections_topic", near_detections_topic_,
               std::string("/camera1/detections"));
    pnh_.param("post_enclose_enable", post_enclose_enable_, true);
    pnh_.param("post_enclose_wait_timeout", post_enclose_wait_timeout_, 1.0);
    pnh_.param("post_enclose_window", post_enclose_window_, 0.5);
    pnh_.param("post_enclose_min_hits", post_enclose_min_hits_, 2);
    pnh_.param("post_enclose_min_score", post_enclose_min_score_, 0.5);
    pnh_.param("post_enclose_class_mask", post_enclose_class_mask_, 15);
    pnh_.param("post_enclose_center_u", post_enclose_center_u_, 0.5);
    pnh_.param("post_enclose_center_v", post_enclose_center_v_, 0.77);
    pnh_.param("post_enclose_min_v", post_enclose_min_v_, 0.52);
    pnh_.param("post_enclose_deadband", post_enclose_deadband_, 0.02);
    pnh_.param("post_enclose_turn_deg", post_enclose_turn_deg_, 6.0);
    pnh_.param("post_enclose_turn_wz", post_enclose_turn_wz_, 0.25);
    pnh_.param("post_enclose_settle", post_enclose_settle_, 0.2);
    pnh_.param("post_enclose_timeout", post_enclose_timeout_, 3.0);
    pnh_.param("chassis_swing_enable", chassis_swing_enable_, true);
    pnh_.param("chassis_swing_amplitude_deg", chassis_swing_amplitude_deg_, 60.0);
    pnh_.param("chassis_swing_wz_max", chassis_swing_wz_max_, 2.0);
    pnh_.param("chassis_swing_tol_deg", chassis_swing_tol_deg_, 1.5);
    pnh_.param("chassis_swing_timeout", chassis_swing_timeout_, 8.0);
    pnh_.param("chassis_swing_normal_amplitude_deg",
               chassis_swing_normal_amplitude_deg_, 30.0);
    pnh_.param("chassis_swing_normal_wz_max",
               chassis_swing_normal_wz_max_, 1.5);
    pnh_.param("chassis_swing_normal_tol_deg",
               chassis_swing_normal_tol_deg_, 1.5);
    pnh_.param("chassis_swing_normal_timeout",
               chassis_swing_normal_timeout_, 8.0);
    pnh_.param("flow3_swing_nearby_radius", flow3_swing_nearby_radius_, 0.3);
    pnh_.param("flow3_pre_push_swing_advance",
               flow3_pre_push_swing_advance_, 0.13);
    pnh_.param("flow3_pre_push_swing_overshoot_deg",
               flow3_pre_push_swing_overshoot_deg_, 15.0);

    pnh_.param("flow3_test_target_class", flow3_test_target_class_, 0);

    // 流程三推送补偿复用感知节点的相机外参。
    auto& offset = flow3_push_config_;
    const auto perception_ns = pnh_.param<std::string>("flow3_offset_perception_ns",
                                                       "/block_perception");
    ros::NodeHandle perception_nh(perception_ns);
    double camera_yaw_deg = 0.0;
    offset.camera_available =
        perception_nh.getParam("camera_offset_x_m", offset.camera_x) &&
        perception_nh.getParam("camera_offset_y_m", offset.camera_y) &&
        perception_nh.getParam("camera_yaw_deg", camera_yaw_deg) &&
        perception_nh.getParam("aligned_frame", offset.camera_frame) &&
        !offset.camera_frame.empty() && std::isfinite(offset.camera_x) &&
        std::isfinite(offset.camera_y) && std::isfinite(camera_yaw_deg);
    offset.camera_yaw = camera_yaw_deg * M_PI / 180.0;
    pnh_.param("flow3_offset_max_age", offset.max_age, 0.3);
    pnh_.param("flow3_offset_min_score", offset.min_score, 0.5);
    pnh_.param("flow3_offset_max_range", offset.max_range, 0.8);
    pnh_.param("flow3_offset_max_left", offset.max_left, 0.15);
    pnh_.param("flow3_push_lateral_scale", offset.lateral_scale, 1.0);
    pnh_.param("flow3_push_stall_window", offset.stall_window, 1.0);
    pnh_.param("flow3_push_stall_min_displacement", offset.stall_min_displacement, 0.01);

    // 流程三：运输到本方安全区。
    pnh_.param("flow3_stage_distance", flow3_stage_distance_, 0.38);
    pnh_.param("flow3_push_distance", flow3_push_distance_, 0.5);
    pnh_.param("flow3_sub_area_offset", flow3_sub_area_offset_, 0.19);
    pnh_.param("flow3_casualty_stage_distance",
               flow3_casualty_stage_distance_, 0.38);
    pnh_.param("flow3_casualty_push_distance",
               flow3_casualty_push_distance_, 0.5);
    pnh_.param("flow3_casualty_sub_area_offset",
               flow3_casualty_sub_area_offset_, 0.19);
    pnh_.param("flow3_zone_margin", flow3_zone_margin_, 0.10);
    pnh_.param("flow3_pre_push_distance", flow3_pre_push_distance_, 0.12);
    pnh_.param("flow3_pre_push_speed", flow3_pre_push_speed_, 0.08);
    pnh_.param("flow3_transport_speed", flow3_transport_speed_, 0.30);
    pnh_.param("flow3_transport_pos_gain", flow3_transport_pos_gain_, 1.5);
    pnh_.param("flow3_transport_yaw_gain", flow3_transport_yaw_gain_, 2.0);
    pnh_.param("flow3_transport_max_wz", flow3_transport_max_wz_, 0.8);
    pnh_.param("flow3_pos_tol", flow3_pos_tol_, 0.03);
    pnh_.param("flow3_yaw_tol_deg", flow3_yaw_tol_deg_, 3.0);
    pnh_.param("flow3_map_rotation_deg", flow3_map_rotation_deg_, 0.0);
    pnh_.param("flow3_align_timeout", flow3_align_timeout_, 12.0);
    pnh_.param("flow3_pose_settle", flow3_pose_settle_, 0.3);
    pnh_.param("flow3_lift_settle", flow3_lift_settle_, 0.5);
    pnh_.param("flow3_push_angle_deg", flow3_push_angle_deg_, 135.0);
    pnh_.param("flow3_push_speed", flow3_push_speed_, 0.12);
    pnh_.param("flow3_push_timeout", flow3_push_timeout_, 8.0);
    pnh_.param("flow3_push_servo_settle", flow3_push_servo_settle_, 0.5);
    pnh_.param("flow3_push_settle", flow3_push_settle_, 0.2);
    pnh_.param("flow3_handoff_lift_angle_deg", flow3_handoff_lift_angle_deg_, 120.0);
    pnh_.param("flow3_handoff_lift_settle", flow3_handoff_lift_settle_, 0.5);
    pnh_.param("flow3_handoff_distance", flow3_handoff_distance_, 0.45);
    pnh_.param("flow3_handoff_speed", flow3_handoff_speed_, 0.15);
    pnh_.param("flow3_handoff_spin_wz", flow3_handoff_spin_wz_, 1.0);
    pnh_.param("flow3_handoff_settle", flow3_handoff_settle_, 0.2);
    pnh_.param("flow3_center_return_offset", flow3_center_return_offset_, 0.35);
    pnh_.param("flow3_timeout", flow3_timeout_, 40.0);
    // 正式套取树的 SearchForTarget 从根黑板读取这组搜索脱困参数。
    pnh_.param("gyro_escape_enable", gyro_escape_enable_, true);
    pnh_.param("gyro_escape_speed", gyro_escape_speed_, 0.25);
    pnh_.param("gyro_escape_spin_wz", gyro_escape_spin_wz_, 1.0);
    pnh_.param("gyro_escape_duration", gyro_escape_duration_, 3.0);
    pnh_.param("gyro_escape_min_progress", gyro_escape_min_progress_, 0.20);
    pnh_.param("near_zone_suppress_margin", near_zone_suppress_margin_, 0.8);

    if (tick_rate_ <= 0.0)
    {
      ROS_WARN("[decision] invalid tick_rate %.2f, using 20 Hz", tick_rate_);
      tick_rate_ = 20.0;
    }
    if (!std::isfinite(cruise_speed_) || cruise_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid cruise_speed %.3f, using 0.3 m/s",
               cruise_speed_);
      cruise_speed_ = 0.3;
    }
    if (!std::isfinite(charge_distance_) || charge_distance_ <= 0.0)
    {
      ROS_WARN("[decision] invalid charge_distance %.2f, using 2.0 m",
               charge_distance_);
      charge_distance_ = 2.0;
    }
    if (servo_id_ != 1 && servo_id_ != 2)
    {
      ROS_WARN("[decision] invalid servo_id %d, using 2", servo_id_);
      servo_id_ = 2;
    }
    if (!std::isfinite(lift_settle_) || lift_settle_ < 0.0)
    {
      ROS_WARN("[decision] invalid lift_settle %.2f, using 1.0 s",
               lift_settle_);
      lift_settle_ = 1.0;
    }
    if (!std::isfinite(odom_timeout_) || odom_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid odom_timeout %.2f, using 0.5 s",
               odom_timeout_);
      odom_timeout_ = 0.5;
    }
    if (!std::isfinite(blocks_timeout_) || blocks_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid blocks_timeout %.2f, using 0.4 s",
               blocks_timeout_);
      blocks_timeout_ = 0.4;
    }
    if (!std::isfinite(servo_gain_) || servo_gain_ <= 0.0)
    {
      ROS_WARN("[decision] invalid servo_gain %.2f, using 1.5", servo_gain_);
      servo_gain_ = 1.5;
    }
    if (!std::isfinite(servo_max_wz_) || servo_max_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid servo_max_wz %.2f, using 1.0 rad/s",
               servo_max_wz_);
      servo_max_wz_ = 1.0;
    }
    if (!std::isfinite(servo_yaw_offset_deg_))
    {
      ROS_WARN("[decision] invalid servo_yaw_offset_deg, using 0.0");
      servo_yaw_offset_deg_ = 0.0;
    }
    if (!std::isfinite(servo_range_min_) || servo_range_min_ <= 0.0 ||
        !std::isfinite(servo_range_max_) ||
        servo_range_max_ <= servo_range_min_)
    {
      ROS_WARN("[decision] invalid servo range [%.2f, %.2f], using [0.4, 1.5]",
               servo_range_min_, servo_range_max_);
      servo_range_min_ = 0.4;
      servo_range_max_ = 1.5;
    }

    if (!std::isfinite(backoff_speed_) || backoff_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid backoff_speed %.3f, using 0.15 m/s",
               backoff_speed_);
      backoff_speed_ = 0.15;
    }
    if (!std::isfinite(backoff_max_distance_) || backoff_max_distance_ < 0.0)
    {
      ROS_WARN("[decision] invalid backoff_max_distance %.2f, using 1.0 m",
               backoff_max_distance_);
      backoff_max_distance_ = 1.0;
    }
    if (!std::isfinite(backoff_view_range_min_) ||
        !std::isfinite(backoff_view_range_max_) ||
        backoff_view_range_min_ <= 0.0 ||
        backoff_view_range_max_ <= backoff_view_range_min_)
    {
      ROS_WARN("[decision] invalid backoff view range [%.2f, %.2f], "
               "using [0.7, 1.2]", backoff_view_range_min_,
               backoff_view_range_max_);
      backoff_view_range_min_ = 0.7;
      backoff_view_range_max_ = 1.2;
    }
    if (!std::isfinite(backoff_view_lateral_) || backoff_view_lateral_ <= 0.0)
    {
      ROS_WARN("[decision] invalid backoff_view_lateral %.2f, using 0.6",
               backoff_view_lateral_);
      backoff_view_lateral_ = 0.6;
    }
    if (!std::isfinite(backoff_view_stable_) || backoff_view_stable_ < 0.0)
    {
      ROS_WARN("[decision] invalid backoff_view_stable %.2f, using 0.3",
               backoff_view_stable_);
      backoff_view_stable_ = 0.3;
    }
    if (!std::isfinite(backoff_segment_distance_) ||
        backoff_segment_distance_ <= 0.0)
    {
      ROS_WARN("[decision] invalid backoff_segment_distance %.3f, using 0.10",
               backoff_segment_distance_);
      backoff_segment_distance_ = 0.10;
    }
    if (!std::isfinite(backoff_segment_settle_) ||
        backoff_segment_settle_ < 0.0)
    {
      ROS_WARN("[decision] invalid backoff_segment_settle %.2f, using 0.30",
               backoff_segment_settle_);
      backoff_segment_settle_ = 0.30;
    }
    if (!std::isfinite(backoff_view_window_) || backoff_view_window_ <= 0.0)
    {
      ROS_WARN("[decision] invalid backoff_view_window %.2f, using 0.60",
               backoff_view_window_);
      backoff_view_window_ = 0.60;
    }
    if (backoff_view_hits_ < 1)
    {
      ROS_WARN("[decision] invalid backoff_view_hits %d, using 1",
               backoff_view_hits_);
      backoff_view_hits_ = 1;
    }
    if (!std::isfinite(backoff_unwind_wz_) || backoff_unwind_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid backoff_unwind_wz %.2f, using 0.5",
               backoff_unwind_wz_);
      backoff_unwind_wz_ = 0.5;
    }
    if (!std::isfinite(backoff_unwind_tol_deg_) ||
        backoff_unwind_tol_deg_ <= 0.0 || backoff_unwind_tol_deg_ > 45.0)
    {
      ROS_WARN("[decision] invalid backoff_unwind_tol_deg %.1f, using 1.0",
               backoff_unwind_tol_deg_);
      backoff_unwind_tol_deg_ = 1.0;
    }
    if (target_class_mask_ < 0)
    {
      ROS_WARN("[decision] invalid target_class_mask %d, using 13",
               target_class_mask_);
      target_class_mask_ = 13;
    }
    if (capture_max_targets_ < 1)
    {
      ROS_WARN("[decision] invalid capture_max_targets %d, using 1",
               capture_max_targets_);
      capture_max_targets_ = 1;
    }
    if (!std::isfinite(target_min_conf_) || target_min_conf_ < 0.0 ||
        target_min_conf_ > 1.0)
    {
      ROS_WARN("[decision] invalid target_min_conf %.2f, using 0.5",
               target_min_conf_);
      target_min_conf_ = 0.5;
    }
    if (!std::isfinite(target_range_min_) ||
        !std::isfinite(target_range_max_) || target_range_min_ <= 0.0 ||
        target_range_max_ <= target_range_min_)
    {
      ROS_WARN("[decision] invalid target range [%.2f, %.2f], using [0.5, 1.3]",
               target_range_min_, target_range_max_);
      target_range_min_ = 0.5;
      target_range_max_ = 1.3;
    }
    if (!std::isfinite(target_corridor_deg_) || target_corridor_deg_ <= 0.0 ||
        target_corridor_deg_ > 180.0)
    {
      ROS_WARN("[decision] invalid target_corridor_deg %.1f, using 35",
               target_corridor_deg_);
      target_corridor_deg_ = 35.0;
    }
    if (!std::isfinite(isolation_radius_) || isolation_radius_ <= 0.0)
    {
      ROS_WARN("[decision] invalid isolation_radius %.2f, using 0.3",
               isolation_radius_);
      isolation_radius_ = 0.3;
    }
    if (spin_scan_class_mask_ < 0)
    {
      ROS_WARN("[decision] invalid spin_scan_class_mask %d, using 1",
               spin_scan_class_mask_);
      spin_scan_class_mask_ = 1;
    }
    if (!std::isfinite(spin_scan_min_conf_) || spin_scan_min_conf_ < 0.0 ||
        spin_scan_min_conf_ > 1.0)
    {
      ROS_WARN("[decision] invalid spin_scan_min_conf %.2f, using 0.5",
               spin_scan_min_conf_);
      spin_scan_min_conf_ = 0.5;
    }
    if (!std::isfinite(approach_speed_) || approach_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid approach_speed %.3f, using 0.12 m/s",
               approach_speed_);
      approach_speed_ = 0.12;
    }
    if (!std::isfinite(approach_gain_) || approach_gain_ <= 0.0)
    {
      ROS_WARN("[decision] invalid approach_gain %.2f, using 1.0",
               approach_gain_);
      approach_gain_ = 1.0;
    }
    if (!std::isfinite(approach_max_wz_) || approach_max_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid approach_max_wz %.2f, using 0.6",
               approach_max_wz_);
      approach_max_wz_ = 0.6;
    }
    if (!std::isfinite(approach_standoff_) || approach_standoff_ < 0.0)
    {
      ROS_WARN("[decision] invalid approach_standoff %.2f, using 0.55",
               approach_standoff_);
      approach_standoff_ = 0.55;
    }
    if (!std::isfinite(approach_align_tol_deg_) ||
        approach_align_tol_deg_ <= 0.0 || approach_align_tol_deg_ > 90.0)
    {
      ROS_WARN("[decision] invalid approach_align_tol_deg %.1f, using 5",
               approach_align_tol_deg_);
      approach_align_tol_deg_ = 5.0;
    }
    if (!std::isfinite(approach_align_dwell_) || approach_align_dwell_ < 0.0)
    {
      ROS_WARN("[decision] invalid approach_align_dwell %.2f, using 0.2",
               approach_align_dwell_);
      approach_align_dwell_ = 0.2;
    }
    if (!std::isfinite(lock_gate_) || lock_gate_ <= 0.0)
    {
      ROS_WARN("[decision] invalid lock_gate %.2f, using 0.15", lock_gate_);
      lock_gate_ = 0.15;
    }
    if (!std::isfinite(lock_timeout_) || lock_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid lock_timeout %.2f, using 1.5", lock_timeout_);
      lock_timeout_ = 1.5;
    }
    if (!std::isfinite(approach_timeout_) || approach_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid approach_timeout %.1f, using 20 s",
               approach_timeout_);
      approach_timeout_ = 20.0;
    }
    if (!std::isfinite(fine_feedback_timeout_) || fine_feedback_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine_feedback_timeout %.2f, using 0.3",
               fine_feedback_timeout_);
      fine_feedback_timeout_ = 0.3;
    }
    if (!std::isfinite(fine_wait_timeout_) || fine_wait_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine_wait_timeout %.2f, using 3.0",
               fine_wait_timeout_);
      fine_wait_timeout_ = 3.0;
    }
    if (!std::isfinite(fine_timeout_) || fine_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine_timeout %.1f, using 15 s", fine_timeout_);
      fine_timeout_ = 15.0;
    }
    if (!std::isfinite(fine_vx_max_) || fine_vx_max_ <= 0.0 ||
        !std::isfinite(fine_vy_max_) || fine_vy_max_ <= 0.0 ||
        !std::isfinite(fine_wz_max_) || fine_wz_max_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine velocity clamp "
               "(vx=%.3f vy=%.3f wz=%.3f), using 0.08/0.08/0.5",
               fine_vx_max_, fine_vy_max_, fine_wz_max_);
      fine_vx_max_ = 0.08;
      fine_vy_max_ = 0.08;
      fine_wz_max_ = 0.5;
    }
    if (!std::isfinite(fine_min_confidence_) || fine_min_confidence_ < 0.0 ||
        fine_min_confidence_ > 1.0)
    {
      ROS_WARN("[decision] invalid fine_min_confidence %.2f, using 0.0",
               fine_min_confidence_);
      fine_min_confidence_ = 0.0;
    }
    if (!std::isfinite(fine_stop_settle_) || fine_stop_settle_ < 0.0)
    {
      ROS_WARN("[decision] invalid fine_stop_settle %.2f, using 0.2",
               fine_stop_settle_);
      fine_stop_settle_ = 0.2;
    }
    if (!std::isfinite(fine_stall_window_) || fine_stall_window_ <= 0.0)
    {
      fine_stall_window_ = 1.2;
    }
    if (!std::isfinite(fine_stall_min_progress_) ||
        fine_stall_min_progress_ < 0.0)
    {
      fine_stall_min_progress_ = 0.015;
    }
    if (!std::isfinite(fine_stall_pause_) || fine_stall_pause_ < 0.0)
    {
      fine_stall_pause_ = 0.8;
    }
    if (fine_stall_max_pauses_ < 0)
    {
      fine_stall_max_pauses_ = 1;
    }
    if (!std::isfinite(fine_stall_lateral_tol_) ||
        fine_stall_lateral_tol_ < 0.0)
    {
      fine_stall_lateral_tol_ = 0.2;
    }
    if (!std::isfinite(fine_blocked_backoff_distance_) ||
        fine_blocked_backoff_distance_ < 0.0)
    {
      ROS_WARN("[decision] invalid fine_blocked_backoff_distance %.3f, using 0.12",
               fine_blocked_backoff_distance_);
      fine_blocked_backoff_distance_ = 0.12;
    }
    if (!std::isfinite(fine_blocked_backoff_speed_) ||
        fine_blocked_backoff_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine_blocked_backoff_speed %.3f, using 0.15",
               fine_blocked_backoff_speed_);
      fine_blocked_backoff_speed_ = 0.15;
    }
    if (!std::isfinite(fine_blocked_backoff_timeout_) ||
        fine_blocked_backoff_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid fine_blocked_backoff_timeout %.2f, using 2.0",
               fine_blocked_backoff_timeout_);
      fine_blocked_backoff_timeout_ = 2.0;
    }
    if (!std::isfinite(gate_guard_window_) || gate_guard_window_ <= 0.0)
    {
      ROS_WARN("[decision] invalid gate_guard_window %.2f, using 0.5",
               gate_guard_window_);
      gate_guard_window_ = 0.5;
    }
    if (gate_guard_min_suitable_ < 1)
    {
      ROS_WARN("[decision] invalid gate_guard_min_suitable %d, using 1",
               gate_guard_min_suitable_);
      gate_guard_min_suitable_ = 1;
    }
    if (!std::isfinite(gate_guard_timeout_) || gate_guard_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid gate_guard_timeout %.2f, using 3.0",
               gate_guard_timeout_);
      gate_guard_timeout_ = 3.0;
    }
    if (!std::isfinite(enclose_settle_) || enclose_settle_ < 0.0)
    {
      ROS_WARN("[decision] invalid enclose_settle %.2f, using 1.0",
               enclose_settle_);
      enclose_settle_ = 1.0;
    }
    if (!std::isfinite(capture_hold_settle_) || capture_hold_settle_ < 0.0)
    {
      capture_hold_settle_ = 0.3;
    }
    if (!std::isfinite(capture_micro_speed_) || capture_micro_speed_ <= 0.0)
    {
      capture_micro_speed_ = 0.04;
    }
    if (!std::isfinite(capture_micro_step_distance_) ||
        capture_micro_step_distance_ <= 0.0)
    {
      capture_micro_step_distance_ = 0.02;
    }
    if (capture_micro_max_steps_ < 0)
    {
      capture_micro_max_steps_ = 0;
    }
    if (!std::isfinite(capture_micro_settle_) || capture_micro_settle_ < 0.0)
    {
      capture_micro_settle_ = 0.3;
    }
    if (!std::isfinite(capture_suitable_dwell_) ||
        capture_suitable_dwell_ < 0.05)
    {
      capture_suitable_dwell_ = 0.2;
    }
    if (capture_confirm_min_hits_ < 1)
    {
      capture_confirm_min_hits_ = 1;
    }
    if (!std::isfinite(capture_push_speed_) || capture_push_speed_ <= 0.0)
    {
      capture_push_speed_ = 0.12;
    }
    if (!std::isfinite(capture_push_distance_) || capture_push_distance_ <= 0.0)
    {
      capture_push_distance_ = 0.06;
    }
    if (enclose_max_attempts_ < 1)
    {
      ROS_WARN("[decision] invalid enclose_max_attempts %d, using 3",
               enclose_max_attempts_);
      enclose_max_attempts_ = 3;
    }
    if (!std::isfinite(capture_push_settle_) || capture_push_settle_ < 0.0)
    {
      capture_push_settle_ = 0.2;
    }
    if (!std::isfinite(capture_backoff_speed_) || capture_backoff_speed_ <= 0.0)
    {
      capture_backoff_speed_ = 0.10;
    }
    if (!std::isfinite(capture_backoff_distance_) ||
        capture_backoff_distance_ < 0.0)
    {
      capture_backoff_distance_ = 0.10;
    }
    if (!std::isfinite(capture_backoff_settle_) ||
        capture_backoff_settle_ < 0.0)
    {
      capture_backoff_settle_ = 0.2;
    }
    if (capture_max_cycles_ < 1)
    {
      capture_max_cycles_ = 3;
    }
    if (!std::isfinite(capture_timeout_) || capture_timeout_ <= 0.0)
    {
      capture_timeout_ = 30.0;
    }
    if (!std::isfinite(search_turn_step_deg_) || search_turn_step_deg_ < 0.0)
    {
      search_turn_step_deg_ = 0.0;
    }
    if (!std::isfinite(search_turn_wz_) || search_turn_wz_ <= 0.0)
    {
      search_turn_wz_ = 0.8;
    }
    if (search_turn_dir_ != 1 && search_turn_dir_ != -1)
    {
      search_turn_dir_ = 1;
    }
    if (!std::isfinite(search_turn_timeout_) || search_turn_timeout_ <= 0.0)
    {
      search_turn_timeout_ = 3.0;
    }
    if (!std::isfinite(search_scan_timeout_) || search_scan_timeout_ <= 0.0)
    {
      search_scan_timeout_ = 45.0;
    }
    if (!std::isfinite(search_wait_timeout_) || search_wait_timeout_ <= 0.0)
    {
      search_wait_timeout_ = 3.0;
    }
    if (!std::isfinite(gate_wait_timeout_) || gate_wait_timeout_ <= 0.0)
    {
      gate_wait_timeout_ = 0.5;
    }
    if (!std::isfinite(fine_forbidden_dwell_) ||
        fine_forbidden_dwell_ < 0.0)
    {
      fine_forbidden_dwell_ = 0.3;
    }
    if (!std::isfinite(near_search_min_conf_) ||
        near_search_min_conf_ < 0.0 || near_search_min_conf_ > 1.0)
    {
      near_search_min_conf_ = 0.4;
    }
    if (!std::isfinite(near_confirm_dwell_) || near_confirm_dwell_ < 0.0)
    {
      near_confirm_dwell_ = 0.2;
    }
    if (!std::isfinite(search_lock_extra_turn_deg_) ||
        search_lock_extra_turn_deg_ < 0.0 ||
        search_lock_extra_turn_deg_ > 90.0)
    {
      search_lock_extra_turn_deg_ = 10.0;
    }
    if (!std::isfinite(search_eval_extra_deg_) || search_eval_extra_deg_ < 0.0 ||
        search_eval_extra_deg_ > 180.0)
    {
      ROS_WARN("[decision] invalid search_eval_extra_deg %.1f, using 30",
               search_eval_extra_deg_);
      search_eval_extra_deg_ = 30.0;
    }
    if (!std::isfinite(search_eval_hfov_deg_) || search_eval_hfov_deg_ <= 1.0 ||
        search_eval_hfov_deg_ >= 179.0)
    {
      ROS_WARN("[decision] invalid search_eval_hfov_deg %.1f, using 86.25",
               search_eval_hfov_deg_);
      search_eval_hfov_deg_ = 86.25;
    }
    if (!std::isfinite(search_face_tol_deg_) || search_face_tol_deg_ <= 0.0 ||
        search_face_tol_deg_ > 30.0)
    {
      ROS_WARN("[decision] invalid search_face_tol_deg %.1f, using 2.0",
               search_face_tol_deg_);
      search_face_tol_deg_ = 2.0;
    }
    if (bump_max_attempts_ < 1)
    {
      bump_max_attempts_ = 2;
    }
    if (!std::isfinite(post_enclose_wait_timeout_) ||
        post_enclose_wait_timeout_ <= 0.0)
    {
      post_enclose_wait_timeout_ = 1.0;
    }
    if (!std::isfinite(post_enclose_window_) || post_enclose_window_ <= 0.0)
    {
      post_enclose_window_ = 0.5;
    }
    if (post_enclose_min_hits_ < 1)
    {
      post_enclose_min_hits_ = 2;
    }
    if (!std::isfinite(post_enclose_min_score_) ||
        post_enclose_min_score_ < 0.0 || post_enclose_min_score_ > 1.0)
    {
      post_enclose_min_score_ = 0.5;
    }
    if (post_enclose_class_mask_ <= 0)
    {
      post_enclose_class_mask_ = 15;
    }
    if (!std::isfinite(post_enclose_center_u_) || post_enclose_center_u_ < 0.0 ||
        post_enclose_center_u_ > 1.0)
    {
      post_enclose_center_u_ = 0.5;
    }
    if (!std::isfinite(post_enclose_center_v_) || post_enclose_center_v_ < 0.0 ||
        post_enclose_center_v_ > 1.0)
    {
      post_enclose_center_v_ = 0.77;
    }
    if (!std::isfinite(post_enclose_deadband_) ||
        post_enclose_deadband_ < 0.0)
    {
      post_enclose_deadband_ = 0.02;
    }
    if (!std::isfinite(post_enclose_turn_deg_) || post_enclose_turn_deg_ <= 0.0)
    {
      post_enclose_turn_deg_ = 6.0;
    }
    if (!std::isfinite(post_enclose_turn_wz_) || post_enclose_turn_wz_ <= 0.0)
    {
      post_enclose_turn_wz_ = 0.25;
    }
    if (!std::isfinite(post_enclose_settle_) || post_enclose_settle_ < 0.0)
    {
      post_enclose_settle_ = 0.2;
    }
    if (!std::isfinite(post_enclose_timeout_) || post_enclose_timeout_ <= 0.0)
    {
      post_enclose_timeout_ = 3.0;
    }
    if (!std::isfinite(chassis_swing_amplitude_deg_) ||
        chassis_swing_amplitude_deg_ < 0.0 ||
        chassis_swing_amplitude_deg_ > 120.0)
    {
      chassis_swing_amplitude_deg_ = 60.0;
    }
    if (!std::isfinite(chassis_swing_wz_max_) || chassis_swing_wz_max_ <= 0.0)
    {
      chassis_swing_wz_max_ = 2.0;
    }
    if (!std::isfinite(chassis_swing_tol_deg_) || chassis_swing_tol_deg_ <= 0.0)
    {
      chassis_swing_tol_deg_ = 1.5;
    }
    if (!std::isfinite(chassis_swing_timeout_) || chassis_swing_timeout_ <= 0.0)
    {
      chassis_swing_timeout_ = 8.0;
    }
    if (!std::isfinite(chassis_swing_normal_amplitude_deg_) ||
        chassis_swing_normal_amplitude_deg_ < 0.0 ||
        chassis_swing_normal_amplitude_deg_ > 120.0)
    {
      chassis_swing_normal_amplitude_deg_ = 30.0;
    }
    if (!std::isfinite(chassis_swing_normal_wz_max_) ||
        chassis_swing_normal_wz_max_ <= 0.0)
    {
      chassis_swing_normal_wz_max_ = 1.5;
    }
    if (!std::isfinite(chassis_swing_normal_tol_deg_) ||
        chassis_swing_normal_tol_deg_ <= 0.0)
    {
      chassis_swing_normal_tol_deg_ = 1.5;
    }
    if (!std::isfinite(chassis_swing_normal_timeout_) ||
        chassis_swing_normal_timeout_ <= 0.0)
    {
      chassis_swing_normal_timeout_ = 8.0;
    }
    if (!std::isfinite(flow3_swing_nearby_radius_) ||
        flow3_swing_nearby_radius_ < 0.0)
    {
      ROS_WARN("[decision] invalid flow3_swing_nearby_radius %.2f, using 0.30",
               flow3_swing_nearby_radius_);
      flow3_swing_nearby_radius_ = 0.3;
    }
    if (!std::isfinite(flow3_pre_push_swing_advance_) ||
        flow3_pre_push_swing_advance_ < 0.0)
    {
      flow3_pre_push_swing_advance_ = 0.13;
    }
    if (!std::isfinite(flow3_pre_push_swing_overshoot_deg_) ||
        flow3_pre_push_swing_overshoot_deg_ < 0.0 ||
        flow3_pre_push_swing_overshoot_deg_ > 120.0)
    {
      flow3_pre_push_swing_overshoot_deg_ = 15.0;
    }

    if (!std::isfinite(departure_speed_) || departure_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_speed %.3f, using 0.25 m/s",
               departure_speed_);
      departure_speed_ = 0.25;
    }
    if (!std::isfinite(departure_distance_) || departure_distance_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_distance %.2f, using 0.7 m",
               departure_distance_);
      departure_distance_ = 0.7;
    }
    if (!std::isfinite(departure_timeout_) || departure_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_timeout %.1f, using 20 s",
               departure_timeout_);
      departure_timeout_ = 20.0;
    }
    if (!std::isfinite(departure_yaw_kp_) || departure_yaw_kp_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_yaw_kp %.2f, using 2.0",
               departure_yaw_kp_);
      departure_yaw_kp_ = 2.0;
    }
    if (!std::isfinite(departure_yaw_kd_) || departure_yaw_kd_ < 0.0)
    {
      ROS_WARN("[decision] invalid departure_yaw_kd %.2f, using 0.10",
               departure_yaw_kd_);
      departure_yaw_kd_ = 0.10;
    }
    if (!std::isfinite(departure_yaw_rate_alpha_) ||
        departure_yaw_rate_alpha_ <= 0.0 ||
        departure_yaw_rate_alpha_ > 1.0)
    {
      ROS_WARN("[decision] invalid departure_yaw_rate_alpha %.2f, using 0.30",
               departure_yaw_rate_alpha_);
      departure_yaw_rate_alpha_ = 0.30;
    }
    if (!std::isfinite(departure_max_wz_) || departure_max_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_max_wz %.2f, using 0.5",
               departure_max_wz_);
      departure_max_wz_ = 0.5;
    }
    if (!std::isfinite(departure_deadband_deg_) ||
        departure_deadband_deg_ < 0.0)
    {
      ROS_WARN("[decision] invalid departure_deadband_deg %.2f, using 0.8",
               departure_deadband_deg_);
      departure_deadband_deg_ = 0.8;
    }
    if (!std::isfinite(departure_stop_threshold_deg_) ||
        departure_stop_threshold_deg_ < 0.0)
    {
      ROS_WARN("[decision] invalid departure_stop_threshold_deg %.1f, "
               "using 8.0", departure_stop_threshold_deg_);
      departure_stop_threshold_deg_ = 8.0;
    }
    if (!std::isfinite(departure_rotate_max_wz_) ||
        departure_rotate_max_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_rotate_max_wz %.2f, using 0.4",
               departure_rotate_max_wz_);
      departure_rotate_max_wz_ = 0.4;
    }
    if (!std::isfinite(departure_stop_settle_) ||
        departure_stop_settle_ < 0.0)
    {
      ROS_WARN("[decision] invalid departure_stop_settle %.2f, using 0.15",
               departure_stop_settle_);
      departure_stop_settle_ = 0.15;
    }
    if (!std::isfinite(departure_exit_tol_deg_) ||
        departure_exit_tol_deg_ <= 0.0 || departure_exit_tol_deg_ > 45.0)
    {
      ROS_WARN("[decision] invalid departure_exit_tol_deg %.1f, using 3.0",
               departure_exit_tol_deg_);
      departure_exit_tol_deg_ = 3.0;
    }
    if (!std::isfinite(departure_align_timeout_) ||
        departure_align_timeout_ <= 0.0)
    {
      ROS_WARN("[decision] invalid departure_align_timeout %.1f, using 5 s",
               departure_align_timeout_);
      departure_align_timeout_ = 5.0;
    }
    if (!std::isfinite(servo_hold_gain_) || servo_hold_gain_ < 0.0)
    {
      ROS_WARN("[decision] invalid servo_hold_gain %.2f, using 1.0",
               servo_hold_gain_);
      servo_hold_gain_ = 1.0;
    }
    if (!std::isfinite(servo_hold_max_wz_) || servo_hold_max_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid servo_hold_max_wz %.2f, using 0.5",
               servo_hold_max_wz_);
      servo_hold_max_wz_ = 0.5;
    }
    if (!std::isfinite(near_lateral_gain_) || near_lateral_gain_ < 0.0)
    {
      ROS_WARN("[decision] invalid near_lateral_gain %.2f, using 1.0",
               near_lateral_gain_);
      near_lateral_gain_ = 1.0;
    }
    if (!std::isfinite(near_max_vy_) || near_max_vy_ <= 0.0)
    {
      ROS_WARN("[decision] invalid near_max_vy %.2f, using 0.2",
               near_max_vy_);
      near_max_vy_ = 0.2;
    }
    if (!std::isfinite(near_vy_deadband_) || near_vy_deadband_ < 0.0)
    {
      ROS_WARN("[decision] invalid near_vy_deadband %.3f, using 0.01",
               near_vy_deadband_);
      near_vy_deadband_ = 0.01;
    }
    if (!std::isfinite(near_trigger_dwell_) || near_trigger_dwell_ < 0.0)
    {
      ROS_WARN("[decision] invalid near_trigger_dwell %.2f, using 0.05",
               near_trigger_dwell_);
      near_trigger_dwell_ = 0.05;
    }
    if (!std::isfinite(scatter_extra_distance_) ||
        scatter_extra_distance_ < 0.0)
    {
      ROS_WARN("[decision] invalid scatter_extra_distance %.2f, using 0.2",
               scatter_extra_distance_);
      scatter_extra_distance_ = 0.2;
    }
    if (!std::isfinite(scatter_speed_) || scatter_speed_ <= 0.0)
    {
      ROS_WARN("[decision] invalid scatter_speed %.2f, using 0.4",
               scatter_speed_);
      scatter_speed_ = 0.4;
    }
    if (scatter_push_timeout_ <= 0.0)
    {
      scatter_push_timeout_ = 3.0;
    }
    if (scatter_mid_settle_ < 0.0)
    {
      scatter_mid_settle_ = 0.5;
    }
    if (scatter_turn_deg_ <= 0.0 || scatter_turn_deg_ > 720.0)
    {
      ROS_WARN("[decision] invalid scatter_turn_deg %.1f, using 360",
               scatter_turn_deg_);
      scatter_turn_deg_ = 360.0;
    }
    if (scatter_turn_wz_ <= 0.0)
    {
      ROS_WARN("[decision] invalid scatter_turn_wz %.2f, using 1.0",
               scatter_turn_wz_);
      scatter_turn_wz_ = 1.0;
    }
    if (scatter_turn_dir_ != 1 && scatter_turn_dir_ != -1)
    {
      ROS_WARN("[decision] invalid scatter_turn_dir %d, using +1",
               scatter_turn_dir_);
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
    if (!std::isfinite(impact_yaw_world_deg_))
    {
      impact_yaw_world_deg_ = 180.0;
    }
    if (!std::isfinite(impact_turn_gain_) || impact_turn_gain_ <= 0.0)
    {
      impact_turn_gain_ = 2.0;
    }
    if (!std::isfinite(impact_turn_tol_deg_) ||
        impact_turn_tol_deg_ <= 0.0 || impact_turn_tol_deg_ > 30.0)
    {
      impact_turn_tol_deg_ = 3.0;
    }

    // 越障阶段已经走过的距离从总充电里程里扣除，保证总里程不变。
    charge_distance_remaining_ =
        std::max(0.0, charge_distance_ - departure_distance_);
    if (departure_distance_ >= charge_distance_)
    {
      ROS_WARN("[decision] departure_distance %.2f m >= charge_distance "
               "%.2f m; charge flow will be skipped", departure_distance_,
               charge_distance_);
    }

    online_sub_ = nh_.subscribe("/vehicle/online", 10,
                                &WorldModel::onOnline, &world_);
    state_sub_ = nh_.subscribe("/vehicle/state", 10,
                               &WorldModel::onState, &world_);
    field_sub_ = nh_.subscribe("/vehicle/field_status", 10,
                               &WorldModel::onFieldStatus, &world_);
    event_sub_ = nh_.subscribe("/vehicle/event", 10,
                               &WorldModel::onEvent, &world_);
    if (!odom_topic_.empty())
    {
      odom_sub_ = nh_.subscribe(odom_topic_, 10,
                                &WorldModel::onOdom, &world_);
    }
    else
    {
      ROS_WARN("[decision] odom_topic is empty; flow1 will abort without odom");
    }
    if (!blocks_topic_.empty())
    {
      blocks_sub_ = nh_.subscribe(blocks_topic_, 5,
                                  &WorldModel::onBlocks, &world_);
    }
    else
    {
      ROS_WARN("[decision] blocks_topic is empty; visual servo disabled");
    }
    if (!fine_align_topic_.empty())
    {
      fine_align_sub_ = nh_.subscribe(fine_align_topic_, 5,
                                      &WorldModel::onFineAlign, &world_);
    }
    else
    {
      ROS_WARN("[decision] fine_align_topic is empty; flow2 fine align will "
               "time out waiting for feedback");
    }
    if (!frame_gate_topic_.empty())
    {
      frame_gate_sub_ = nh_.subscribe(frame_gate_topic_, 5,
                                      &WorldModel::onFrameGate, &world_);
    }
    else
    {
      ROS_WARN("[decision] frame_gate_topic is empty; adaptive capture search "
               "will fail waiting for feedback");
    }
    if (!near_detections_topic_.empty())
    {
      near_detections_sub_ = nh_.subscribe(
          near_detections_topic_, 5, &WorldModel::onNearBlocks, &world_);
    }
    else
    {
      ROS_WARN("[decision] near_detections_topic is empty; post-enclose nudge "
               "will be skipped");
    }

    planner_.init(nh_, pnh_, world_, flow3_map_rotation_deg_ * M_PI / 180.0,
                  search_eval_hfov_deg_ * M_PI / 180.0);
    cmd_servo_pub_ =
        nh_.advertise<rescue_control::ServoCommand>("/decision/cmd_servo", 1);
    search_mask_pub_ = nh_.advertise<std_msgs::Int32>(
        "/decision/search_target_mask", 1, true);
  }

  bool init()
  {
    const std::pair<const char*, double> angles[] = {
        {"lift_angle_deg", lift_angle_deg_},
        {"scatter_mid_angle_deg", scatter_mid_angle_deg_},
        {"scatter_rest_angle_deg", scatter_rest_angle_deg_},
        {"enclose_angle_deg", enclose_angle_deg_},
        {"flow3_push_angle_deg", flow3_push_angle_deg_},
        {"init_angle_deg", init_angle_deg_},
        {"flow3_transport_angle_deg", flow3_transport_angle_deg_},
        {"slam_lift_angle_deg", slam_lift_angle_deg_},
        {"slam_down_angle_deg", slam_down_angle_deg_},
    };
    for (const auto& angle : angles)
    {
      if (!servoAngleAllowed(servo_id_, angle.second))
      {
        ROS_FATAL("[decision] servo %d rejected %s=%.2f deg", servo_id_,
                  angle.first, angle.second);
        return false;
      }
    }
    if (slam_cycles_ < 1)
    {
      ROS_FATAL("[decision] slam_cycles must be positive");
      return false;
    }
    ROS_INFO("[decision] frame: init=%.1f rest=%.1f scatter=%.1f enclose=%.1f "
             "transport=%.1f push=%.1f", init_angle_deg_, scatter_rest_angle_deg_,
             scatter_mid_angle_deg_, enclose_angle_deg_, flow3_transport_angle_deg_,
             flow3_push_angle_deg_);
    factory_.registerNodeType<VehicleOnline>("VehicleOnline", &world_);
    factory_.registerNodeType<HostControlActive>("HostControlActive", &world_);
    factory_.registerNodeType<NotEmergedStop>("NotEmergedStop", &world_);
    factory_.registerNodeType<FieldStatusKnown>("FieldStatusKnown", &world_);
    factory_.registerNodeType<IdleAction>("Idle");
    factory_.registerNodeType<LogMessage>("LogMessage");
    factory_.registerNodeType<DatasetCapture>("DatasetCapture", pnh_);
    factory_.registerNodeType<CmdVelFor>("CmdVelFor", &planner_);
    factory_.registerNodeType<CmdVelUntilDistance>(
        "CmdVelUntilDistance", &planner_, &world_);
    factory_.registerNodeType<VisionServoCharge>(
        "VisionServoCharge", &planner_, &cmd_servo_pub_, &world_);
    factory_.registerNodeType<ServoSet>("ServoSet", &cmd_servo_pub_);
    factory_.registerNodeType<BackOffToView>(
        "BackOffToView", &planner_, &world_);
    factory_.registerNodeType<SelectTarget>("SelectTarget", &world_);
    factory_.registerNodeType<ApproachBlock>(
        "ApproachBlock", &planner_, &world_);
    factory_.registerNodeType<FineAlign>(
        "FineAlign", &planner_, &world_);
    factory_.registerNodeType<AdaptiveCaptureSearch>(
        "AdaptiveCaptureSearch", &planner_, &cmd_servo_pub_, &world_);
    factory_.registerNodeType<SearchForTarget>(
        "SearchForTarget", &planner_, &world_);
    factory_.registerNodeType<GateSuitable>("GateSuitable", &world_);
    factory_.registerNodeType<GateSeparable>("GateSeparable", &world_);
    factory_.registerNodeType<OffsetCapture>(
        "OffsetCapture", &planner_, &world_);
    factory_.registerNodeType<ScatterAction>(
        "ScatterAction", &planner_, &cmd_servo_pub_, &world_);
    factory_.registerNodeType<BumpTarget>(
        "BumpTarget", &planner_, &cmd_servo_pub_, &world_);
    factory_.registerNodeType<PostEncloseTurn>(
        "PostEncloseTurn", &planner_, &world_);
    factory_.registerNodeType<TransportToSafeZone>(
        "TransportToSafeZone", &planner_, &cmd_servo_pub_,
        &world_, &flow3_push_config_);
    factory_.registerNodeType<RetryUnlessHardFail>("RetryUnlessHardFail");
    factory_.registerNodeType<TargetSourceIs>("TargetSourceIs");
    factory_.registerNodeType<FrameGateGuard>(
        "FrameGateGuard", &world_);
    factory_.registerNodeType<DriveToFieldCenter>(
        "DriveToFieldCenter", &planner_, &world_);
    factory_.registerNodeType<DriveStraightYawHold>(
        "DriveStraightYawHold", &planner_, &world_);

    std::string tree_file;
    if (!pnh_.getParam("tree_file", tree_file) || tree_file.empty())
    {
      ROS_FATAL("[decision] parameter ~tree_file is required "
                "(use decision.launch or pass _tree_file:=.../bt/main.xml)");
      return false;
    }

    // 参数经根黑板注入 XML，动作节点不直接读 ROS 参数。
    auto blackboard = BT::Blackboard::create();
    blackboard_ = blackboard;
    bool dataset_capture_enabled = false;
    pnh_.param("dataset_capture/enabled", dataset_capture_enabled, false);
    blackboard->set("dataset_capture_enabled", dataset_capture_enabled);
    // 流程零、一中心停车测试参数，仅由独立树读取。
    double center_test_speed = 0.25;
    double center_test_pos_tol = 0.05;
    double center_test_timeout = 12.0;
    pnh_.param("center_test_speed", center_test_speed, center_test_speed);
    pnh_.param("center_test_pos_tol", center_test_pos_tol, center_test_pos_tol);
    pnh_.param("center_test_timeout", center_test_timeout, center_test_timeout);
    blackboard->set("center_test_speed", center_test_speed);
    blackboard->set("center_test_pos_tol", center_test_pos_tol);
    blackboard->set("center_test_timeout", center_test_timeout);
    blackboard->set("departure_speed", departure_speed_);
    blackboard->set("departure_reverse", departure_reverse_);
    blackboard->set("departure_distance", departure_distance_);
    blackboard->set("departure_timeout", departure_timeout_);
    blackboard->set("departure_yaw_kp", departure_yaw_kp_);
    blackboard->set("departure_yaw_kd", departure_yaw_kd_);
    blackboard->set("departure_yaw_rate_alpha", departure_yaw_rate_alpha_);
    blackboard->set("departure_max_wz", departure_max_wz_);
    blackboard->set("departure_deadband_deg", departure_deadband_deg_);
    blackboard->set("departure_stop_threshold_deg",
                    departure_stop_threshold_deg_);
    blackboard->set("departure_rotate_max_wz", departure_rotate_max_wz_);
    blackboard->set("departure_stop_settle", departure_stop_settle_);
    blackboard->set("departure_exit_tol_deg", departure_exit_tol_deg_);
    blackboard->set("departure_align_timeout", departure_align_timeout_);
    blackboard->set("charge_distance_remaining", charge_distance_remaining_);
    blackboard->set("cruise_speed", cruise_speed_);
    blackboard->set("charge_distance", charge_distance_);
    blackboard->set("servo_id", servo_id_);
    blackboard->set("init_angle_deg", init_angle_deg_);
    blackboard->set("flow3_transport_angle_deg", flow3_transport_angle_deg_);
    blackboard->set("slam_lift_angle_deg", slam_lift_angle_deg_);
    blackboard->set("slam_down_angle_deg", slam_down_angle_deg_);
    blackboard->set("slam_lift_settle", slam_lift_settle_);
    blackboard->set("slam_down_settle", slam_down_settle_);
    blackboard->set("slam_cycles", slam_cycles_);
    blackboard->set("lift_angle_deg", lift_angle_deg_);
    blackboard->set("lift_settle", lift_settle_);
    blackboard->set("odom_timeout", odom_timeout_);
    blackboard->set("blocks_timeout", blocks_timeout_);
    blackboard->set("servo_gain", servo_gain_);
    blackboard->set("servo_max_wz", servo_max_wz_);
    blackboard->set("servo_yaw_offset_deg", servo_yaw_offset_deg_);
    blackboard->set("range_min", servo_range_min_);
    blackboard->set("range_max", servo_range_max_);
    blackboard->set("hold_gain", servo_hold_gain_);
    blackboard->set("hold_max_wz", servo_hold_max_wz_);
    blackboard->set("near_lateral_gain", near_lateral_gain_);
    blackboard->set("near_max_vy", near_max_vy_);
    blackboard->set("near_vy_deadband", near_vy_deadband_);
    blackboard->set("near_trigger_dwell", near_trigger_dwell_);
    blackboard->set("near_feedback_timeout", fine_feedback_timeout_);
    blackboard->set("scatter_extra_distance", scatter_extra_distance_);
    blackboard->set("scatter_speed", scatter_speed_);
    blackboard->set("scatter_push_timeout", scatter_push_timeout_);
    blackboard->set("scatter_mid_angle_deg", scatter_mid_angle_deg_);
    blackboard->set("scatter_mid_settle", scatter_mid_settle_);
    blackboard->set("scatter_turn_deg", scatter_turn_deg_);
    blackboard->set("scatter_turn_wz", scatter_turn_wz_);
    blackboard->set("scatter_turn_dir", scatter_turn_dir_);
    blackboard->set("scatter_turn_timeout", scatter_turn_timeout_);
    blackboard->set("scatter_rest_angle_deg", scatter_rest_angle_deg_);
    blackboard->set("scatter_rest_settle", scatter_rest_settle_);
    blackboard->set("impact_turn_west", impact_turn_west_);
    blackboard->set("impact_yaw_world_deg", impact_yaw_world_deg_);
    blackboard->set("impact_turn_gain", impact_turn_gain_);
    blackboard->set("impact_turn_tol_deg", impact_turn_tol_deg_);
    blackboard->set("backoff_speed", backoff_speed_);
    blackboard->set("backoff_max_distance", backoff_max_distance_);
    blackboard->set("backoff_view_range_min", backoff_view_range_min_);
    blackboard->set("backoff_view_range_max", backoff_view_range_max_);
    blackboard->set("backoff_view_lateral", backoff_view_lateral_);
    blackboard->set("backoff_view_stable", backoff_view_stable_);
    blackboard->set("backoff_segment_distance", backoff_segment_distance_);
    blackboard->set("backoff_segment_settle", backoff_segment_settle_);
    blackboard->set("backoff_view_window", backoff_view_window_);
    blackboard->set("backoff_view_hits", backoff_view_hits_);
    blackboard->set("bump_backoff_distance", bump_backoff_distance_);
    blackboard->set("bump_backoff_speed", bump_backoff_speed_);
    blackboard->set("bump_align_tol", bump_align_tol_);
    blackboard->set("bump_align_timeout", bump_align_timeout_);
    blackboard->set("bump_servo_settle", bump_servo_settle_);
    blackboard->set("bump_distance", bump_distance_);
    blackboard->set("bump_speed", bump_speed_);
    blackboard->set("bump_exit_backoff", bump_exit_backoff_);
    blackboard->set("bump_timeout", bump_timeout_);
    blackboard->set("bump_rest_settle", bump_rest_settle_);
    blackboard->set("bump_clear_backoff_speed", bump_clear_backoff_speed_);
    blackboard->set("bump_clear_backoff_max", bump_clear_backoff_max_);
    blackboard->set("bump_clear_fixed_backoff", bump_clear_fixed_backoff_);
    blackboard->set("bump_clear_dwell", bump_clear_dwell_);
    blackboard->set("bump_max_attempts", bump_max_attempts_);
    blackboard->set("backoff_unwind_wz", backoff_unwind_wz_);
    blackboard->set("backoff_unwind_tol_deg", backoff_unwind_tol_deg_);
    blackboard->set("spin_yaw_deg", 999.0);
    blackboard->set("target_class_mask", target_class_mask_);
    blackboard->set("capture_max_targets", capture_max_targets_);
    blackboard->set("required_capture_class", -1);
    publishSearchMask(1);
    blackboard->set("target_min_conf", target_min_conf_);
    blackboard->set("target_range_min", target_range_min_);
    blackboard->set("target_range_max", target_range_max_);
    blackboard->set("target_corridor_deg", target_corridor_deg_);
    blackboard->set("isolation_radius", isolation_radius_);
    blackboard->set("spin_scan_class_mask", spin_scan_class_mask_);
    blackboard->set("spin_scan_min_conf", spin_scan_min_conf_);
    blackboard->set("approach_speed", approach_speed_);
    blackboard->set("approach_gain", approach_gain_);
    blackboard->set("approach_max_wz", approach_max_wz_);
    blackboard->set("approach_standoff", approach_standoff_);
    blackboard->set("approach_align_tol_deg", approach_align_tol_deg_);
    blackboard->set("approach_align_dwell", approach_align_dwell_);
    blackboard->set("lock_gate", lock_gate_);
    blackboard->set("lock_timeout", lock_timeout_);
    blackboard->set("approach_timeout", approach_timeout_);
    blackboard->set("fine_feedback_timeout", fine_feedback_timeout_);
    blackboard->set("fine_wait_timeout", fine_wait_timeout_);
    blackboard->set("fine_timeout", fine_timeout_);
    blackboard->set("fine_vx_max", fine_vx_max_);
    blackboard->set("fine_vy_max", fine_vy_max_);
    blackboard->set("fine_wz_max", fine_wz_max_);
    blackboard->set("fine_min_confidence", fine_min_confidence_);
    blackboard->set("fine_stop_settle", fine_stop_settle_);
    blackboard->set("fine_stall_window", fine_stall_window_);
    blackboard->set("fine_stall_min_progress", fine_stall_min_progress_);
    blackboard->set("fine_stall_pause", fine_stall_pause_);
    blackboard->set("fine_stall_max_pauses", fine_stall_max_pauses_);
    blackboard->set("fine_stall_lateral_tol", fine_stall_lateral_tol_);
    blackboard->set("fine_blocked_backoff_distance",
                    fine_blocked_backoff_distance_);
    blackboard->set("fine_blocked_backoff_speed", fine_blocked_backoff_speed_);
    blackboard->set("fine_blocked_backoff_timeout",
                    fine_blocked_backoff_timeout_);
    blackboard->set("gate_guard_window", gate_guard_window_);
    blackboard->set("gate_guard_min_suitable", gate_guard_min_suitable_);
    blackboard->set("gate_guard_timeout", gate_guard_timeout_);
    blackboard->set("enclose_angle_deg", enclose_angle_deg_);
    blackboard->set("enclose_settle", enclose_settle_);
    blackboard->set("capture_hold_settle", capture_hold_settle_);
    blackboard->set("capture_micro_speed", capture_micro_speed_);
    blackboard->set("capture_micro_step_distance",
                    capture_micro_step_distance_);
    blackboard->set("capture_micro_max_steps", capture_micro_max_steps_);
    blackboard->set("capture_micro_settle", capture_micro_settle_);
    blackboard->set("capture_suitable_dwell", capture_suitable_dwell_);
    blackboard->set("capture_confirm_min_hits", capture_confirm_min_hits_);
    blackboard->set("capture_push_speed", capture_push_speed_);
    blackboard->set("capture_push_distance", capture_push_distance_);
    blackboard->set("enclose_max_attempts", enclose_max_attempts_);
    blackboard->set("capture_push_settle", capture_push_settle_);
    blackboard->set("capture_backoff_speed", capture_backoff_speed_);
    blackboard->set("capture_backoff_distance", capture_backoff_distance_);
    blackboard->set("capture_backoff_settle", capture_backoff_settle_);
    blackboard->set("capture_max_cycles", capture_max_cycles_);
    blackboard->set("capture_timeout", capture_timeout_);
    blackboard->set("search_turn_step_deg", search_turn_step_deg_);
    blackboard->set("search_turn_wz", search_turn_wz_);
    blackboard->set("search_turn_dir", search_turn_dir_);
    blackboard->set("search_turn_timeout", search_turn_timeout_);
    blackboard->set("search_scan_timeout", search_scan_timeout_);
    blackboard->set("search_wait_timeout", search_wait_timeout_);
    blackboard->set("gate_wait_timeout", gate_wait_timeout_);
    blackboard->set("fine_forbidden_dwell", fine_forbidden_dwell_);
    blackboard->set("near_search_min_conf", near_search_min_conf_);
    blackboard->set("near_confirm_dwell", near_confirm_dwell_);
    blackboard->set("search_lock_extra_turn_deg", search_lock_extra_turn_deg_);
    blackboard->set("search_eval_extra_deg", search_eval_extra_deg_);
    blackboard->set("search_eval_hfov_deg", search_eval_hfov_deg_);
    blackboard->set("search_face_tol_deg", search_face_tol_deg_);
    blackboard->set("post_enclose_enable", post_enclose_enable_);
    blackboard->set("post_enclose_wait_timeout", post_enclose_wait_timeout_);
    blackboard->set("post_enclose_window", post_enclose_window_);
    blackboard->set("post_enclose_min_hits", post_enclose_min_hits_);
    blackboard->set("post_enclose_min_score", post_enclose_min_score_);
    blackboard->set("post_enclose_class_mask", post_enclose_class_mask_);
    blackboard->set("post_enclose_center_u", post_enclose_center_u_);
    blackboard->set("post_enclose_center_v", post_enclose_center_v_);
    blackboard->set("post_enclose_min_v", post_enclose_min_v_);
    blackboard->set("post_enclose_deadband", post_enclose_deadband_);
    blackboard->set("post_enclose_turn_deg", post_enclose_turn_deg_);
    blackboard->set("post_enclose_turn_wz", post_enclose_turn_wz_);
    blackboard->set("post_enclose_settle", post_enclose_settle_);
    blackboard->set("post_enclose_timeout", post_enclose_timeout_);
    blackboard->set("chassis_swing_enable", chassis_swing_enable_);
    blackboard->set("chassis_swing_amplitude_deg", chassis_swing_amplitude_deg_);
    blackboard->set("chassis_swing_wz_max", chassis_swing_wz_max_);
    blackboard->set("chassis_swing_tol_deg", chassis_swing_tol_deg_);
    blackboard->set("chassis_swing_timeout", chassis_swing_timeout_);
    blackboard->set("chassis_swing_normal_amplitude_deg",
                    chassis_swing_normal_amplitude_deg_);
    blackboard->set("chassis_swing_normal_wz_max",
                    chassis_swing_normal_wz_max_);
    blackboard->set("chassis_swing_normal_tol_deg",
                    chassis_swing_normal_tol_deg_);
    blackboard->set("chassis_swing_normal_timeout",
                    chassis_swing_normal_timeout_);
    blackboard->set("flow3_swing_nearby_radius", flow3_swing_nearby_radius_);
    blackboard->set("flow3_pre_push_swing_advance",
                    flow3_pre_push_swing_advance_);
    blackboard->set("flow3_pre_push_swing_overshoot_deg",
                    flow3_pre_push_swing_overshoot_deg_);
    blackboard->set("flow3_test_target_class", flow3_test_target_class_);
    blackboard->set("flow3_stage_distance", flow3_stage_distance_);
    blackboard->set("flow3_push_distance", flow3_push_distance_);
    blackboard->set("flow3_sub_area_offset", flow3_sub_area_offset_);
    blackboard->set("flow3_casualty_stage_distance",
                    flow3_casualty_stage_distance_);
    blackboard->set("flow3_casualty_push_distance",
                    flow3_casualty_push_distance_);
    blackboard->set("flow3_casualty_sub_area_offset",
                    flow3_casualty_sub_area_offset_);
    blackboard->set("flow3_zone_margin", flow3_zone_margin_);
    blackboard->set("flow3_pre_push_distance", flow3_pre_push_distance_);
    blackboard->set("flow3_pre_push_speed", flow3_pre_push_speed_);
    blackboard->set("flow3_transport_speed", flow3_transport_speed_);
    blackboard->set("flow3_transport_pos_gain", flow3_transport_pos_gain_);
    blackboard->set("flow3_transport_yaw_gain", flow3_transport_yaw_gain_);
    blackboard->set("flow3_transport_max_wz", flow3_transport_max_wz_);
    blackboard->set("flow3_pos_tol", flow3_pos_tol_);
    blackboard->set("flow3_yaw_tol_deg", flow3_yaw_tol_deg_);
    blackboard->set("flow3_map_rotation_deg", flow3_map_rotation_deg_);
    blackboard->set("flow3_align_timeout", flow3_align_timeout_);
    blackboard->set("flow3_pose_settle", flow3_pose_settle_);
    blackboard->set("flow3_lift_settle", flow3_lift_settle_);
    blackboard->set("flow3_push_angle_deg", flow3_push_angle_deg_);
    blackboard->set("flow3_push_speed", flow3_push_speed_);
    blackboard->set("flow3_push_timeout", flow3_push_timeout_);
    blackboard->set("flow3_push_servo_settle", flow3_push_servo_settle_);
    blackboard->set("flow3_push_settle", flow3_push_settle_);
    blackboard->set("flow3_handoff_lift_angle_deg", flow3_handoff_lift_angle_deg_);
    blackboard->set("flow3_handoff_lift_settle", flow3_handoff_lift_settle_);
    blackboard->set("flow3_handoff_distance", flow3_handoff_distance_);
    blackboard->set("flow3_handoff_speed", flow3_handoff_speed_);
    blackboard->set("flow3_handoff_spin_wz", flow3_handoff_spin_wz_);
    blackboard->set("flow3_handoff_settle", flow3_handoff_settle_);
    blackboard->set("flow3_center_return_offset", flow3_center_return_offset_);
    blackboard->set("return_to_center", false);
    blackboard->set("delivery_complete", false);
    blackboard->set("first_delivery_complete", false);
    blackboard->set("capture_target_count", 1);
    blackboard->set("flow3_timeout", flow3_timeout_);
    blackboard->set("gyro_escape_enable", gyro_escape_enable_);
    blackboard->set("gyro_escape_speed", gyro_escape_speed_);
    blackboard->set("gyro_escape_spin_wz", gyro_escape_spin_wz_);
    blackboard->set("gyro_escape_duration", gyro_escape_duration_);
    blackboard->set("gyro_escape_min_progress", gyro_escape_min_progress_);
    blackboard->set("near_zone_suppress_margin", near_zone_suppress_margin_);
    blackboard->set("zone_valid", false);
    blackboard->set("zone_x_min", 0.0);
    blackboard->set("zone_x_max", 0.0);
    blackboard->set("zone_y_min", 0.0);
    blackboard->set("zone_y_max", 0.0);
    blackboard->set("search_hard_fail", false);

    try
    {
      tree_ = std::make_unique<BT::Tree>(
          factory_.createTreeFromFile(tree_file, blackboard));
    }
    catch (const std::exception& e)
    {
      ROS_FATAL("[decision] failed to load tree [%s]: %s",
                tree_file.c_str(), e.what());
      return false;
    }

    ROS_INFO("[decision] loaded tree: %s", tree_file.c_str());
    ROS_INFO("[decision] params: cruise_speed=%.3f m/s charge_distance=%.2f m "
             "charge_remaining=%.2f m departure_distance=%.2f m "
             "odom_timeout=%.2f s odom_topic=%s",
             cruise_speed_, charge_distance_, charge_distance_remaining_,
             departure_distance_, odom_timeout_, odom_topic_.c_str());
    ROS_INFO("[decision] chassis yaw offset=%.1f deg (odom body -> chassis, "
             "left positive); absolute headings use odom.yaw + offset",
             chassis_yaw_offset_deg_);
    ROS_INFO("[decision] flow0 departure: speed=%.3f m/s reverse=%d "
             "distance=%.2f m kp=%.2f kd=%.2f max_wz=%.2f "
             "stop_threshold=%.1f deg rotate_max_wz=%.2f exit_tol=%.1f deg "
             "timeout=%.1f s",
             departure_speed_, departure_reverse_ ? 1 : 0,
             departure_distance_, departure_yaw_kp_, departure_yaw_kd_,
             departure_max_wz_, departure_stop_threshold_deg_,
             departure_rotate_max_wz_, departure_exit_tol_deg_,
             departure_timeout_);
    ROS_INFO("[decision] lift params: servo_id=%d lift_angle=%.1f deg "
             "lift_settle=%.2f s", servo_id_, lift_angle_deg_, lift_settle_);
    ROS_INFO("[decision] servo params: gain=%.2f max_wz=%.2f rad/s "
             "yaw_offset=%.1f deg blocks_timeout=%.2f s blocks_topic=%s "
             "range=[%.2f, %.2f] m hold_gain=%.2f hold_max_wz=%.2f rad/s",
             servo_gain_, servo_max_wz_, servo_yaw_offset_deg_,
             blocks_timeout_, blocks_topic_.c_str(), servo_range_min_,
             servo_range_max_, servo_hold_gain_, servo_hold_max_wz_);
    ROS_INFO("[decision] flow1 near servo: lateral_gain=%.2f max_vy=%.2f m/s "
             "deadband=%.3f trigger_dwell=%.2f s",
             near_lateral_gain_, near_max_vy_, near_vy_deadband_,
             near_trigger_dwell_);
    ROS_INFO("[decision] flow1 scatter: push=%.2f m at %.2f m/s, "
             "frame=%.1f deg settle=%.2f s, spin=%.1f deg at %.2f rad/s dir=%d "
             "timeout=%.1f s, rest=%.1f deg settle=%.2f s",
             scatter_extra_distance_, scatter_speed_, scatter_mid_angle_deg_,
             scatter_mid_settle_, scatter_turn_deg_, scatter_turn_wz_,
             scatter_turn_dir_, scatter_turn_timeout_, scatter_rest_angle_deg_,
             scatter_rest_settle_);
    ROS_INFO("[decision] flow1 impact turn: west_turn=%s world_yaw=%.1f deg "
             "gain=%.2f tol=%.1f deg map_rotation=%.1f deg",
             impact_turn_west_ ? "on" : "off", impact_yaw_world_deg_,
             impact_turn_gain_, impact_turn_tol_deg_, flow3_map_rotation_deg_);
    ROS_INFO("[decision] flow2 search: retreat=%.3f m at %.3f m/s "
             "settle=%.2f s observe=%.2f s hits>=%d; turn step=%.1f deg "
             "(<=0 auto corridor/2) wz=%.2f dir=%d timeout=%.1f s "
             "scan_timeout=%.1f s; near(conf>=%.2f dwell=%.2f s) "
             "lock_extra_turn=%.1f deg",
             backoff_max_distance_, backoff_speed_,
             backoff_segment_settle_, backoff_view_window_,
             backoff_view_hits_, search_turn_step_deg_, search_turn_wz_,
             search_turn_dir_, search_turn_timeout_, search_scan_timeout_,
             near_search_min_conf_, near_confirm_dwell_,
             search_lock_extra_turn_deg_);
    ROS_INFO("[decision] flow2 target: mask=0x%02x conf>=%.2f "
             "range=[%.2f, %.2f] m corridor=%.1f deg isolation=%.2f m",
             target_class_mask_, target_min_conf_, target_range_min_,
             target_range_max_, target_corridor_deg_, isolation_radius_);
    ROS_INFO("[decision] flow2 post-enclose nudge: enable=%d topic=%s "
             "window=%.2f s hits>=%d score>=%.2f mask=0x%02x "
             "center=(%.2f, %.2f) deadband=%.3f turn=%.1f deg at %.2f rad/s "
             "settle=%.2f s timeout=%.1f s",
             post_enclose_enable_ ? 1 : 0, near_detections_topic_.c_str(),
             post_enclose_window_, post_enclose_min_hits_,
             post_enclose_min_score_, post_enclose_class_mask_,
             post_enclose_center_u_, post_enclose_center_v_,
             post_enclose_deadband_, post_enclose_turn_deg_,
             post_enclose_turn_wz_, post_enclose_settle_,
             post_enclose_timeout_);
    ROS_INFO("[decision] chassis swing: enable=%d first=(%.1f deg, %.2f rad/s, "
             "tol %.2f deg, timeout %.1f s) later=(%.1f deg, %.2f rad/s, "
             "tol %.2f deg, timeout %.1f s)",
             chassis_swing_enable_ ? 1 : 0, chassis_swing_amplitude_deg_,
             chassis_swing_wz_max_, chassis_swing_tol_deg_,
             chassis_swing_timeout_, chassis_swing_normal_amplitude_deg_,
             chassis_swing_normal_wz_max_, chassis_swing_normal_tol_deg_,
             chassis_swing_normal_timeout_);
    ROS_INFO("[decision] flow3 transport: stage=%.3f m push=%.3f m "
             "sub=%+.3f m margin=%.2f map_rot=%.1f deg; casualty stage=%.3f m "
             "push=%.3f m sub=%+.3f m; pre-push %.3f m at "
             "%.3f m/s; swing nearby radius %.2f m; pre-push swing advance %.3f m, overshoot %.1f deg; transport %.3f m/s gain=(%.2f, %.2f) "
             "pos_tol=%.3f yaw_tol=%.1f; push %.1f deg at %.3f m/s "
             "timeout=%.1f; handoff %.3f m at %.3f m/s; near_zone_margin=%.2f; "
             "timeout=%.1f s",
             flow3_stage_distance_, flow3_push_distance_,
             flow3_sub_area_offset_, flow3_zone_margin_,
             flow3_map_rotation_deg_, flow3_casualty_stage_distance_,
             flow3_casualty_push_distance_, flow3_casualty_sub_area_offset_,
             flow3_pre_push_distance_, flow3_pre_push_speed_,
             flow3_swing_nearby_radius_, flow3_pre_push_swing_advance_,
             flow3_pre_push_swing_overshoot_deg_,
             flow3_transport_speed_, flow3_transport_pos_gain_,
             flow3_transport_yaw_gain_, flow3_pos_tol_,
             flow3_yaw_tol_deg_, flow3_push_angle_deg_,
             flow3_push_speed_, flow3_push_timeout_, flow3_handoff_distance_,
             flow3_handoff_speed_, near_zone_suppress_margin_,
             flow3_timeout_);
    ROS_INFO("[decision] flow2 approach: speed=%.3f m/s gain=%.2f max_wz=%.2f "
             "standoff=%.2f m align_tol=%.1f deg lock_gate=%.2f m "
             "lock_timeout=%.2f s", approach_speed_, approach_gain_,
             approach_max_wz_, approach_standoff_, approach_align_tol_deg_,
             lock_gate_, lock_timeout_);
    ROS_INFO("[decision] flow2 fine align: topic=%s feedback_timeout=%.2f s "
             "wait=%.2f s timeout=%.1f s clamp=(%.3f, %.3f, %.3f) "
             "min_conf=%.2f stop_settle=%.2f s stall=(%.2f s, %.3f, "
             "pause %.2f s x%d, u<=%.2f) blocked_backoff=(%.2f m, %.2f m/s, "
             "%.2f s)", fine_align_topic_.c_str(),
             fine_feedback_timeout_, fine_wait_timeout_, fine_timeout_,
             fine_vx_max_, fine_vy_max_, fine_wz_max_, fine_min_confidence_,
             fine_stop_settle_, fine_stall_window_, fine_stall_min_progress_,
             fine_stall_pause_, fine_stall_max_pauses_,
             fine_stall_lateral_tol_, fine_blocked_backoff_distance_,
             fine_blocked_backoff_speed_, fine_blocked_backoff_timeout_);
    ROS_INFO("[decision] flow2 gate guard: window=%.2f s min_suitable=%d "
             "timeout=%.1f s", gate_guard_window_, gate_guard_min_suitable_,
             gate_guard_timeout_);
    ROS_INFO("[decision] flow2 enclose: angle=%.1f deg settle=%.2f s",
             enclose_angle_deg_, enclose_settle_);
    ROS_INFO("[decision] flow2 capture: topic=%s hold_settle=%.2f s "
             "offset(speed=%.3f step=%.3f max=%d settle=%.2f) "
             "scatter(backoff=%.3f m, frame=%.1f deg, push=%.3f m, "
             "spin=%.1f deg, rest=%.1f deg) "
             "search(turn=%.1f deg wz=%.2f dir=%d timeout=%.1f s scan=%.1f s) "
             "gate_wait=%.2f s forbidden_dwell=%.2f s",
             frame_gate_topic_.c_str(), capture_hold_settle_,
             capture_micro_speed_, capture_micro_step_distance_,
             capture_micro_max_steps_, capture_micro_settle_,
             capture_backoff_distance_, scatter_mid_angle_deg_,
             capture_push_distance_, scatter_turn_deg_,
             scatter_rest_angle_deg_, search_turn_step_deg_, search_turn_wz_,
             search_turn_dir_, search_turn_timeout_, search_scan_timeout_,
             gate_wait_timeout_, fine_forbidden_dwell_);
    ROS_INFO("[decision] flow2 bump: backoff=%.3f m at %.3f m/s align_tol=%.3f "
             "align_timeout=%.1f s servo_settle=%.2f s push=%.3f m at %.3f m/s "
             "exit_backoff=%.3f m rest_settle=%.2f s clear(backoff_speed=%.3f "
             "max=%.3f fixed=%.3f m dwell=%.2f s max_attempts=%d) timeout=%.1f s",
             bump_backoff_distance_, bump_backoff_speed_, bump_align_tol_,
             bump_align_timeout_, bump_servo_settle_, bump_distance_,
             bump_speed_, bump_exit_backoff_, bump_rest_settle_,
             bump_clear_backoff_speed_, bump_clear_backoff_max_,
             bump_clear_fixed_backoff_, bump_clear_dwell_, bump_max_attempts_,
             bump_timeout_);
    return true;
  }

  void start()
  {
    map_timer_ = nh_.createTimer(ros::Duration(1.0), [this](const ros::TimerEvent&) { planner_.publishMap(); });
    timer_ = nh_.createTimer(ros::Duration(1.0 / tick_rate_),
                             &DecisionNode::onTick, this);
  }

  void shutdownCleanup()
  {
    if (tree_)
    {
      tree_->haltTree();
    }
    publishZero();
  }

private:
  // 与树内守卫同义的独立检查；树外看门狗不依赖 BT 的返回值。
  std::string unsafeReason() const
  {
    if (!world_.online())
    {
      return "vehicle offline";
    }
    if (world_.estopped())
    {
      return "emergency stop latched (restart node to clear)";
    }
    if (world_.source() != 1)
    {
      const uint8_t src = world_.source();
      const char* name =
          src == 0 ? "rc" : (src == 2 ? "force-stop" : "unknown");
      return "control source is not HOST (source=" + std::to_string(src) +
             "/" + name + ")";
    }
    if (!world_.fieldKnown())
    {
      return "FIELD_STATUS not received";
    }
    return {};
  }

  void publishZero()
  {
    planner_.publish(geometry_msgs::Twist());
  }

  void publishSearchMask(int mask)
  {
    if (mask == published_search_mask_)
    {
      return;
    }
    std_msgs::Int32 msg;
    msg.data = mask;
    search_mask_pub_.publish(msg);
    published_search_mask_ = mask;
    ROS_INFO("[decision] search target mask -> 0x%02x", mask);
  }

  void onTick(const ros::TimerEvent&)
  {
    if (!tree_ || fatal_)
    {
      return;
    }

    planner_.publishTargets();
    const std::string reason = unsafeReason();
    if (!reason.empty())
    {
      if (armed_)
      {
        armed_ = false;
        last_idle_reason_ = reason;
        tree_->haltTree();
        if (zero_on_abort_)
        {
          publishZero();
        }
        ROS_WARN("[decision] ABORT: %s", reason.c_str());
      }
      else if (reason != last_idle_reason_)
      {
        last_idle_reason_ = reason;
        ROS_INFO("[decision] IDLE: waiting (%s)", reason.c_str());
      }
      return;
    }

    if (!armed_)
    {
      armed_ = true;
      last_idle_reason_.clear();
      ROS_INFO("[decision] ARMED: spawn=%u safe_zone=%u",
               static_cast<unsigned>(world_.field().spawn_id),
               static_cast<unsigned>(world_.field().safe_zone));
    }

    try
    {
      bool first_done = false;
      if (blackboard_)
      {
        const bool got_first =
            blackboard_->get("first_delivery_complete", first_done);
        (void)got_first;
      }
      // 首轮完成投放并回场后，切换到主循环目标类别掩码。
      publishSearchMask(first_done ? target_class_mask_ : 1);
      const BT::NodeStatus status = tree_->tickOnce();
      if (status != last_status_)
      {
        last_status_ = status;
        ROS_INFO("[decision] tree status -> %s", statusName(status));
      }
      if (status == BT::NodeStatus::FAILURE)
      {
        ROS_ERROR("[decision] tree FAILURE; mission stopped (restart the node "
                  "to run again)");
        fatal_ = true;
        timer_.stop();
        tree_->haltTree();
        publishZero();
      }
    }
    catch (const std::exception& e)
    {
      fatal_ = true;
      timer_.stop();
      tree_->haltTree();
      publishZero();
      ROS_ERROR("[decision] tree tick failed: %s; stopped", e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  // 订阅者持有 &world_，因此 world_ 必须声明在订阅者之前（更晚析构）。
  WorldModel world_;
  ros::Subscriber online_sub_;
  ros::Subscriber state_sub_;
  ros::Subscriber field_sub_;
  ros::Subscriber event_sub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber blocks_sub_;
  ros::Subscriber fine_align_sub_;
  ros::Subscriber frame_gate_sub_;
  ros::Subscriber near_detections_sub_;
  MotionPlanner planner_;
  ros::Timer map_timer_;
  ros::Publisher cmd_servo_pub_;
  ros::Publisher search_mask_pub_;
  BT::Blackboard::Ptr blackboard_;
  int published_search_mask_ = 0;
  ros::Timer timer_;

  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;

  double tick_rate_ = 20.0;
  bool zero_on_abort_ = true;

  double departure_speed_ = 0.25;
  bool departure_reverse_ = true;
  double departure_distance_ = 0.7;
  double departure_timeout_ = 20.0;
  double departure_yaw_kp_ = 2.0;
  double departure_yaw_kd_ = 0.10;
  double departure_yaw_rate_alpha_ = 0.30;
  double departure_max_wz_ = 0.5;
  double departure_deadband_deg_ = 0.8;
  double departure_stop_threshold_deg_ = 8.0;
  double departure_rotate_max_wz_ = 0.4;
  double departure_stop_settle_ = 0.15;
  double departure_exit_tol_deg_ = 3.0;
  double departure_align_timeout_ = 5.0;
  double charge_distance_remaining_ = 0.0;
  std::string odom_topic_;
  double odom_timeout_ = 0.5;
  // 雷达/IMU 相对底盘的安装偏角（deg，左正）。odom_aligned 报的是雷达 yaw，
  // 底盘绝对朝向 = odom yaw + 这个偏角。实车相机与底盘同向、雷达斜装约 45.5°。
  double chassis_yaw_offset_deg_ = 45.5;
  double cruise_speed_ = 0.3;
  double charge_distance_ = 2.0;
  int servo_id_ = 2;
  double init_angle_deg_ = 110.0;
  double flow3_transport_angle_deg_ = 145.0;
  double slam_lift_angle_deg_ = 110.0;
  double slam_down_angle_deg_ = 145.0;
  double slam_lift_settle_ = 0.6;
  double slam_down_settle_ = 0.8;
  int slam_cycles_ = 1;
  double lift_angle_deg_ = 110.0;
  double lift_settle_ = 1.0;
  std::string blocks_topic_;
  double blocks_timeout_ = 0.4;
  double servo_gain_ = 1.5;
  double servo_max_wz_ = 1.0;
  double servo_yaw_offset_deg_ = 0.0;
  double servo_range_min_ = 0.4;
  double servo_range_max_ = 1.5;
  double servo_hold_gain_ = 1.0;
  double servo_hold_max_wz_ = 0.5;
  double near_lateral_gain_ = 1.0;
  double near_max_vy_ = 0.2;
  double near_vy_deadband_ = 0.01;
  double near_trigger_dwell_ = 0.05;
  double scatter_extra_distance_ = 0.2;
  double scatter_speed_ = 0.4;
  double scatter_push_timeout_ = 3.0;
  double scatter_mid_angle_deg_ = 145.0;
  double scatter_mid_settle_ = 0.5;
  double scatter_turn_deg_ = 360.0;
  double scatter_turn_wz_ = 1.0;
  int scatter_turn_dir_ = 1;
  double scatter_turn_timeout_ = 8.0;
  double scatter_rest_angle_deg_ = 110.0;
  double scatter_rest_settle_ = 0.5;
  bool impact_turn_west_ = false;
  double impact_yaw_world_deg_ = 180.0;
  double impact_turn_gain_ = 2.0;
  double impact_turn_tol_deg_ = 3.0;

  double backoff_speed_ = 0.15;
  double backoff_max_distance_ = 1.0;
  double bump_backoff_distance_ = 0.12;
  double bump_backoff_speed_ = 0.15;
  double bump_align_tol_ = 0.05;
  double bump_align_timeout_ = 4.0;
  double bump_servo_settle_ = 0.50;
  double bump_distance_ = 0.20;
  double bump_speed_ = 0.35;
  double bump_exit_backoff_ = 0.03;
  double bump_timeout_ = 35.0;
  double bump_rest_settle_ = 0.40;
  double bump_clear_backoff_speed_ = 0.20;
  double bump_clear_backoff_max_ = 0.08;
  double bump_clear_fixed_backoff_ = 0.08;
  double bump_clear_dwell_ = 0.15;
  int bump_max_attempts_ = 3;
  double backoff_view_range_min_ = 0.7;
  double backoff_view_range_max_ = 1.2;
  double backoff_view_lateral_ = 0.6;
  double backoff_view_stable_ = 0.3;
  double backoff_segment_distance_ = 0.10;
  double backoff_segment_settle_ = 0.30;
  double backoff_view_window_ = 0.60;
  int backoff_view_hits_ = 2;
  double backoff_unwind_wz_ = 0.5;
  double backoff_unwind_tol_deg_ = 1.0;
  int target_class_mask_ = 13;
  int capture_max_targets_ = 3;
  double target_min_conf_ = 0.5;
  double target_range_min_ = 0.5;
  double target_range_max_ = 1.3;
  double target_corridor_deg_ = 35.0;
  double isolation_radius_ = 0.3;
  int spin_scan_class_mask_ = 1;
  double spin_scan_min_conf_ = 0.5;
  double approach_speed_ = 0.12;
  double approach_gain_ = 1.0;
  double approach_max_wz_ = 0.6;
  double approach_standoff_ = 0.55;
  double approach_align_tol_deg_ = 5.0;
  double approach_align_dwell_ = 0.2;
  double lock_gate_ = 0.15;
  double lock_timeout_ = 1.5;
  double approach_timeout_ = 20.0;

  std::string fine_align_topic_;
  double fine_feedback_timeout_ = 0.3;
  double fine_wait_timeout_ = 3.0;
  double fine_timeout_ = 15.0;
  double fine_vx_max_ = 0.08;
  double fine_vy_max_ = 0.08;
  double fine_wz_max_ = 0.5;
  double fine_min_confidence_ = 0.0;
  double fine_stop_settle_ = 0.2;
  double fine_stall_window_ = 1.2;
  double fine_stall_min_progress_ = 0.015;
  double fine_stall_pause_ = 0.8;
  int fine_stall_max_pauses_ = 1;
  double fine_stall_lateral_tol_ = 0.2;
  double fine_blocked_backoff_distance_ = 0.12;
  double fine_blocked_backoff_speed_ = 0.15;
  double fine_blocked_backoff_timeout_ = 2.0;
  double gate_guard_window_ = 0.5;
  int gate_guard_min_suitable_ = 2;
  double gate_guard_timeout_ = 3.0;
  double enclose_angle_deg_ = 145.0;
  double enclose_settle_ = 1.0;

  std::string frame_gate_topic_;
  double capture_hold_settle_ = 0.3;
  double capture_micro_speed_ = 0.04;
  double capture_micro_step_distance_ = 0.02;
  int capture_micro_max_steps_ = 3;
  double capture_micro_settle_ = 0.3;
  double capture_suitable_dwell_ = 0.2;
  int capture_confirm_min_hits_ = 2;
  double capture_push_speed_ = 0.12;
  double capture_push_distance_ = 0.06;
  int enclose_max_attempts_ = 3;
  double capture_push_settle_ = 0.2;
  double capture_backoff_speed_ = 0.10;
  double capture_backoff_distance_ = 0.10;
  double capture_backoff_settle_ = 0.2;
  int capture_max_cycles_ = 3;
  double capture_timeout_ = 30.0;
  double search_turn_step_deg_ = 0.0;
  double search_turn_wz_ = 0.8;
  int search_turn_dir_ = 1;
  double search_turn_timeout_ = 3.0;
  double search_scan_timeout_ = 45.0;
  double search_wait_timeout_ = 3.0;
  double gate_wait_timeout_ = 0.5;
  double fine_forbidden_dwell_ = 0.3;
  double near_search_min_conf_ = 0.4;
  double near_confirm_dwell_ = 0.2;
  double search_lock_extra_turn_deg_ = 10.0;
  double search_eval_extra_deg_ = 30.0;
  double search_eval_hfov_deg_ = 86.25;
  double search_face_tol_deg_ = 2.0;
  std::string near_detections_topic_ = "/camera1/detections";
  bool post_enclose_enable_ = true;
  double post_enclose_wait_timeout_ = 1.0;
  double post_enclose_window_ = 0.5;
  int post_enclose_min_hits_ = 2;
  double post_enclose_min_score_ = 0.5;
  int post_enclose_class_mask_ = 15;
  double post_enclose_center_u_ = 0.5;
  double post_enclose_center_v_ = 0.77;
  double post_enclose_min_v_ = 0.52;
  double post_enclose_deadband_ = 0.02;
  double post_enclose_turn_deg_ = 6.0;
  double post_enclose_turn_wz_ = 0.25;
  double post_enclose_settle_ = 0.2;
  double post_enclose_timeout_ = 3.0;
  bool chassis_swing_enable_ = true;
  double chassis_swing_amplitude_deg_ = 60.0;
  double chassis_swing_wz_max_ = 2.0;
  double chassis_swing_tol_deg_ = 1.5;
  double chassis_swing_timeout_ = 8.0;
  double chassis_swing_normal_amplitude_deg_ = 30.0;
  double chassis_swing_normal_wz_max_ = 1.5;
  double chassis_swing_normal_tol_deg_ = 1.5;
  double chassis_swing_normal_timeout_ = 8.0;
  int flow3_test_target_class_ = 0;
  TransportPushConfig flow3_push_config_;
  double flow3_stage_distance_ = 0.38;
  double flow3_push_distance_ = 0.5;
  double flow3_sub_area_offset_ = 0.19;
  double flow3_casualty_stage_distance_ = 0.38;
  double flow3_casualty_push_distance_ = 0.5;
  double flow3_casualty_sub_area_offset_ = 0.19;
  double flow3_zone_margin_ = 0.10;
  double flow3_pre_push_distance_ = 0.12;
  double flow3_pre_push_speed_ = 0.08;
  double flow3_swing_nearby_radius_ = 0.3;
  double flow3_pre_push_swing_advance_ = 0.13;
  double flow3_pre_push_swing_overshoot_deg_ = 15.0;
  double flow3_transport_speed_ = 0.30;
  double flow3_transport_pos_gain_ = 1.5;
  double flow3_transport_yaw_gain_ = 2.0;
  double flow3_transport_max_wz_ = 0.8;
  double flow3_pos_tol_ = 0.03;
  double flow3_yaw_tol_deg_ = 3.0;
  double flow3_map_rotation_deg_ = 0.0;
  double flow3_align_timeout_ = 12.0;
  double flow3_pose_settle_ = 0.3;
  double flow3_lift_settle_ = 0.5;
  double flow3_push_angle_deg_ = 135.0;
  double flow3_push_speed_ = 0.12;
  double flow3_push_timeout_ = 8.0;
  double flow3_push_servo_settle_ = 0.5;
  double flow3_push_settle_ = 0.2;
  double flow3_handoff_lift_angle_deg_ = 120.0;
  double flow3_handoff_lift_settle_ = 0.5;
  double flow3_handoff_distance_ = 0.45;
  double flow3_handoff_speed_ = 0.15;
  double flow3_handoff_spin_wz_ = 1.0;
  double flow3_handoff_settle_ = 0.2;
  double flow3_center_return_offset_ = 0.35;
  double flow3_timeout_ = 40.0;
  bool gyro_escape_enable_ = true;
  double gyro_escape_speed_ = 0.25;
  double gyro_escape_spin_wz_ = 1.0;
  double gyro_escape_duration_ = 3.0;
  double gyro_escape_min_progress_ = 0.20;
  double near_zone_suppress_margin_ = 0.8;
  bool armed_ = false;
  bool fatal_ = false;
  std::string last_idle_reason_;
  BT::NodeStatus last_status_ = BT::NodeStatus::IDLE;
};

}  // namespace rescue_control

int main(int argc, char** argv)
{
  ros::init(argc, argv, "decision_node");
  rescue_control::DecisionNode node;
  if (!node.init())
  {
    return 1;
  }
  node.start();
  ros::spin();
  node.shutdownCleanup();
  return 0;
}
