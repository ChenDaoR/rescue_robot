#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>
#include <cstdint>
#include <string>

#include <rescue_control/decision/field_layout.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 推进补偿和停滞判定参数。相机外参从感知节点读取。
struct TransportPushConfig
{
  bool camera_available = false;
  std::string camera_frame;
  double camera_x = 0.0;
  double camera_y = 0.0;
  double camera_yaw = 0.0;
  double max_age = 0.3;
  double min_score = 0.5;
  double max_range = 0.8;
  double max_left = 0.15;
  double lateral_scale = 1.0;
  double stall_window = 1.0;
  double stall_min_displacement = 0.01;
};

// 预推离开块堆，原地对准入口，平移到预推区后补偿偏移并定距直推。
class TransportToSafeZone : public BT::StatefulActionNode
{
public:
  TransportToSafeZone(const std::string& name, const BT::NodeConfig& config,
                      MotionPlanner* motion_planner,
                      ros::Publisher* servo_pub, WorldModel* world,
                      const TransportPushConfig* push_config);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kVerifyContent,
    kPrePush,
    kPreTransportSwing,
    kTransportSettle,
    kPlan,
    kTranslate,
    kRotateToEntry,
    kPoseSettle,
    kPrePushSwing,
    kPrePushAdvance,
    kPushArm,
    kPush,
    kPushSettle,
    kHandoffLift,
    kHandoff,
    kReturnToCenter,
    kRotateToCenter,
    kCenterSettle,
    kDone
  };

  void publish(double vx, double vy, double wz);
  void publishZero();
  void sendServo(double angle_deg);
  std::optional<double> measurePushOffset() const;
  bool evaluateContentFrame(bool& good, std::string& reason) const;
  BT::NodeStatus beginPrePush(const std::chrono::steady_clock::time_point& now);
  bool beginSwing(const std::chrono::steady_clock::time_point& now,
                  bool require_nearby);
  bool hasNearbyOtherFrontBlock(double radius, bool& fresh) const;
  BT::NodeStatus beginPushArm(const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus beginPush();
  BT::NodeStatus fail(const std::string& reason);
  BT::NodeStatus failContentCheck(const std::string& reason);

  MotionPlanner* motion_planner_;
  ros::Publisher* servo_pub_;
  WorldModel* world_;
  const TransportPushConfig* push_config_;

  bool alignment_only_ = false;
  int servo_id_ = 2;
  int target_class_ = 0;
  int capture_target_count_ = 1;
  bool content_check_enable_ = true;
  int enclose_max_attempts_ = 3;
  int target_class_mask_ = 13;
  double content_check_min_score_ = 0.5;
  double content_check_window_ = 0.5;
  double content_check_wait_timeout_ = 1.0;
  int content_check_min_hits_ = 2;
  double content_check_center_u_ = 0.5;
  double content_check_center_v_ = 0.77;
  double content_check_min_v_ = 0.52;
  double content_check_u_tol_ = 0.35;
  double content_check_detect_timeout_ = 0.3;
  double push_target_left_ = 0.0;
  double stage_distance_ = 0.38;
  double push_distance_ = 0.5;
  // 到中心线的横向距离（m），取绝对值；类别决定半区。
  double sub_area_offset_ = 0.19;
  // 保留板端新增的伤员独立投送参数。
  double casualty_stage_distance_ = 0.38;
  double casualty_push_distance_ = 0.5;
  double casualty_sub_area_offset_ = 0.19;
  double zone_margin_ = 0.10;
  double map_rotation_deg_ = 0.0;
  double pre_push_distance_ = 0.12;
  double pre_push_speed_ = 0.08;
  double transport_speed_ = 0.30;
  double transport_pos_gain_ = 1.5;
  double transport_yaw_gain_ = 2.0;
  double transport_max_wz_ = 0.8;
  double pos_tol_ = 0.03;
  double yaw_tol_deg_ = 3.0;
  double align_timeout_ = 12.0;
  double pose_settle_ = 0.3;
  double lift_settle_ = 0.5;
  double transport_angle_deg_ = 145.0;
  double push_angle_deg_ = 135.0;
  double push_speed_ = 0.12;
  double push_timeout_ = 8.0;
  double push_servo_settle_ = 0.5;
  double push_settle_ = 0.2;
  double handoff_lift_angle_deg_ = 120.0;
  double handoff_lift_settle_ = 0.5;
  double handoff_distance_ = 0.45;
  double handoff_speed_ = 0.15;
  double handoff_spin_wz_ = 1.0;
  double handoff_settle_ = 0.2;
  bool swing_enable_ = true;
  double swing_amplitude_deg_ = 60.0;
  double swing_wz_max_ = 2.0;
  double swing_tol_deg_ = 1.5;
  double swing_timeout_ = 8.0;
  double swing_normal_amplitude_deg_ = 30.0;
  double swing_normal_wz_max_ = 1.5;
  double swing_normal_tol_deg_ = 1.5;
  double swing_normal_timeout_ = 8.0;
  bool return_to_center_ = false;
  double center_return_offset_ = 0.35;
  double odom_timeout_ = 0.5;
  double timeout_ = 40.0;

  SafeZonePlan plan_;
  Phase phase_ = Phase::kVerifyContent;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point verify_wait_start_;
  std::chrono::steady_clock::time_point verify_observe_start_;
  bool verify_observing_ = false;
  uint64_t verify_last_seq_ = 0;
  int verify_good_hits_ = 0;
  std::chrono::steady_clock::time_point push_start_;
  std::chrono::steady_clock::time_point push_stall_start_;
  double push_stall_x_ = 0.0;
  double push_stall_y_ = 0.0;

  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double yaw0_ = 0.0;
  double push_x0_ = 0.0;
  double push_y0_ = 0.0;
  double handoff_out_x_ = 0.0;
  double handoff_out_y_ = 0.0;
  double swing_yaw0_ = 0.0;
  int swing_stage_ = 0;
  bool swing_first_round_ = true;
  double swing_active_amplitude_deg_ = 0.0;
  double swing_active_wz_max_ = 0.0;
  double swing_active_tol_deg_ = 0.0;
  double swing_active_timeout_ = 0.0;
  double swing_nearby_radius_ = 0.3;
  double pre_push_swing_advance_ = 0.13;
  double pre_push_swing_overshoot_deg_ = 15.0;
  double pre_push_origin_x_ = 0.0;
  double pre_push_origin_y_ = 0.0;
  bool pre_push_origin_valid_ = false;
  bool handoff_done_ = false;
};

}  // namespace rescue_control
