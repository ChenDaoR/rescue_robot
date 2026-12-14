#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/field_layout.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程三：把 145° 框住的物块运到本方安全区并推入。
//
// 状态机：
//   kPrePush   保持 145°，沿当前车头低速把物块推离块堆一小段；
//   kTransportSettle   切换到运输姿态，等待稳定；
//   kPlan      按 spawn/safe_zone/target_class 计算对位点、推进终点和安全区矩形；
//   kTranslate 先纯平移（wz=0）到对位点，不边转边走；
//   kRotateToEntry 到位后原地转到入口朝向（车头正对安全区入口）；
//   kPushArm   舵机切 135°，等机构到位；
//   kFineAlign 用 near_align 反馈把物块对到框中心（类似流程二 FineAlign）；
//   kPush      沿入口方向低速前推，按里程计位移判定推进完成；
//   kHandoff   后退一小段，交给流程二重新搜索。
//   可选回场：交接后回到中心区本方一侧，朝向中心后再交给搜索。
//
// 失败：里程计失效、路线无效、对位超时、推进超时/卡住 → FAILURE。
class TransportToSafeZone : public BT::StatefulActionNode
{
public:
  TransportToSafeZone(const std::string& name, const BT::NodeConfig& config,
                      ros::Publisher* cmd_vel_pub,
                      ros::Publisher* servo_pub, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kPrePush,
    kTransportSettle,
    kPlan,
    kTranslate,
    kRotateToEntry,
    kPoseSettle,
    kPushArm,
    kFineAlign,
    kPush,
    kPushSettle,
    kHandoff,
    kReturnToCenter,
    kRotateToCenter,
    kCenterSettle,
    kDone
  };

  void publish(double vx, double vy, double wz);
  void publishZero();
  void sendServo(double angle_deg);
  void restartCompletion(std::chrono::steady_clock::time_point now);
  BT::NodeStatus fail(const std::string& reason);
  // 记录推进起点并进入 kPush；对中完成后调用。
  BT::NodeStatus beginPush();
  // 底盘在 odom_aligned 地图系中的 yaw（odom body yaw + 安装偏角）。
  // 绝对朝向和 map->车体换轴必须用它；odom.yaw 是雷达 yaw。
  double chassisYaw() const;

  ros::Publisher* cmd_vel_pub_;
  ros::Publisher* servo_pub_;
  const WorldModel* world_;

  int servo_id_ = 2;
  int target_class_ = 0;
  double stage_distance_ = 0.38;
  double push_distance_ = 0.35;
  // 物资/伤员半区相对中心线的横向偏移（m）；实车调参用。
  double sub_area_offset_ = 0.22;
  double zone_margin_ = 0.10;
  double map_rotation_deg_ = 0.0;
  double pre_push_distance_ = 0.12;
  double pre_push_speed_ = 0.08;
  double transport_speed_ = 0.30;
  double transport_pos_gain_ = 1.5;
  double transport_yaw_gain_ = 2.0;
  double transport_max_wz_ = 0.8;
  double slow_radius_ = 0.15;
  double pos_tol_ = 0.03;
  double yaw_tol_deg_ = 3.0;
  double align_timeout_ = 12.0;
  double align_dwell_ = 0.2;
  double pose_settle_ = 0.3;
  double lift_settle_ = 0.5;
  double transport_angle_deg_ = 145.0;
  double push_angle_deg_ = 135.0;
  double push_speed_ = 0.12;
  double push_timeout_ = 8.0;
  double push_servo_settle_ = 0.5;
  double push_settle_ = 0.2;
  double stall_window_ = 1.0;
  double stall_min_progress_ = 0.01;
  double handoff_distance_ = 0.45;
  double handoff_speed_ = 0.15;
  double handoff_settle_ = 0.2;
  bool return_to_center_ = false;
  double center_return_offset_ = 0.35;
  double odom_timeout_ = 0.5;
  double timeout_ = 40.0;

  SafeZonePlan plan_;
  Phase phase_ = Phase::kPrePush;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point push_start_;
  std::chrono::steady_clock::time_point stall_time_;
  std::chrono::steady_clock::time_point stable_since_;

  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double yaw0_ = 0.0;
  double push_x0_ = 0.0;
  double push_y0_ = 0.0;
  double last_progress_ = 0.0;
  bool stable_started_ = false;
  bool pre_push_started_ = false;
  bool handoff_done_ = false;
  bool delivery_committed_ = false;
};

}  // namespace rescue_control
