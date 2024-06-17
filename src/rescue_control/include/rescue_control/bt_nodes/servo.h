#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 视觉伺服直行：以巡航速度前进，用 /block_perception/blocks_camera 的
// 整堆质心方位修正航向；里程计直线位移达到 distance 后停车。
// 远端目标丢失后，若近端校准节点有可用反馈，改用近端图像误差做横向修正。
// 近端目标进入框内（越过触发区）后执行打散：框降到中间角 -> 继续前冲 ->
// 原地自转一周 -> 框抬回常态角，用框的侧梁把聚在一起的物块扫开。
// 没有可用目标时，用里程计保持进入流程时的航向（hold_gain>0）。
class VisionServoCharge : public BT::StatefulActionNode
{
public:
  VisionServoCharge(const std::string& name, const BT::NodeConfig& config,
                    ros::Publisher* cmd_vel_pub, ros::Publisher* servo_pub,
                    const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingOdom,
    kRunning,
    kScatterDrop,
    kScatterPush,
    kScatterSpin,
    kScatterRest,
    kDone
  };

  struct TargetEstimate
  {
    bool valid = false;
    double bearing_rad = 0.0;  // 相机系，向左为正
    double mean_range_m = 0.0;
    int count = 0;
  };

  void publish(double vx, double vy, double wz);
  void publishZero();
  void sendServo(double angle_deg);
  void beginRun(const std::chrono::steady_clock::time_point& now);
  void beginScatter(const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterDrop(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterPush(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterSpin(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterRest(
      const std::chrono::steady_clock::time_point& now);
  double traveled() const;
  TargetEstimate estimateTarget() const;

  ros::Publisher* cmd_vel_pub_;
  ros::Publisher* servo_pub_;
  const WorldModel* world_;

  double vx_ = 0.0;
  double distance_ = 0.0;
  double odom_timeout_ = 0.5;
  double blocks_timeout_ = 0.4;
  double servo_gain_ = 1.5;
  double servo_max_wz_ = 1.0;
  double yaw_offset_rad_ = 0.0;
  double range_min_ = 0.4;
  double range_max_ = 1.5;
  double hold_gain_ = 1.0;
  double hold_max_wz_ = 0.5;
  double near_feedback_timeout_ = 0.3;
  double near_lateral_gain_ = 1.0;
  double near_max_vy_ = 0.2;
  double near_vy_deadband_ = 0.01;
  double near_trigger_dwell_ = 0.05;
  int servo_id_ = 2;
  double scatter_extra_distance_ = 0.2;
  double scatter_speed_ = 0.4;
  double scatter_push_timeout_ = 3.0;
  double scatter_mid_angle_deg_ = 155.0;
  double scatter_mid_settle_ = 0.5;
  double scatter_turn_deg_ = 360.0;
  double scatter_turn_wz_ = 1.0;
  int scatter_turn_dir_ = 1;
  double scatter_turn_timeout_ = 8.0;
  double scatter_rest_angle_deg_ = 135.0;
  double scatter_rest_settle_ = 0.5;
  double scatter_pushed_m_ = 0.0;
  double spin_yaw_deg_ = 999.0;
  double timeout_ = 20.0;

  Phase phase_ = Phase::kWaitingOdom;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point trigger_since_;
  std::chrono::steady_clock::time_point scatter_start_time_;
  std::chrono::steady_clock::time_point servo_settle_start_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
  double start_yaw_ = 0.0;
  double scatter_start_x_ = 0.0;
  double scatter_start_y_ = 0.0;
  double scatter_yaw_ = 0.0;
  double spin_last_yaw_ = 0.0;
  double spin_accum_rad_ = 0.0;
  bool had_target_ = false;
  bool holding_ = false;
  bool trigger_active_ = false;
  bool near_servo_logged_ = false;
};

}  // namespace rescue_control
