#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>
#include <cstdint>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 单摄质心伺服前进，以里程计位移作为唯一正常到达条件。
// 到距后停车并原地自转，恢复搜索角后成功，不使用近端反馈或追加前冲。
// 目标丢失时沿用起步航向保持，里程计失效和动作超时仍停车失败。
class VisionServoCharge : public BT::StatefulActionNode
{
public:
  VisionServoCharge(const std::string& name, const BT::NodeConfig& config,
                    MotionPlanner* motion_planner, ros::Publisher* servo_pub,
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
    kImpactTurn,
    kScatterSpin,
    kFaceTarget,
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
  BT::NodeStatus runImpactTurn(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterSpin(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runFaceTarget(
      const std::chrono::steady_clock::time_point& now);
  BT::NodeStatus runScatterRest(
      const std::chrono::steady_clock::time_point& now);
  void resetScanTargets();
  void sampleScanTargets();
  void selectScanTarget();
  double traveled() const;
  TargetEstimate estimateTarget() const;

  MotionPlanner* motion_planner_;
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
  int servo_id_ = 2;
  bool impact_turn_west_ = false;
  double impact_yaw_world_deg_ = 180.0;
  double impact_turn_gain_ = 2.0;
  double impact_turn_tol_deg_ = 3.0;
  double map_rotation_deg_ = 0.0;
  double impact_target_yaw_map_ = 0.0;
  double scatter_turn_deg_ = 360.0;
  double scatter_turn_wz_ = 1.0;
  int scatter_turn_dir_ = 1;
  double scatter_turn_timeout_ = 8.0;
  double scatter_rest_angle_deg_ = 110.0;
  double scatter_rest_settle_ = 0.5;
  double spin_yaw_deg_ = 999.0;
  double timeout_ = 20.0;
  int scan_class_mask_ = 1;
  double scan_min_conf_ = 0.5;
  double isolation_radius_ = 0.3;
  double face_target_yaw_map_ = 0.0;

  Phase phase_ = Phase::kWaitingOdom;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point scatter_start_time_;
  std::chrono::steady_clock::time_point face_start_time_;
  std::chrono::steady_clock::time_point servo_settle_start_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
  double start_yaw_ = 0.0;
  double spin_last_yaw_ = 0.0;
  double spin_accum_rad_ = 0.0;
  bool had_target_ = false;
  bool holding_ = false;
  uint64_t scan_last_seq_ = 0;
  bool scan_have_seq_ = false;
  bool scan_best_valid_ = false;
  double scan_best_x_ = 0.0;
  double scan_best_y_ = 0.0;
  double scan_best_score_ = 0.0;
  double scan_best_conf_ = 0.0;
  int scan_best_neighbors_ = 0;
};

}  // namespace rescue_control
