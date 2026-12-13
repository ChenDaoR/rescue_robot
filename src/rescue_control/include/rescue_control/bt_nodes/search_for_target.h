#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/bt_nodes/select_target.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二的“固定后退 + 原地分步扫描 + 近端优先”技能。
//   - 舵机保持 135°（由上游 flow2_hold 负责，本节点不动舵机）；
//   - 起始先停稳短暂检查近端：near_align 连续有效则认为近处有目标，
//     直接输出 target_source=near，由树里的 FineAlign 走近端图像伺服；
//   - 近端没有目标时，沿车体 -x 后退固定距离，停稳后按观察窗口检测远端；
//   - 远端没有可套目标就按固定角度步进自转，每步停稳后再观察；
//     扫描/停稳期间也持续看近端，近端一旦稳定出现就优先切换；
//   - 转到 360° 仍无目标：把 hard_fail 输出置 true 并返回 FAILURE；
//   - 远端找到目标：输出 target_* 地图锚点，target_source=far，交给 ApproachBlock。
// 远端过滤与排序复用 findBestTarget，和 SelectTarget 使用同一套规则。
class SearchForTarget : public BT::StatefulActionNode
{
public:
  SearchForTarget(const std::string& name, const BT::NodeConfig& config,
                  ros::Publisher* cmd_vel_pub, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kPreCheck,
    kWaitOdom,
    kRetreat,
    kRetreatSettle,
    kObserve,
    kTurn,
    kTurnSettle,
    kDone
  };

  void publish(double vx, double vy, double wz = 0.0);
  void publishZero();
  void startObserve();
  void startTurn();
  double remainingTurnRad() const;
  double movedSince(double x0, double y0) const;
  bool nearTargetPresent() const;
  bool nearSuppressed() const;
  void updateNear(const std::chrono::steady_clock::time_point& now);
  bool nearConfirmed(const std::chrono::steady_clock::time_point& now) const;
  BT::NodeStatus finishSuccess(const std::string& source);
  BT::NodeStatus finishFailure(const std::string& reason, bool hard_fail);

  ros::Publisher* cmd_vel_pub_;
  const WorldModel* world_;

  TargetFilter filter_;
  double odom_timeout_ = 0.5;
  double blocks_timeout_ = 0.4;
  double retreat_distance_ = 0.6;
  double retreat_speed_ = 0.35;
  double settle_ = 0.3;
  double detect_window_ = 0.6;
  int detect_hits_ = 2;
  double turn_step_deg_ = 0.0;
  double turn_wz_ = 0.8;
  int turn_dir_ = 1;
  double turn_timeout_ = 3.0;
  double scan_timeout_ = 45.0;
  double wait_timeout_ = 3.0;
  double near_feedback_timeout_ = 0.3;
  double near_min_conf_ = 0.4;
  int required_class_ = -1;
  double near_confirm_dwell_ = 0.2;
  bool zone_valid_ = false;
  double zone_x_min_ = 0.0;
  double zone_x_max_ = 0.0;
  double zone_y_min_ = 0.0;
  double zone_y_max_ = 0.0;
  double near_zone_suppress_margin_ = 0.8;
  bool near_suppress_logged_ = false;

  Phase phase_ = Phase::kPreCheck;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point observe_start_;
  std::chrono::steady_clock::time_point turn_start_;
  std::chrono::steady_clock::time_point precheck_start_;
  std::chrono::steady_clock::time_point near_since_;

  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double nominal_step_rad_ = 0.0;
  double current_step_rad_ = 0.0;
  double turn_accum_rad_ = 0.0;
  double turn_last_yaw_ = 0.0;
  double swept_rad_ = 0.0;
  int turn_count_ = 0;
  int hits_ = 0;
  uint64_t last_blocks_seq_ = 0;
  TargetCandidate best_;
  bool have_best_ = false;
  bool near_valid_ = false;
};

}  // namespace rescue_control
