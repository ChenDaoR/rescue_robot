#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/bt_nodes/select_target.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 流程二统一单摄搜索：观察关联目标，无目标时固定后退，随后连续自转扫描。
// 只读取 FineAlignFeedback；扫描中确认目标后继续多转设定角度评估，
// 用 near_align/FineAlign 评分选出最佳目标方向，再原地面向该方向交给 FineAlign。
// 不再用 blocks_camera 选择地图锚点。旧过滤端口保留兼容，class_mask 仍生效。
// 安全区附近继续抑制搜索命中。
class SearchForTarget : public BT::StatefulActionNode
{
public:
  SearchForTarget(const std::string& name, const BT::NodeConfig& config,
                  MotionPlanner* motion_planner,
                  WorldModel* world);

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
    kRetreatEscape,
    kRetreatSettle,
    kScan,
    kEvalScan,
    kFaceTarget,
    kLockTurn,
    kCoreCheckTurn,
    kCoreCheckSettle,
    kDone
  };

  void publish(double vx, double vy, double wz = 0.0);
  void publishZero();
  void startScan(const std::chrono::steady_clock::time_point& now);
  void beginEvalScan(const std::chrono::steady_clock::time_point& now);
  void updateEvalSample(const std::chrono::steady_clock::time_point& now);
  int clusterNeighborsForFeedback(const FineAlignInfo& feedback) const;
  double movedSince(double x0, double y0) const;
  bool nearTargetPresent() const;
  bool nearSuppressed() const;
  bool skipSuppressed() const;
  BT::NodeStatus onTargetConfirmed(
      const std::chrono::steady_clock::time_point& now);
  void beginBlackCoreCheck(const std::chrono::steady_clock::time_point& now);
  bool feedbackIsBlackCore() const;
  bool nonCoreTargetPresent() const;
  void faceFeedbackTarget(const FineAlignInfo& feedback,
                          const std::chrono::steady_clock::time_point& now);
  void updateNear(const std::chrono::steady_clock::time_point& now);
  bool nearConfirmed(const std::chrono::steady_clock::time_point& now) const;
  BT::NodeStatus finishSuccess(const std::string& source);
  BT::NodeStatus finishFailure(const std::string& reason, bool hard_fail);

  MotionPlanner* motion_planner_;
  WorldModel* world_;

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
  double lock_extra_turn_deg_ = 10.0;
  double eval_extra_deg_ = 30.0;
  double eval_hfov_deg_ = 86.25;
  double face_tol_deg_ = 2.0;
  bool zone_valid_ = false;
  double zone_x_min_ = 0.0;
  double zone_x_max_ = 0.0;
  double zone_y_min_ = 0.0;
  double zone_y_max_ = 0.0;
  double near_zone_suppress_margin_ = 0.8;
  bool near_suppress_logged_ = false;
  bool gyro_escape_enable_ = true;
  double gyro_escape_speed_ = 0.25;
  double gyro_escape_spin_wz_ = 1.0;
  double gyro_escape_duration_ = 3.0;
  double gyro_escape_min_progress_ = 0.20;

  Phase phase_ = Phase::kPreCheck;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point eval_start_;
  std::chrono::steady_clock::time_point face_start_;
  std::chrono::steady_clock::time_point precheck_start_;
  std::chrono::steady_clock::time_point near_since_;

  double move_x0_ = 0.0;
  double move_y0_ = 0.0;
  double retreat_last_progress_ = 0.0;
  std::chrono::steady_clock::time_point retreat_stall_time_{};
  double escape_dir_x_ = 0.0;
  double escape_dir_y_ = 0.0;
  double escape_x0_ = 0.0;
  double escape_y0_ = 0.0;
  std::chrono::steady_clock::time_point escape_start_;
  double current_step_rad_ = 0.0;
  double turn_accum_rad_ = 0.0;
  double turn_last_yaw_ = 0.0;
  double swept_rad_ = 0.0;
  int turn_count_ = 0;
  double eval_accum_rad_ = 0.0;
  double eval_last_yaw_ = 0.0;
  bool eval_have_best_ = false;
  double eval_best_score_ = 0.0;
  double eval_best_conf_ = 0.0;
  int eval_best_class_ = -1;
  int eval_best_neighbors_ = -1;
  double eval_best_target_yaw_ = 0.0;
  double eval_best_err_u_ = 0.0;
  double face_target_yaw_ = 0.0;
  bool near_valid_ = false;
  int lock_turn_dir_ = 1;
  double lock_turn_accum_rad_ = 0.0;
  double lock_turn_last_yaw_ = 0.0;
  std::chrono::steady_clock::time_point lock_turn_start_;
  bool have_lock_info_ = false;
  int locked_class_ = -1;
  double locked_conf_ = 0.0;
  double core_check_accum_rad_ = 0.0;
  double core_check_last_yaw_ = 0.0;
  std::chrono::steady_clock::time_point core_check_start_;
};

}  // namespace rescue_control
