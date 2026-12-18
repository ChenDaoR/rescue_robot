#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 消费近距校准节点的 FineAlignFeedback：
// - 反馈必须持续新鲜，里程计必须可用；
// - 建议速度按端口限幅后下发；
// - ready_to_enclose 或 centered 都结束：ready 是“单块且居中”，
//   centered 只表示目标已稳定进入中心邻域（旁边允许还有第二块）；
//   流程二用 centered 结束微调，再由框口判定决定直接套取、偏移或打散；
// - 危险块进入中心邻域导致无法继续居中时，停稳后交给框口判定处理；
// - 结束后零速，再等 stop_settle 后返回 SUCCESS。
// 校准算法在独立节点里，本节点只做执行与安全兜底。
class FineAlign : public BT::StatefulActionNode
{
public:
  FineAlign(const std::string& name, const BT::NodeConfig& config,
            MotionPlanner* motion_planner, WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingFeedback,
    kRunning,
    kStopping,
    kBlockedBackoff,
    kDone
  };

  void publish(double vx, double vy, double wz);
  void publishZero();
  void skipCurrentTarget(double backed_off_m);

  MotionPlanner* motion_planner_;
  WorldModel* world_;

  double feedback_timeout_ = 0.3;
  double wait_timeout_ = 3.0;
  double timeout_ = 15.0;
  double vx_max_ = 0.08;
  double vy_max_ = 0.08;
  double wz_max_ = 0.5;
  double min_confidence_ = 0.0;
  int required_class_ = -1;
  double stop_settle_ = 0.2;
  double forbidden_dwell_ = 0.3;
  double odom_timeout_ = 0.5;
  double stall_window_ = 1.2;
  double stall_min_progress_ = 0.015;
  double stall_pause_ = 0.8;
  int stall_max_pauses_ = 1;
  double stall_lateral_tol_ = 0.2;
  double blocked_backoff_distance_ = 0.12;
  double blocked_backoff_speed_ = 0.15;
  double blocked_backoff_timeout_ = 2.0;

  Phase phase_ = Phase::kWaitingFeedback;
  bool saw_feedback_ = false;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point stop_start_;
  std::chrono::steady_clock::time_point forbidden_since_{};
  bool have_forbidden_since_ = false;
  // 目标连续丢失计时：反馈仍是新鲜的，但 valid=false / state=no_target。
  // 超过短 dwell 就失败，让外层重新搜索，避免原地等满 timeout_。
  std::chrono::steady_clock::time_point no_target_since_{};
  bool tracking_no_target_ = false;
  // 视觉误差不收敛（例如物块被车头顶着走）时先停车让目标稳定；
  // 仍不收敛则交给框口判定，避免持续低速前推。
  bool stall_tracking_ = false;
  bool stall_paused_ = false;
  int stall_pause_count_ = 0;
  double stall_best_err_v_ = 0.0;
  std::chrono::steady_clock::time_point stall_start_{};
  std::chrono::steady_clock::time_point stall_pause_start_{};
  // 规划层完全阻断时的安全退离，避免每 tick 立刻失败形成无限重试。
  double blocked_vx_ = 0.0;
  double blocked_vy_ = 0.0;
  double blocked_x0_ = 0.0;
  double blocked_y0_ = 0.0;
  std::chrono::steady_clock::time_point blocked_start_{};
};

}  // namespace rescue_control
