#pragma once
#include <rescue_control/decision/motion_planner.h>

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <chrono>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 倒车到能稳定看到目标块的观测位（舵机保持 110° 常态，不动）。
// 采用“分段倒车 + 停车观察”：每段倒 segment_distance 后停稳 segment_settle 秒，
// 再用 view_window 秒观察检测；连续 stable_time 可见，或窗口内命中
// min_view_hits 次（且最近一次在 blocks_timeout 内）即认为找到观测位。
// 退到 max_distance 仍无命中才失败；最后一段允许用当前可见直接放行。
// 支持 unwind_yaw_deg：先原地把航向转回流程一自转前的绝对航向，再直线倒车扫描。
// 里程计缺失/中断都会立即停车并返回失败。
class BackOffToView : public BT::StatefulActionNode
{
public:
  BackOffToView(const std::string& name, const BT::NodeConfig& config,
                MotionPlanner* motion_planner, const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    kWaitingOdom,
    kUnwind,
    kSegmentMove,
    kSegmentSettle,
    kSegmentCheck,
    kDone
  };

  void publish(double vx, double wz);
  void publishZero();
  void beginRun(const std::chrono::steady_clock::time_point& now);
  void beginSegment(const std::chrono::steady_clock::time_point& now);
  void resetObservation();
  double traveled() const;
  double segmentTraveled() const;
  bool hasViewCandidate(int& count, double& nearest_range) const;
  void updateUnwind();

  MotionPlanner* motion_planner_;
  const WorldModel* world_;

  int class_mask_ = 1;
  double speed_ = 0.15;
  double max_distance_ = 1.0;
  double range_min_ = 0.7;
  double range_max_ = 1.2;
  double lateral_max_ = 0.6;
  double stable_time_ = 0.3;
  double segment_distance_ = 0.10;
  double segment_settle_ = 0.30;
  double view_window_ = 0.60;
  int min_view_hits_ = 2;
  double odom_timeout_ = 0.5;
  double blocks_timeout_ = 0.4;
  double timeout_ = 20.0;
  double unwind_yaw_deg_ = 999.0;
  bool has_unwind_ = false;
  double unwind_wz_ = 0.5;
  double unwind_tol_rad_ = 0.0174533;  // 1 deg, replaced by the port value

  Phase phase_ = Phase::kWaitingOdom;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_log_;
  std::chrono::steady_clock::time_point phase_start_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
  double start_yaw_ = 0.0;
  double unwind_target_rad_ = 0.0;
  double unwind_wz_cmd_ = 0.0;
  bool unwind_done_ = true;
  bool unwind_logged_ = false;

  // 分段倒车与停车观察状态。
  int segment_index_ = 0;
  double seg_x0_ = 0.0;
  double seg_y0_ = 0.0;
  double seg_length_ = 0.0;
  bool final_segment_ = false;
  int view_hits_ = 0;
  bool last_visible_ = false;
  bool visible_since_valid_ = false;
  std::chrono::steady_clock::time_point visible_since_{};
  bool have_last_hit_ = false;
  std::chrono::steady_clock::time_point last_hit_{};
};

}  // namespace rescue_control
