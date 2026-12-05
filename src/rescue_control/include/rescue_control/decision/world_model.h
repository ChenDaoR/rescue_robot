#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <nav_msgs/Odometry.h>
#include <rescue_control/BlockDetectionArray.h>
#include <rescue_control/FieldStatus.h>
#include <rescue_control/FineAlignFeedback.h>
#include <rescue_control/FrameGateFeedback.h>
#include <rescue_control/VehicleEvent.h>
#include <rescue_control/VehicleState.h>
#include <std_msgs/Bool.h>

namespace rescue_control
{

struct FieldInfo
{
  uint8_t spawn_id = 0;
  uint8_t safe_zone = 0;
  bool known = false;
};

// 里程计位姿缓存。坐标系与 /block_perception/odom_aligned 一致，
// 原点 = 发车位置，但轴向不是场坐标系，只能用来做相对运动测量。
struct OdomInfo
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  // 由相邻两帧 yaw 差分得到的角速度（rad/s，俯视逆时针为正）。
  // 用于越障出发的航向阻尼；10 Hz 更新，使用方自行低通。
  double yaw_rate = 0.0;
  bool valid = false;
  std::chrono::steady_clock::time_point last_rx{};
};

// 近距校准节点的最新反馈。校准节点是一个独立进程，通过 ROS 话题发布；
// 决策层只缓存并做限幅/超时判断，不关心它内部用什么算法。
struct FineAlignInfo
{
  bool valid = false;
  bool ready = false;
  bool target_in_frame = false;
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  double err_u = 0.0;
  double err_v = 0.0;
  double confidence = 0.0;
  std::string state;
  bool received = false;
  std::chrono::steady_clock::time_point last_rx{};
};

// 近端框口判定节点的反馈：135° 框口内目标数量、是否可微调、微调方向。
struct FrameGateInfo
{
  bool valid = false;
  bool frame_known = false;
  uint8_t inside_target_count = 0;
  uint8_t partial_target_count = 0;
  uint8_t inside_other_count = 0;
  bool suitable = false;
  bool separable = false;
  bool forbidden_blocked = false;
  double pair_gap = 0.0;
  double adjust_vx = 0.0;
  double adjust_vy = 0.0;
  double keeper_u = 0.0;
  double keeper_v = 0.0;
  double other_u = 0.0;
  double other_v = 0.0;
  double confidence = 0.0;
  std::string state;
  bool received = false;
  std::chrono::steady_clock::time_point last_rx{};
};

// 决策层的只读世界状态。所有写入来自 ROS 订阅回调，BT 节点只读。
// 当前主循环是单线程 ros::spin()，回调与 tick 同线程，因此这里不加锁。
class WorldModel
{
public:
  void onOnline(const std_msgs::BoolConstPtr& msg);
  void onState(const VehicleStateConstPtr& msg);
  void onFieldStatus(const FieldStatusConstPtr& msg);
  void onEvent(const VehicleEventConstPtr& msg);
  void onOdom(const nav_msgs::OdometryConstPtr& msg);
  void onBlocks(const BlockDetectionArrayConstPtr& msg);
  void onFineAlign(const FineAlignFeedbackConstPtr& msg);
  void onFrameGate(const FrameGateFeedbackConstPtr& msg);

  bool online() const { return online_; }
  // 默认 0（遥控/未知），未知时同样不满足上位机条件。
  uint8_t source() const { return source_; }
  // 收到 EVENT code=2 后锁存，按约定只有重启节点才会清除。
  bool estopped() const { return estop_; }
  const FieldInfo& field() const { return field_; }
  bool fieldKnown() const { return field_.known; }

  const OdomInfo& odom() const { return odom_; }
  // 最近一次里程计距今不超过 max_age_s 才算可用。
  bool odomFresh(double max_age_s) const;

  // 最新一帧相机系检测。没有收到过时返回空指针。
  const BlockDetectionArrayConstPtr& blocks() const { return blocks_; }
  // 最近一次检测距今不超过 max_age_s 才算可用。
  bool blocksFresh(double max_age_s) const;

  // 最近一次近距校准反馈。没有收到过时 received=false。
  const FineAlignInfo& fineAlign() const { return fine_align_; }
  // 最近一次反馈距今不超过 max_age_s 才算可用。
  bool fineAlignFresh(double max_age_s) const;

  // 最近一次框口反馈。没有收到过时 received=false。
  const FrameGateInfo& frameGate() const { return frame_gate_; }
  bool frameGateFresh(double max_age_s) const;

private:
  bool online_ = false;
  uint8_t source_ = 0;
  bool estop_ = false;
  FieldInfo field_;
  OdomInfo odom_;
  BlockDetectionArrayConstPtr blocks_;
  std::chrono::steady_clock::time_point blocks_rx_{};
  FineAlignInfo fine_align_;
  FrameGateInfo frame_gate_;
};

}  // namespace rescue_control
