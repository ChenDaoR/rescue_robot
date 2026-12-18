#pragma once

#include <chrono>
#include <rescue_planning/rule_map.h>
#include <rescue_control/decision/field_layout.h>
#include <cstdint>
#include <deque>
#include <string>

#include <nav_msgs/Odometry.h>
#include <rescue_control/BlockDetectionArray.h>
#include <rescue_control/Detection2DArray.h>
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
  bool centered = false;
  bool target_in_frame = false;
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  double err_u = 0.0;
  double err_v = 0.0;
  double confidence = 0.0;
  int target_class_id = -1;
  ros::Time image_stamp;
  std::string state;
  bool received = false;
  std::chrono::steady_clock::time_point last_rx{};
};

// 近端框口判定节点的反馈：搜索姿态框口内目标数量、是否可微调、微调方向。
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
  int keeper_class_id = -1;
  uint64_t detection_seq = 0;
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
  void onNearBlocks(const Detection2DArrayConstPtr& msg);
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
  // 节点启动后收到的第一帧 odom yaw。
  // 注意：这是 FAST-LIO body（雷达/IMU）的 yaw，不是底盘车头 yaw。
  bool hasInitialYaw() const { return have_initial_yaw_; }
  double initialYaw() const { return initial_yaw_; }

  // 雷达/IMU（odom body）相对底盘车头的安装偏角（rad，左正）。
  // odom_aligned 的 +x 是相机光轴；实车相机与底盘同向、雷达斜装约 +45.5°，
  // 因此底盘 yaw = odom yaw + offset。绝对朝向和 map->车体换轴必须用它。
  void setChassisYawOffset(double offset_rad) { chassis_yaw_offset_ = offset_rad; }
  double chassisYawOffset() const { return chassis_yaw_offset_; }
  // 底盘在 odom_aligned 地图系中的 yaw（绝对朝向用这个，不要直接用 odom().yaw）。
  double chassisYaw() const;
  // 启动时底盘在 odom_aligned 地图系中的 yaw。
  // odom_aligned 的 +x 就是上电时相机/底盘朝向，因此正常应≈0。
  double initialChassisYaw() const;
  // 倒车出发时 SLAM 起步车头已相对场地反 180°，场地坐标换算需补 π。
  void setDepartureReverse(bool reverse) { departure_reverse_ = reverse; }
  double fieldInitialChassisYaw() const;

  // 最新一帧相机系检测。没有收到过时返回空指针。
  const BlockDetectionArrayConstPtr& blocks() const { return blocks_; }
  // 最近一次检测距今不超过 max_age_s 才算可用。
  bool blocksFresh(double max_age_s) const;
  // 返回与最新 blocks_camera 同一图像时间戳的原始检测。
  Detection2DArrayConstPtr rawForBlocks(double max_age_s) const;
  // 检测帧序号：每收到一帧自增，搜索节点用它在观察窗口内按帧计数。
  uint64_t blocksSeq() const { return blocks_seq_; }

  // 最近一帧原始检测，供近端动作按图像区域筛选。
  const Detection2DArrayConstPtr& nearBlocks() const { return near_blocks_; }
  bool nearBlocksFresh(double max_age_s) const;
  // 原始检测帧序号，供观察窗口按帧计数。
  uint64_t nearBlocksSeq() const { return near_blocks_seq_; }

  // 最近一次近距校准反馈。没有收到过时 received=false。
  FineAlignInfo fineAlign() const;
  bool targetAllowed(double map_x, double map_y) const;
  bool detectionAllowed(const BlockDetection& detection) const;
  void configureRules(const rescue_planning::RuleConfig& config, bool enabled,
                      double rotation, double hfov, double u_center, double v_center);
  void configureCamera(double forward, double left, double yaw, double pitch,
                       double fy, double cx, double cy);
  Detection2DArray filteredTargets();
  bool rulesEnabled() const { return rules_enabled_; }
  bool fieldTransform(Pose2D& spawn, double& alpha) const;
  rescue_planning::Point toField(double x, double y) const;
  const rescue_planning::RuleMap& ruleMap() const { return rule_map_; }
  // 最近一次反馈距今不超过 max_age_s 才算可用。
  bool fineAlignFresh(double max_age_s) const;

  // 最近一次框口反馈。没有收到过时 received=false。
  const FrameGateInfo& frameGate() const { return frame_gate_; }
  bool frameGateFresh(double max_age_s) const;

  // 流程二跨重试保留的轻量状态：连续定向撞击次数，以及放弃当前目标后
  // 暂时跳过的地图点（供 SearchForTarget 按朝向抑制，避免再锁同一堆）。
  int bumpAttemptCount() const { return bump_attempt_count_; }
  int incrementBumpAttemptCount() { return ++bump_attempt_count_; }
  void resetBumpAttemptCount() { bump_attempt_count_ = 0; }
  bool skipTargetActive() const { return skip_target_active_; }
  double skipTargetX() const { return skip_target_x_; }
  double skipTargetY() const { return skip_target_y_; }
  void setSkipTarget(double x, double y)
  {
    skip_target_active_ = true;
    skip_target_x_ = x;
    skip_target_y_ = y;
    resetEncloseFailCount();
  }
  void clearSkipTarget()
  {
    skip_target_active_ = false;
    skip_target_x_ = 0.0;
    skip_target_y_ = 0.0;
  }
  void clearBumpState()
  {
    resetBumpAttemptCount();
    clearSkipTarget();
  }
  // 只选到黑色核心时先转 180° 找其他物块；确认找不到后置 1，
  // 本进程后续不再做该 180° 检查，允许正常框黑色核心。
  bool blackCoreCheckDone() const { return black_core_check_done_; }
  void setBlackCoreCheckDone(bool done) { black_core_check_done_ = done; }
  // 落框后内容检查连续失败次数；达到上限后跳过当前目标换下一个。
  int encloseFailCount() const { return enclose_fail_count_; }
  int incrementEncloseFailCount() { return ++enclose_fail_count_; }
  void resetEncloseFailCount() { enclose_fail_count_ = 0; }

private:
  rescue_planning::RuleMap rule_map_;
  bool rules_enabled_ = false;
  double map_rotation_ = 0.0;
  bool departure_reverse_ = false;
  double feedback_hfov_ = 1.505346479;
  double feedback_u_center_ = 0.5;
  double feedback_v_center_ = 0.8;
  const BlockDetection* localizedDetection(const Detection2D& raw,
                                           const Detection2DArray& frame) const;
  double camera_forward_ = 0.0, camera_left_ = 0.0, camera_yaw_ = 0.0;
  double camera_pitch_ = 32.04 * 0.017453292519943295;
  double camera_fy_ = 634.0, camera_cx_ = 675.0, camera_cy_ = 360.0;
  bool online_ = false;
  uint8_t source_ = 0;
  bool estop_ = false;
  FieldInfo field_;
  OdomInfo odom_;
  bool have_initial_yaw_ = false;
  double initial_yaw_ = 0.0;
  double chassis_yaw_offset_ = 0.0;
  BlockDetectionArrayConstPtr blocks_;
  Pose2D blocks_pose_;
  bool blocks_pose_valid_ = false;
  std::chrono::steady_clock::time_point blocks_rx_{};
  uint64_t blocks_seq_ = 0;
  Detection2DArrayConstPtr near_blocks_;
  std::chrono::steady_clock::time_point near_blocks_rx_{};
  uint64_t near_blocks_seq_ = 0;
  struct RawFrame
  {
    Detection2DArrayConstPtr message;
    std::chrono::steady_clock::time_point received;
  };
  std::deque<RawFrame> raw_frames_;
  std::deque<RawFrame> filtered_frames_;
  FineAlignInfo fine_align_;
  FrameGateInfo frame_gate_;
  int bump_attempt_count_ = 0;
  int enclose_fail_count_ = 0;
  bool skip_target_active_ = false;
  bool black_core_check_done_ = false;
  double skip_target_x_ = 0.0;
  double skip_target_y_ = 0.0;
};

}  // namespace rescue_control
