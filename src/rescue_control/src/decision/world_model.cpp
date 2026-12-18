#include <rescue_control/decision/world_model.h>

#include <cmath>
#include <limits>

namespace rescue_control
{

void WorldModel::configureRules(const rescue_planning::RuleConfig& config,
                                bool enabled, double rotation, double hfov,
                                double u_center, double v_center)
{
  rule_map_ = rescue_planning::RuleMap(config);
  rules_enabled_ = enabled;
  map_rotation_ = rotation;
  feedback_hfov_ = hfov;
  feedback_u_center_ = u_center;
  feedback_v_center_ = v_center;
}

bool WorldModel::fieldTransform(Pose2D& spawn, double& alpha) const
{
  if (!fieldKnown() || !hasInitialYaw() ||
      !startWorldPose(field_.spawn_id, spawn)) return false;
  alpha = fieldToMapYaw(spawn, fieldInitialChassisYaw(), map_rotation_);
  return std::isfinite(alpha);
}

rescue_planning::Point WorldModel::toField(double x, double y) const
{
  Pose2D spawn;
  double alpha;
  if (!fieldTransform(spawn, alpha))
    return {std::numeric_limits<double>::quiet_NaN(), 0.0};
  return {spawn.x + std::cos(alpha)*x + std::sin(alpha)*y,
          spawn.y - std::sin(alpha)*x + std::cos(alpha)*y};
}

bool WorldModel::targetAllowed(double x, double y) const
{
  return !rules_enabled_ ||
      (rule_map_.valid() && rule_map_.targetAllowed(toField(x,y)));
}

void WorldModel::configureCamera(double forward, double left, double yaw,
                                 double pitch, double fy, double cx, double cy)
{
  camera_forward_ = forward;
  camera_left_ = left;
  camera_yaw_ = yaw;
  camera_pitch_ = pitch;
  camera_fy_ = fy;
  camera_cx_ = cx;
  camera_cy_ = cy;
}

bool WorldModel::detectionAllowed(const BlockDetection& d) const
{
  if (!rules_enabled_) return true;
  if (!odomFresh(0.5) || !blocks_pose_valid_) return false;
  const double yaw = blocks_pose_.yaw;
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double a = yaw + camera_yaw_;
  return targetAllowed(blocks_pose_.x + c*camera_forward_ - s*camera_left_ +
                       std::cos(a)*d.forward_m - std::sin(a)*d.left_m,
                       blocks_pose_.y + s*camera_forward_ + c*camera_left_ +
                       std::sin(a)*d.forward_m + std::cos(a)*d.left_m);
}

const BlockDetection* WorldModel::localizedDetection(const Detection2D& raw,
                                                      const Detection2DArray& frame) const
{
  if (!blocks_ || frame.image_width == 0 || frame.image_height == 0 ||
      frame.header.stamp != blocks_->header.stamp || frame.header.stamp.isZero())
    return nullptr;
  const double u = 0.5*(raw.x1+raw.x2);
  const double middle = 0.5*(raw.y1+raw.y2);
  const double fx = 0.5*frame.image_width/std::tan(feedback_hfov_/2);
  const double cx = camera_cx_ > 0 ? camera_cx_*frame.image_width/1280.0 : .5*frame.image_width;
  const double cy = camera_cy_ > 0 ? camera_cy_ : .5*frame.image_height;
  const double fy = camera_fy_ > 0 ? camera_fy_ : fx;
  const BlockDetection* best = nullptr;
  double best_error = 0.12;
  for (const auto& d : blocks_->detections)
  {
    if (d.class_id != raw.class_id || !std::isfinite(d.v_px)) continue;
    const double dv = std::min(std::abs(d.v_px-middle), std::abs(static_cast<double>(d.v_px)-raw.y2)) /
                      frame.image_height;
    const double b = (d.v_px-cy)/fy;
    const double expected = std::atan2(-(u-cx)/fx,
        std::cos(camera_pitch_)-b*std::sin(camera_pitch_));
    const double da = std::abs(expected-std::atan2(d.left_m,d.forward_m));
    const double error = da + 2*dv;
    if (error < best_error && dv < 0.05)
    {
      best = &d;
      best_error = error;
    }
  }
  return best;
}

Detection2DArray WorldModel::filteredTargets()
{
  const auto raw = rules_enabled_ ? rawForBlocks(0.4) : near_blocks_;
  Detection2DArray result;
  if (!raw || (!rules_enabled_ && !nearBlocksFresh(0.4))) return result;
  result = *raw;
  result.detections.clear();
  for (const auto& detection : raw->detections)
  {
    // 危险物块仍交给框口和近距防危险逻辑，不能因禁选而隐藏。
    const auto* located = localizedDetection(detection, *raw);
    if (!rules_enabled_ || detection.class_id == 1 ||
        (located && detectionAllowed(*located)))
      result.detections.push_back(detection);
  }
  // 保留实际发布的过滤结果，以图像时间戳关联近距节点的异步反馈。
  if (rules_enabled_ && !result.header.stamp.isZero())
  {
    if (filtered_frames_.empty() ||
        filtered_frames_.back().message->header.stamp != result.header.stamp)
    {
      filtered_frames_.push_back({Detection2DArrayConstPtr(new Detection2DArray(result)),
                                  blocks_rx_});
      if (filtered_frames_.size() > 24) filtered_frames_.pop_front();
    }
    else
    {
      filtered_frames_.back().message.reset(new Detection2DArray(result));
    }
  }
  return result;
}

FineAlignInfo WorldModel::fineAlign() const
{
  auto result = fine_align_;
  if (!rules_enabled_ || !result.valid) return result;
  // 反馈的 header.stamp 是产生反馈的图像时间戳。只查询当时发布的
  // 合法候选，避免用下一图像帧（检测框可能合并或消失）重新解释反馈。
  const auto now = std::chrono::steady_clock::now();
  const Detection2DArray* frame = nullptr;
  for (auto it = filtered_frames_.rbegin(); it != filtered_frames_.rend(); ++it)
  {
    if (it->message->header.stamp == result.image_stamp &&
        std::chrono::duration<double>(now - it->received).count() <= 0.4)
    {
      frame = it->message.get();
      break;
    }
  }
  bool allowed = false;
  if (frame && frame->image_width && frame->image_height && odomFresh(0.5))
  {
    for (const auto& d : frame->detections)
    {
      if (d.class_id != result.target_class_id) continue;
      const double u = 0.5*(d.x1+d.x2)/frame->image_width;
      const double v = 0.5*(d.y1+d.y2)/frame->image_height;
      const double bottom = static_cast<double>(d.y2)/frame->image_height;
      const double err = std::hypot(u-(feedback_u_center_+result.err_u),
          std::min(std::abs(v-(feedback_v_center_+result.err_v)),
                   std::abs(bottom-(feedback_v_center_+result.err_v))));
      if (err < 0.01) { allowed = true; break; }
    }
  }
  if (!allowed)
  {
    result.valid = result.ready = result.centered = result.target_in_frame = false;
    result.vx = result.vy = result.wz = 0;
    result.state = frame ? "rule_target_rejected" : "rule_target_unlocalized";
  }
  return result;
}

void WorldModel::onOnline(const std_msgs::BoolConstPtr& msg)
{
  online_ = msg->data;
}

void WorldModel::onState(const VehicleStateConstPtr& msg)
{
  source_ = msg->source;
}

void WorldModel::onFieldStatus(const FieldStatusConstPtr& msg)
{
  field_.spawn_id = msg->spawn_id;
  field_.safe_zone = msg->safe_zone;
  field_.known = true;
}

void WorldModel::onEvent(const VehicleEventConstPtr& msg)
{
  // 协议里目前只有 code=2（急停）。一旦收到就锁存。
  if (msg->code == 2)
  {
    estop_ = true;
  }
}

void WorldModel::onOdom(const nav_msgs::OdometryConstPtr& msg)
{
  const auto now = std::chrono::steady_clock::now();
  const auto& q = msg->pose.pose.orientation;
  const double new_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  if (!have_initial_yaw_)
  {
    have_initial_yaw_ = true;
    initial_yaw_ = new_yaw;
  }

  if (odom_.valid)
  {
    const double dt =
        std::chrono::duration<double>(now - odom_.last_rx).count();
    if (dt > 1e-3)
    {
      const double dyaw = std::atan2(std::sin(new_yaw - odom_.yaw),
                                     std::cos(new_yaw - odom_.yaw));
      odom_.yaw_rate = dyaw / dt;
    }
  }

  odom_.x = msg->pose.pose.position.x;
  odom_.y = msg->pose.pose.position.y;
  odom_.yaw = new_yaw;
  odom_.valid = true;
  odom_.last_rx = now;
}

bool WorldModel::odomFresh(double max_age_s) const
{
  if (!odom_.valid)
  {
    return false;
  }
  const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    odom_.last_rx)
          .count();
  return age_s <= max_age_s;
}

double WorldModel::chassisYaw() const
{
  const double yaw = odom_.yaw + chassis_yaw_offset_;
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

double WorldModel::initialChassisYaw() const
{
  const double yaw = initial_yaw_ + chassis_yaw_offset_;
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

double WorldModel::fieldInitialChassisYaw() const
{
  const double yaw = initial_yaw_ + chassis_yaw_offset_ +
                     (departure_reverse_ ? M_PI : 0.0);
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

void WorldModel::onBlocks(const BlockDetectionArrayConstPtr& msg)
{
  blocks_ = msg;
  blocks_pose_valid_ = odomFresh(0.5);
  blocks_pose_ = {odom_.x, odom_.y, chassisYaw()};
  blocks_rx_ = std::chrono::steady_clock::now();
  ++blocks_seq_;
}

bool WorldModel::blocksFresh(double max_age_s) const
{
  if (!blocks_)
  {
    return false;
  }
  const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    blocks_rx_)
          .count();
  return age_s <= max_age_s;
}

Detection2DArrayConstPtr WorldModel::rawForBlocks(double max_age_s) const
{
  if (!blocksFresh(max_age_s) || blocks_->header.stamp.isZero()) return {};
  const auto now = std::chrono::steady_clock::now();
  for (auto it = raw_frames_.rbegin(); it != raw_frames_.rend(); ++it)
    if (it->message->header.stamp == blocks_->header.stamp &&
        std::chrono::duration<double>(now-it->received).count() <= max_age_s)
      return it->message;
  return {};
}

void WorldModel::onNearBlocks(const Detection2DArrayConstPtr& msg)
{
  near_blocks_ = msg;
  near_blocks_rx_ = std::chrono::steady_clock::now();
  ++near_blocks_seq_;
  raw_frames_.push_back({msg, near_blocks_rx_});
  if (raw_frames_.size() > 24) raw_frames_.pop_front();
}

bool WorldModel::nearBlocksFresh(double max_age_s) const
{
  if (!near_blocks_)
  {
    return false;
  }
  const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    near_blocks_rx_)
          .count();
  return age_s <= max_age_s;
}

void WorldModel::onFineAlign(const FineAlignFeedbackConstPtr& msg)
{
  fine_align_.valid = msg->valid;
  fine_align_.ready = msg->ready_to_enclose;
  fine_align_.centered = msg->centered;
  fine_align_.target_in_frame = msg->target_in_frame;
  fine_align_.vx = msg->vx;
  fine_align_.vy = msg->vy;
  fine_align_.wz = msg->wz;
  fine_align_.err_u = msg->err_u;
  fine_align_.err_v = msg->err_v;
  fine_align_.confidence = msg->confidence;
  fine_align_.target_class_id = msg->target_class_id;
  fine_align_.image_stamp = msg->header.stamp;
  fine_align_.state = msg->state;
  fine_align_.received = true;
  fine_align_.last_rx = std::chrono::steady_clock::now();
}

bool WorldModel::fineAlignFresh(double max_age_s) const
{
  if (!fine_align_.received)
  {
    return false;
  }
  const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    fine_align_.last_rx)
          .count();
  return age_s <= max_age_s;
}

void WorldModel::onFrameGate(const FrameGateFeedbackConstPtr& msg)
{
  frame_gate_.valid = msg->valid;
  frame_gate_.frame_known = msg->frame_known;
  frame_gate_.inside_target_count = msg->inside_target_count;
  frame_gate_.partial_target_count = msg->partial_target_count;
  frame_gate_.inside_other_count = msg->inside_other_count;
  frame_gate_.suitable = msg->suitable;
  frame_gate_.separable = msg->separable;
  frame_gate_.forbidden_blocked = msg->forbidden_blocked;
  frame_gate_.pair_gap = msg->pair_gap;
  frame_gate_.adjust_vx = msg->adjust_vx;
  frame_gate_.adjust_vy = msg->adjust_vy;
  frame_gate_.keeper_u = msg->keeper_u;
  frame_gate_.keeper_v = msg->keeper_v;
  frame_gate_.keeper_class_id = msg->keeper_class_id;
  frame_gate_.detection_seq = msg->detection_seq;
  frame_gate_.other_u = msg->other_u;
  frame_gate_.other_v = msg->other_v;
  frame_gate_.confidence = msg->confidence;
  frame_gate_.state = msg->state;
  frame_gate_.received = true;
  frame_gate_.last_rx = std::chrono::steady_clock::now();
}

bool WorldModel::frameGateFresh(double max_age_s) const
{
  if (!frame_gate_.received)
  {
    return false;
  }
  const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    frame_gate_.last_rx)
          .count();
  return age_s <= max_age_s;
}

}  // namespace rescue_control
