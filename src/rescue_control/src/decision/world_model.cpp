#include <rescue_control/decision/world_model.h>

#include <cmath>

namespace rescue_control
{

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

void WorldModel::onBlocks(const BlockDetectionArrayConstPtr& msg)
{
  blocks_ = msg;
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
