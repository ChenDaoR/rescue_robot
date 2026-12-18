#include <rescue_control/bt_nodes/post_enclose_turn.h>

#include <geometry_msgs/Twist.h>

#include <cmath>
#include <vector>

namespace rescue_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTurnTolRad = 1.5 * kPi / 180.0;
// 与捕获目标中心太近的框视为同一个物块的重复检测。
constexpr double kDuplicateRadius = 0.08;

double secondsSince(const std::chrono::steady_clock::time_point& t)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t)
      .count();
}

double wrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool classAllowed(int mask, int class_id)
{
  return class_id >= 0 && class_id < 32 && ((mask >> class_id) & 1) != 0;
}

}  // namespace

PostEncloseTurn::PostEncloseTurn(const std::string& name,
                                 const BT::NodeConfig& config,
                                 MotionPlanner* motion_planner,
                                 const WorldModel* world)
  : BT::StatefulActionNode(name, config)
  , motion_planner_(motion_planner)
  , world_(world)
{}

BT::PortsList PostEncloseTurn::providedPorts()
{
  return { BT::InputPort<bool>("enable", true,
                               "enable the post-enclose nudge"),
           BT::InputPort<double>("detect_timeout", 0.3,
                                 "max accepted camera detection age, s"),
           BT::InputPort<double>("wait_timeout", 1.0,
                                 "max wait for fresh camera detections, s"),
           BT::InputPort<double>("window", 0.5,
                                 "observation window after enclosing, s"),
           BT::InputPort<int>("min_hits", 2,
                              "minimum frames with another block in view"),
           BT::InputPort<double>("min_score", 0.5,
                                 "minimum detection confidence"),
           BT::InputPort<int>("class_mask", 15,
                              "block class bitmask, bit class_id"),
           BT::InputPort<double>("center_u", 0.5,
                                 "image column of the enclosed block, 0..1"),
           BT::InputPort<double>("center_v", 0.77,
                                 "image row of the enclosed block, 0..1"),
           BT::InputPort<double>("min_v", 0.52,
                                 "minimum normalized image row for near blocks"),
           BT::InputPort<double>("direction_deadband", 0.02,
                                 "ignore other-block centroids this close to "
                                 "the image column center, normalized"),
           BT::InputPort<double>("turn_deg", 6.0,
                                 "fixed nudge angle, deg"),
           BT::InputPort<double>("turn_wz", 0.25,
                                 "nudge angular velocity, rad/s"),
           BT::InputPort<double>("settle", 0.2,
                                 "zero-speed settle before success, s"),
           BT::InputPort<double>("timeout", 3.0,
                                 "overall nudge timeout, s"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, s") };
}

BT::NodeStatus PostEncloseTurn::onStart()
{
  auto need = [this](const char* key, auto& out) {
    if (!getInput(key, out))
    {
      ROS_ERROR("[PostEncloseTurn:%s] missing input port: %s",
                name().c_str(), key);
      return false;
    }
    return true;
  };

  if (!need("enable", enable_) ||
      !need("detect_timeout", detect_timeout_) ||
      !need("wait_timeout", wait_timeout_) ||
      !need("window", window_) ||
      !need("min_hits", min_hits_) ||
      !need("min_score", min_score_) ||
      !need("class_mask", class_mask_) ||
      !need("center_u", center_u_) ||
      !need("center_v", center_v_) ||
      !need("min_v", min_v_) ||
      !need("direction_deadband", direction_deadband_) ||
      !need("turn_deg", turn_deg_) ||
      !need("turn_wz", turn_wz_) ||
      !need("settle", settle_) ||
      !need("timeout", timeout_) ||
      !need("odom_timeout", odom_timeout_))
  {
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  const bool valid = std::isfinite(detect_timeout_) &&
                     std::isfinite(wait_timeout_) && std::isfinite(window_) &&
                     std::isfinite(min_score_) && std::isfinite(center_u_) &&
                     std::isfinite(center_v_) && std::isfinite(min_v_) &&
                     std::isfinite(direction_deadband_) &&
                     std::isfinite(turn_deg_) && std::isfinite(turn_wz_) &&
                     std::isfinite(settle_) && std::isfinite(timeout_) &&
                     std::isfinite(odom_timeout_) && detect_timeout_ > 0.0 &&
                     wait_timeout_ > 0.0 && window_ > 0.0 && min_hits_ >= 1 &&
                     min_score_ >= 0.0 && min_score_ <= 1.0 &&
                     center_u_ >= 0.0 && center_u_ <= 1.0 &&
                     center_v_ >= 0.0 && center_v_ <= 1.0 &&
                     min_v_ >= 0.0 && min_v_ <= 1.0 &&
                     direction_deadband_ >= 0.0 && turn_deg_ > 0.0 &&
                     turn_wz_ > 0.0 && settle_ >= 0.0 && timeout_ > 0.0 &&
                     odom_timeout_ > 0.0;
  if (!valid)
  {
    ROS_ERROR("[PostEncloseTurn:%s] invalid parameter; skipping nudge",
              name().c_str());
    publishZero();
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  const auto now = std::chrono::steady_clock::now();
  start_time_ = now;
  wait_start_ = now;
  observe_start_ = now;
  turn_start_ = now;
  settle_start_ = now;
  last_log_ = now;
  last_seq_ = 0;
  other_hits_ = 0;
  other_u_sum_ = 0.0;
  turn_dir_ = 1;
  turn_last_yaw_ = 0.0;
  turn_accum_rad_ = 0.0;
  phase_ = Phase::kWaitFresh;
  publishZero();

  if (!enable_)
  {
    ROS_INFO("[PostEncloseTurn:%s] disabled; skip", name().c_str());
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  ROS_INFO("[PostEncloseTurn:%s] params: window=%.2f s hits>=%d "
           "score>=%.2f mask=0x%02x center=(%.2f, %.2f) deadband=%.3f "
           "turn=%.1f deg at %.2f rad/s settle=%.2f s timeout=%.1f s",
           name().c_str(), window_, min_hits_, min_score_, class_mask_,
           center_u_, center_v_, direction_deadband_, turn_deg_, turn_wz_,
           settle_, timeout_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PostEncloseTurn::onRunning()
{
  const auto now = std::chrono::steady_clock::now();

  if (phase_ == Phase::kDone)
  {
    return BT::NodeStatus::SUCCESS;
  }

  if (secondsSince(start_time_) >= timeout_)
  {
    return skip("timeout");
  }

  switch (phase_)
  {
    case Phase::kWaitFresh:
    {
      if (world_->nearBlocksFresh(detect_timeout_))
      {
        last_seq_ = world_->nearBlocksSeq();
        observe_start_ = now;
        phase_ = Phase::kObserve;
        ROS_INFO("[PostEncloseTurn:%s] camera detections ready; observe "
                 "%.2f s for other blocks", name().c_str(), window_);
        return BT::NodeStatus::RUNNING;
      }
      if (secondsSince(wait_start_) >= wait_timeout_)
      {
        return skip("no fresh camera detections");
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kObserve:
    {
      const uint64_t seq = world_->nearBlocksSeq();
      if (seq != last_seq_)
      {
        last_seq_ = seq;
        const auto msg = world_->nearBlocks();
        if (msg && msg->image_width > 0 && msg->image_height > 0)
        {
          const double width = static_cast<double>(msg->image_width);
          const double height = static_cast<double>(msg->image_height);
          struct Candidate
          {
            double u;
            double v;
            double score;
          };
          std::vector<Candidate> candidates;
          candidates.reserve(msg->detections.size());
          for (const auto& det : msg->detections)
          {
            if (det.x2 <= det.x1 || det.y2 <= det.y1)
            {
              continue;
            }
            if (det.score < min_score_ ||
                !classAllowed(class_mask_, static_cast<int>(det.class_id)))
            {
              continue;
            }
            const double u = 0.5 * (static_cast<double>(det.x1) +
                                    static_cast<double>(det.x2)) / width;
            const double v = 0.5 * (static_cast<double>(det.y1) +
                                    static_cast<double>(det.y2)) / height;
            if (u < 0.0 || u > 1.0 || v < min_v_ || v > 1.0)
            {
              continue;
            }
            candidates.push_back({u, v, det.score});
          }

          if (!candidates.empty())
          {
            size_t captured = 0;
            double best_dist = std::hypot(candidates[0].u - center_u_,
                                          candidates[0].v - center_v_);
            for (size_t i = 1; i < candidates.size(); ++i)
            {
              const double dist = std::hypot(candidates[i].u - center_u_,
                                             candidates[i].v - center_v_);
              if (dist < best_dist)
              {
                best_dist = dist;
                captured = i;
              }
            }

            double u_sum = 0.0;
            int count = 0;
            for (size_t i = 0; i < candidates.size(); ++i)
            {
              if (i == captured)
              {
                continue;
              }
              const double dist = std::hypot(candidates[i].u - candidates[captured].u,
                                             candidates[i].v - candidates[captured].v);
              if (dist <= kDuplicateRadius)
              {
                continue;
              }
              u_sum += candidates[i].u;
              ++count;
            }
            if (count > 0)
            {
              other_u_sum_ += u_sum / static_cast<double>(count);
              ++other_hits_;
              if (secondsSince(last_log_) >= 0.5)
              {
                last_log_ = now;
                ROS_INFO("[PostEncloseTurn:%s] other block in view: n=%d "
                         "mean_u=%.3f (captured at %.3f, %.3f)",
                         name().c_str(), count,
                         u_sum / static_cast<double>(count),
                         candidates[captured].u, candidates[captured].v);
              }
            }
          }
        }
      }

      if (secondsSince(observe_start_) < window_)
      {
        return BT::NodeStatus::RUNNING;
      }

      if (other_hits_ < min_hits_)
      {
        return skip("no other block in view");
      }

      const double mean_u = other_u_sum_ / static_cast<double>(other_hits_);
      const double err = mean_u - center_u_;
      if (std::abs(err) <= direction_deadband_)
      {
        return skip("other blocks straddle the image center");
      }

      if (!world_->odomFresh(odom_timeout_))
      {
        return skip("odometry stale before nudge");
      }

      // 图像右侧对应车体右侧：邻块在右则向左（+wz）转，把框边让开。
      turn_dir_ = (err > 0.0) ? 1 : -1;
      turn_last_yaw_ = world_->odom().yaw;
      turn_accum_rad_ = 0.0;
      turn_start_ = now;
      phase_ = Phase::kTurn;
      ROS_INFO("[PostEncloseTurn:%s] other blocks: hits=%d/%d mean_u=%.3f "
               "-> turn %s %.1f deg", name().c_str(), other_hits_, min_hits_,
               mean_u, turn_dir_ > 0 ? "CCW(+)" : "CW(-)", turn_deg_);
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kTurn:
    {
      if (!world_->odomFresh(odom_timeout_))
      {
        return skip("odometry stale during nudge");
      }

      const OdomInfo& odom = world_->odom();
      turn_accum_rad_ += wrapPi(odom.yaw - turn_last_yaw_);
      turn_last_yaw_ = odom.yaw;

      const double target_rad = turn_deg_ * kPi / 180.0;
      if (turn_dir_ * turn_accum_rad_ >= target_rad - kTurnTolRad)
      {
        publishZero();
        settle_start_ = now;
        phase_ = Phase::kSettle;
        ROS_INFO("[PostEncloseTurn:%s] nudge done: %.1f deg in %.2f s",
                 name().c_str(), turn_accum_rad_ * 180.0 / kPi,
                 secondsSince(turn_start_));
        return BT::NodeStatus::RUNNING;
      }

      publish(turn_dir_ * turn_wz_);
      if (secondsSince(last_log_) >= 0.2)
      {
        last_log_ = now;
        ROS_INFO("[PostEncloseTurn:%s] nudging %.1f / %.1f deg, cmd wz=%.3f",
                 name().c_str(), turn_accum_rad_ * 180.0 / kPi, turn_deg_,
                 turn_dir_ * turn_wz_);
      }
      return BT::NodeStatus::RUNNING;
    }

    case Phase::kSettle:
      publishZero();
      if (secondsSince(settle_start_) >= settle_)
      {
        phase_ = Phase::kDone;
        ROS_INFO("[PostEncloseTurn:%s] done after %.2f s", name().c_str(),
                 secondsSince(start_time_));
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::RUNNING;

    case Phase::kDone:
      return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void PostEncloseTurn::onHalted()
{
  publishZero();
  if (phase_ != Phase::kDone)
  {
    ROS_WARN("[PostEncloseTurn:%s] halted after %.2f s in phase %d",
             name().c_str(), secondsSince(start_time_),
             static_cast<int>(phase_));
  }
  phase_ = Phase::kDone;
}

void PostEncloseTurn::publish(double wz)
{
  geometry_msgs::Twist msg;
  msg.linear.x = 0.0;
  msg.angular.z = wz;
  motion_planner_->publish(msg);
}

void PostEncloseTurn::publishZero()
{
  publish(0.0);
}

BT::NodeStatus PostEncloseTurn::skip(const std::string& reason)
{
  publishZero();
  phase_ = Phase::kDone;
  ROS_INFO("[PostEncloseTurn:%s] skip: %s", name().c_str(), reason.c_str());
  return BT::NodeStatus::SUCCESS;
}

}  // namespace rescue_control
