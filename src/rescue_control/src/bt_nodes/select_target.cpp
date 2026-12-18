#include <rescue_control/bt_nodes/select_target.h>

#include <algorithm>
#include <cmath>

namespace rescue_control
{

namespace
{

bool classAllowed(int class_mask, uint8_t class_id)
{
  const int id = static_cast<int>(class_id);
  return id >= 0 && id < 32 && ((class_mask >> id) & 1) != 0;
}

}  // namespace

bool findBestTarget(const WorldModel& world, const TargetFilter& filter,
                    double odom_timeout, double blocks_timeout,
                    TargetCandidate& best, std::string& reason,
                    std::vector<TargetCandidate>* valid,
                    std::vector<TargetCandidate>* filtered)
{
  if (!world.odomFresh(odom_timeout))
  {
    reason = "odometry stale";
    return false;
  }
  if (!world.blocksFresh(blocks_timeout) || !world.blocks())
  {
    reason = "no fresh detections";
    return false;
  }

  const OdomInfo& odom = world.odom();
  // blocks_camera 的 forward/left 是相机系；实车相机与底盘同向，
  // 所以用底盘 yaw（odom body yaw + 雷达安装偏角）转到地图系。
  const double chassis_yaw = world.chassisYaw();
  const double c = std::cos(chassis_yaw);
  const double s = std::sin(chassis_yaw);
  const double corridor_rad = filter.corridor_deg * M_PI / 180.0;

  std::vector<TargetCandidate> valid_storage;
  std::vector<TargetCandidate> filtered_storage;
  auto& valid_out = valid ? *valid : valid_storage;
  auto& filtered_out = filtered ? *filtered : filtered_storage;
  valid_out.clear();
  filtered_out.clear();

  const auto& detections = world.blocks()->detections;
  for (size_t i = 0; i < detections.size(); ++i)
  {
    const auto& detection = detections[i];
    if (!classAllowed(filter.class_mask, detection.class_id))
    {
      continue;
    }
    const double forward = detection.forward_m;
    const double left = detection.left_m;
    const double confidence = detection.confidence;
    if (!std::isfinite(forward) || !std::isfinite(left) ||
        !std::isfinite(confidence) || confidence < filter.min_conf)
    {
      continue;
    }

    TargetCandidate candidate;
    candidate.index = static_cast<int>(i);
    candidate.class_id = static_cast<int>(detection.class_id);
    candidate.map_x = odom.x + c * forward - s * left;
    candidate.map_y = odom.y + s * forward + c * left;
    candidate.range = std::hypot(forward, left);
    candidate.bearing_rad = std::atan2(left, forward);
    candidate.confidence = confidence;
    if (!world.detectionAllowed(detection)) continue;
    if (!world.rulesEnabled() && filter.zone_valid && candidate.map_x >= filter.zone_x_min &&
        candidate.map_x <= filter.zone_x_max &&
        candidate.map_y >= filter.zone_y_min &&
        candidate.map_y <= filter.zone_y_max)
    {
      continue;
    }
    valid_out.push_back(candidate);

    if (candidate.range < filter.range_min ||
        candidate.range > filter.range_max)
    {
      continue;
    }
    if (std::fabs(candidate.bearing_rad) > corridor_rad)
    {
      continue;
    }
    filtered_out.push_back(candidate);
  }

  if (filtered_out.empty())
  {
    reason = "no selectable target";
    return false;
  }

  for (auto& candidate : filtered_out)
  {
    candidate.neighbors = 0;
    for (const auto& other : valid_out)
    {
      if (other.index == candidate.index)
      {
        continue;
      }
      const double dx = other.map_x - candidate.map_x;
      const double dy = other.map_y - candidate.map_y;
      if (std::hypot(dx, dy) <= filter.isolation_radius)
      {
        ++candidate.neighbors;
      }
    }
    candidate.score = 10.0 * candidate.neighbors + candidate.range -
                      0.5 * candidate.confidence;
  }

  best = *std::min_element(filtered_out.begin(), filtered_out.end(),
                           [](const TargetCandidate& a,
                              const TargetCandidate& b) {
                             return a.score < b.score;
                           });
  reason.clear();
  return true;
}

SelectTarget::SelectTarget(const std::string& name,
                           const BT::NodeConfig& config,
                           const WorldModel* world)
  : BT::SyncActionNode(name, config)
  , world_(world)
{}

BT::PortsList SelectTarget::providedPorts()
{
  return { BT::InputPort<int>("class_mask", 1,
                              "target class bitmask, bit class_id"),
           BT::InputPort<double>("min_conf", 0.5,
                                 "minimum detection confidence"),
           BT::InputPort<double>("range_min", 0.5,
                                 "minimum target distance, meters"),
           BT::InputPort<double>("range_max", 1.3,
                                 "maximum target distance, meters"),
           BT::InputPort<double>("corridor_deg", 35.0,
                                 "max |bearing| from body +x, degrees"),
           BT::InputPort<double>("isolation_radius", 0.3,
                                 "neighbor radius for isolation score, meters"),
           BT::InputPort<double>("odom_timeout", 0.5,
                                 "max accepted odometry age, seconds"),
           BT::InputPort<double>("blocks_timeout", 0.4,
                                 "max accepted detection age, seconds"),
           BT::OutputPort<double>("target_x", "target map x, meters"),
           BT::OutputPort<double>("target_y", "target map y, meters"),
           BT::OutputPort<int>("target_class", "target class id"),
           BT::OutputPort<double>("target_range", "distance at selection, m"),
           BT::OutputPort<double>("target_bearing_deg",
                                 "body bearing at selection, degrees"),
           BT::OutputPort<double>("target_conf", "detection confidence") };
}

BT::NodeStatus SelectTarget::tick()
{
  TargetFilter filter;
  double odom_timeout = 0.5;
  double blocks_timeout = 0.4;

  if (!getInput("class_mask", filter.class_mask) ||
      !getInput("min_conf", filter.min_conf) ||
      !getInput("range_min", filter.range_min) ||
      !getInput("range_max", filter.range_max) ||
      !getInput("corridor_deg", filter.corridor_deg) ||
      !getInput("isolation_radius", filter.isolation_radius) ||
      !getInput("odom_timeout", odom_timeout) ||
      !getInput("blocks_timeout", blocks_timeout))
  {
    ROS_ERROR("[SelectTarget:%s] missing input port", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(filter.min_conf) || !std::isfinite(filter.range_min) ||
      !std::isfinite(filter.range_max) || !std::isfinite(filter.corridor_deg) ||
      !std::isfinite(filter.isolation_radius) || !std::isfinite(odom_timeout) ||
      !std::isfinite(blocks_timeout))
  {
    ROS_ERROR("[SelectTarget:%s] non-finite parameter", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (filter.class_mask < 0)
  {
    ROS_WARN("[SelectTarget:%s] invalid class_mask %d, using 1",
             name().c_str(), filter.class_mask);
    filter.class_mask = 1;
  }
  if (filter.min_conf < 0.0 || filter.min_conf > 1.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid min_conf %.2f, using 0.5",
             name().c_str(), filter.min_conf);
    filter.min_conf = 0.5;
  }
  if (filter.range_min <= 0.0 || filter.range_max <= filter.range_min)
  {
    ROS_WARN("[SelectTarget:%s] invalid range [%.2f, %.2f], using [0.5, 1.3]",
             name().c_str(), filter.range_min, filter.range_max);
    filter.range_min = 0.5;
    filter.range_max = 1.3;
  }
  if (filter.corridor_deg <= 0.0 || filter.corridor_deg > 180.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid corridor %.1f deg, using 35",
             name().c_str(), filter.corridor_deg);
    filter.corridor_deg = 35.0;
  }
  if (filter.isolation_radius <= 0.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid isolation_radius %.2f, using 0.3",
             name().c_str(), filter.isolation_radius);
    filter.isolation_radius = 0.3;
  }
  if (odom_timeout <= 0.0)
  {
    odom_timeout = 0.5;
  }
  if (blocks_timeout <= 0.0)
  {
    blocks_timeout = 0.4;
  }

  std::vector<TargetCandidate> valid;
  std::vector<TargetCandidate> filtered;
  TargetCandidate best;
  std::string reason;
  if (!findBestTarget(*world_, filter, odom_timeout, blocks_timeout, best,
                      reason, &valid, &filtered))
  {
    if (reason == "odometry stale")
    {
      ROS_WARN("[SelectTarget:%s] odometry stale (> %.2f s), cannot select",
               name().c_str(), odom_timeout);
    }
    else if (reason == "no fresh detections")
    {
      ROS_WARN("[SelectTarget:%s] no fresh detections (> %.2f s), cannot select",
               name().c_str(), blocks_timeout);
    }
    else
    {
      ROS_WARN("[SelectTarget:%s] no selectable target "
               "(class_mask=0x%02x conf>=%.2f range=[%.2f, %.2f] m "
               "corridor=%.1f deg)", name().c_str(), filter.class_mask,
               filter.min_conf, filter.range_min, filter.range_max,
               filter.corridor_deg);
    }
    return BT::NodeStatus::FAILURE;
  }

  const OdomInfo& odom = world_->odom();
  ROS_INFO("[SelectTarget:%s] robot=(%.2f, %.2f, %.1f deg) total=%zu "
           "valid=%zu in_range_corridor=%zu", name().c_str(), odom.x, odom.y,
           world_->chassisYaw() * 180.0 / M_PI,
           world_->blocks()->detections.size(),
           valid.size(), filtered.size());

  for (const auto& candidate : filtered)
  {
    ROS_INFO("[SelectTarget:%s] candidate #%d class=%d map=(%.2f, %.2f) "
             "range=%.2f m bearing=%.1f deg conf=%.2f neighbors=%d score=%.2f",
             name().c_str(), candidate.index, candidate.class_id,
             candidate.map_x, candidate.map_y, candidate.range,
             candidate.bearing_rad * 180.0 / M_PI, candidate.confidence,
             candidate.neighbors, candidate.score);
  }

  if (!setOutput("target_x", best.map_x) ||
      !setOutput("target_y", best.map_y) ||
      !setOutput("target_class", best.class_id) ||
      !setOutput("target_range", best.range) ||
      !setOutput("target_bearing_deg", best.bearing_rad * 180.0 / M_PI) ||
      !setOutput("target_conf", best.confidence))
  {
    ROS_ERROR("[SelectTarget:%s] failed to write target outputs",
              name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  ROS_INFO("[SelectTarget:%s] selected #%d class=%d range=%.2f m "
           "bearing=%.1f deg conf=%.2f -> map=(%.2f, %.2f)", name().c_str(),
           best.index, best.class_id, best.range,
           best.bearing_rad * 180.0 / M_PI, best.confidence, best.map_x,
           best.map_y);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace rescue_control
