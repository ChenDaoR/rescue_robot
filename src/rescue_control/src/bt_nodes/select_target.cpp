#include <rescue_control/bt_nodes/select_target.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace rescue_control
{

namespace
{

struct Candidate
{
  int index = 0;
  int class_id = 0;
  double map_x = 0.0;
  double map_y = 0.0;
  double range = 0.0;
  double bearing_rad = 0.0;
  double confidence = 0.0;
  int neighbors = 0;
  double score = 0.0;
};

bool classAllowed(int class_mask, uint8_t class_id)
{
  const int id = static_cast<int>(class_id);
  return id >= 0 && id < 32 && ((class_mask >> id) & 1) != 0;
}

}  // namespace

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
  int class_mask = 1;
  double min_conf = 0.5;
  double range_min = 0.5;
  double range_max = 1.3;
  double corridor_deg = 35.0;
  double isolation_radius = 0.3;
  double odom_timeout = 0.5;
  double blocks_timeout = 0.4;

  if (!getInput("class_mask", class_mask) ||
      !getInput("min_conf", min_conf) ||
      !getInput("range_min", range_min) ||
      !getInput("range_max", range_max) ||
      !getInput("corridor_deg", corridor_deg) ||
      !getInput("isolation_radius", isolation_radius) ||
      !getInput("odom_timeout", odom_timeout) ||
      !getInput("blocks_timeout", blocks_timeout))
  {
    ROS_ERROR("[SelectTarget:%s] missing input port", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (!std::isfinite(min_conf) || !std::isfinite(range_min) ||
      !std::isfinite(range_max) || !std::isfinite(corridor_deg) ||
      !std::isfinite(isolation_radius) || !std::isfinite(odom_timeout) ||
      !std::isfinite(blocks_timeout))
  {
    ROS_ERROR("[SelectTarget:%s] non-finite parameter", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (class_mask < 0)
  {
    ROS_WARN("[SelectTarget:%s] invalid class_mask %d, using 1",
             name().c_str(), class_mask);
    class_mask = 1;
  }
  if (min_conf < 0.0 || min_conf > 1.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid min_conf %.2f, using 0.5",
             name().c_str(), min_conf);
    min_conf = 0.5;
  }
  if (range_min <= 0.0 || range_max <= range_min)
  {
    ROS_WARN("[SelectTarget:%s] invalid range [%.2f, %.2f], using [0.5, 1.3]",
             name().c_str(), range_min, range_max);
    range_min = 0.5;
    range_max = 1.3;
  }
  if (corridor_deg <= 0.0 || corridor_deg > 180.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid corridor %.1f deg, using 35",
             name().c_str(), corridor_deg);
    corridor_deg = 35.0;
  }
  if (isolation_radius <= 0.0)
  {
    ROS_WARN("[SelectTarget:%s] invalid isolation_radius %.2f, using 0.3",
             name().c_str(), isolation_radius);
    isolation_radius = 0.3;
  }
  if (odom_timeout <= 0.0)
  {
    odom_timeout = 0.5;
  }
  if (blocks_timeout <= 0.0)
  {
    blocks_timeout = 0.4;
  }

  if (!world_->odomFresh(odom_timeout))
  {
    ROS_WARN("[SelectTarget:%s] odometry stale (> %.2f s), cannot select",
             name().c_str(), odom_timeout);
    return BT::NodeStatus::FAILURE;
  }
  if (!world_->blocksFresh(blocks_timeout) || !world_->blocks())
  {
    ROS_WARN("[SelectTarget:%s] no fresh detections (> %.2f s), cannot select",
             name().c_str(), blocks_timeout);
    return BT::NodeStatus::FAILURE;
  }

  const OdomInfo& odom = world_->odom();
  const double c = std::cos(odom.yaw);
  const double s = std::sin(odom.yaw);
  const double corridor_rad = corridor_deg * M_PI / 180.0;

  std::vector<Candidate> valid;
  std::vector<Candidate> filtered;

  const auto& detections = world_->blocks()->detections;
  for (size_t i = 0; i < detections.size(); ++i)
  {
    const auto& detection = detections[i];
    if (!classAllowed(class_mask, detection.class_id))
    {
      continue;
    }
    const double forward = detection.forward_m;
    const double left = detection.left_m;
    const double confidence = detection.confidence;
    if (!std::isfinite(forward) || !std::isfinite(left) ||
        !std::isfinite(confidence) || confidence < min_conf)
    {
      continue;
    }

    Candidate candidate;
    candidate.index = static_cast<int>(i);
    candidate.class_id = static_cast<int>(detection.class_id);
    candidate.map_x = odom.x + c * forward - s * left;
    candidate.map_y = odom.y + s * forward + c * left;
    candidate.range = std::hypot(forward, left);
    candidate.bearing_rad = std::atan2(left, forward);
    candidate.confidence = confidence;
    valid.push_back(candidate);

    if (candidate.range < range_min || candidate.range > range_max)
    {
      continue;
    }
    if (std::fabs(candidate.bearing_rad) > corridor_rad)
    {
      continue;
    }
    filtered.push_back(candidate);
  }

  ROS_INFO("[SelectTarget:%s] robot=(%.2f, %.2f, %.1f deg) total=%zu "
           "valid=%zu in_range_corridor=%zu", name().c_str(), odom.x, odom.y,
           odom.yaw * 180.0 / M_PI, detections.size(), valid.size(),
           filtered.size());

  if (filtered.empty())
  {
    ROS_WARN("[SelectTarget:%s] no selectable target "
             "(class_mask=0x%02x conf>=%.2f range=[%.2f, %.2f] m "
             "corridor=%.1f deg)", name().c_str(), class_mask, min_conf,
             range_min, range_max, corridor_deg);
    return BT::NodeStatus::FAILURE;
  }

  for (auto& candidate : filtered)
  {
    candidate.neighbors = 0;
    for (const auto& other : valid)
    {
      if (other.index == candidate.index)
      {
        continue;
      }
      const double dx = other.map_x - candidate.map_x;
      const double dy = other.map_y - candidate.map_y;
      if (std::hypot(dx, dy) <= isolation_radius)
      {
        ++candidate.neighbors;
      }
    }
    candidate.score = 10.0 * candidate.neighbors + candidate.range -
                      0.5 * candidate.confidence;
    ROS_INFO("[SelectTarget:%s] candidate #%d class=%d map=(%.2f, %.2f) "
             "range=%.2f m bearing=%.1f deg conf=%.2f neighbors=%d score=%.2f",
             name().c_str(), candidate.index, candidate.class_id,
             candidate.map_x, candidate.map_y, candidate.range,
             candidate.bearing_rad * 180.0 / M_PI, candidate.confidence,
             candidate.neighbors, candidate.score);
  }

  const Candidate& best =
      *std::min_element(filtered.begin(), filtered.end(),
                        [](const Candidate& a, const Candidate& b) {
                          return a.score < b.score;
                        });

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
