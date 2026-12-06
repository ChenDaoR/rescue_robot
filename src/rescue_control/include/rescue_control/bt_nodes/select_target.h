#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <string>
#include <vector>

#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

// 目标过滤条件。搜索节点和 SelectTarget 共用，避免两处规则漂移。
struct TargetFilter
{
  int class_mask = 1;
  double min_conf = 0.5;
  double range_min = 0.5;
  double range_max = 1.3;
  double corridor_deg = 35.0;
  double isolation_radius = 0.3;
  // 本方安全区地图矩形（odom_aligned）；有效时丢弃矩形内的检测，
  // 避免把已经运进安全区的物块再次当成目标。
  bool zone_valid = false;
  double zone_x_min = 0.0;
  double zone_x_max = 0.0;
  double zone_y_min = 0.0;
  double zone_y_max = 0.0;
};

struct TargetCandidate
{
  int index = -1;
  int class_id = 0;
  double map_x = 0.0;
  double map_y = 0.0;
  double range = 0.0;
  double bearing_rad = 0.0;
  double confidence = 0.0;
  int neighbors = 0;
  double score = 0.0;
};

// 从最新 blocks_camera 检测中筛选可套取目标：
//   同类、置信度、距离带、车头走廊；按孤立度 -> 距离 -> 置信度排序。
// valid/filtered 非空时回填全部候选和通过过滤的候选，供调用方打日志。
// reason 在失败时写简短原因；本函数不打印日志（搜索节点按帧调用）。
bool findBestTarget(const WorldModel& world, const TargetFilter& filter,
                    double odom_timeout, double blocks_timeout,
                    TargetCandidate& best, std::string& reason,
                    std::vector<TargetCandidate>* valid = nullptr,
                    std::vector<TargetCandidate>* filtered = nullptr);

// 从最新相机系检测中选一个可套取的目标，换算成 odom_aligned 地图点写到黑板。
// 选择顺序：孤立（isolation_radius 内邻居少）→ 距离近 → 置信度高。
// 纯计算节点，不发速度；每次 tick 重新评估一次。
class SelectTarget : public BT::SyncActionNode
{
public:
  SelectTarget(const std::string& name, const BT::NodeConfig& config,
               const WorldModel* world);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  const WorldModel* world_;
};

}  // namespace rescue_control
