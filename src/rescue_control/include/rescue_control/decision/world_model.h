#pragma once

#include <cstdint>

#include <rescue_control/FieldStatus.h>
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

// 决策层的只读世界状态。所有写入来自 ROS 订阅回调，BT 节点只读。
// 当前主循环是单线程 ros::spin()，回调与 tick 同线程，因此这里不加锁。
class WorldModel
{
public:
  void onOnline(const std_msgs::BoolConstPtr& msg);
  void onState(const VehicleStateConstPtr& msg);
  void onFieldStatus(const FieldStatusConstPtr& msg);
  void onEvent(const VehicleEventConstPtr& msg);

  bool online() const { return online_; }
  // 默认 0（遥控/未知），未知时同样不满足上位机条件。
  uint8_t source() const { return source_; }
  // 收到 EVENT code=2 后锁存，按约定只有重启节点才会清除。
  bool estopped() const { return estop_; }
  const FieldInfo& field() const { return field_; }
  bool fieldKnown() const { return field_.known; }

private:
  bool online_ = false;
  uint8_t source_ = 0;
  bool estop_ = false;
  FieldInfo field_;
};

}  // namespace rescue_control
