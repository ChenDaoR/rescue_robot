#include <rescue_control/decision/world_model.h>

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

}  // namespace rescue_control
