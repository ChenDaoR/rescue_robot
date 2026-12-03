#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include <exception>
#include <memory>
#include <string>

#include <rescue_control/bt_nodes/guards.h>
#include <rescue_control/bt_nodes/motion.h>
#include <rescue_control/decision/world_model.h>

namespace rescue_control
{

class DecisionNode
{
public:
  DecisionNode()
    : nh_()
    , pnh_("~")
  {
    pnh_.param("tick_rate", tick_rate_, 20.0);
    pnh_.param("zero_on_abort", zero_on_abort_, true);
    if (tick_rate_ <= 0.0)
    {
      ROS_WARN("[decision] invalid tick_rate %.2f, using 20 Hz", tick_rate_);
      tick_rate_ = 20.0;
    }

    online_sub_ = nh_.subscribe("/vehicle/online", 10,
                                &WorldModel::onOnline, &world_);
    state_sub_ = nh_.subscribe("/vehicle/state", 10,
                               &WorldModel::onState, &world_);
    field_sub_ = nh_.subscribe("/vehicle/field_status", 10,
                               &WorldModel::onFieldStatus, &world_);
    event_sub_ = nh_.subscribe("/vehicle/event", 10,
                               &WorldModel::onEvent, &world_);

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/decision/cmd_vel", 1);
  }

  bool init()
  {
    factory_.registerNodeType<VehicleOnline>("VehicleOnline", &world_);
    factory_.registerNodeType<HostControlActive>("HostControlActive", &world_);
    factory_.registerNodeType<NotEmergedStop>("NotEmergedStop", &world_);
    factory_.registerNodeType<FieldStatusKnown>("FieldStatusKnown", &world_);
    factory_.registerNodeType<IdleAction>("Idle");
    factory_.registerNodeType<CmdVelFor>("CmdVelFor", &cmd_vel_pub_);

    std::string tree_file;
    if (!pnh_.getParam("tree_file", tree_file) || tree_file.empty())
    {
      ROS_FATAL("[decision] parameter ~tree_file is required "
                "(use decision.launch or pass _tree_file:=.../bt/main.xml)");
      return false;
    }

    try
    {
      tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(tree_file));
    }
    catch (const std::exception& e)
    {
      ROS_FATAL("[decision] failed to load tree [%s]: %s",
                tree_file.c_str(), e.what());
      return false;
    }

    ROS_INFO("[decision] loaded tree: %s", tree_file.c_str());
    return true;
  }

  void start()
  {
    timer_ = nh_.createTimer(ros::Duration(1.0 / tick_rate_),
                             &DecisionNode::onTick, this);
  }

  void shutdownCleanup()
  {
    if (tree_)
    {
      tree_->haltTree();
    }
    publishZero();
  }

private:
  // 与树内守卫同义的独立检查；树外看门狗不依赖 BT 的返回值。
  std::string unsafeReason() const
  {
    if (!world_.online())
    {
      return "vehicle offline";
    }
    if (world_.estopped())
    {
      return "emergency stop latched (restart node to clear)";
    }
    if (world_.source() != 1)
    {
      return "control source is not HOST";
    }
    if (!world_.fieldKnown())
    {
      return "FIELD_STATUS not received";
    }
    return {};
  }

  void publishZero()
  {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
  }

  void onTick(const ros::TimerEvent&)
  {
    if (!tree_ || fatal_)
    {
      return;
    }

    const std::string reason = unsafeReason();
    if (!reason.empty())
    {
      if (armed_)
      {
        armed_ = false;
        last_idle_reason_ = reason;
        tree_->haltTree();
        if (zero_on_abort_)
        {
          publishZero();
        }
        ROS_WARN("[decision] ABORT: %s", reason.c_str());
      }
      else if (reason != last_idle_reason_)
      {
        last_idle_reason_ = reason;
        ROS_INFO("[decision] IDLE: waiting (%s)", reason.c_str());
      }
      return;
    }

    if (!armed_)
    {
      armed_ = true;
      last_idle_reason_.clear();
      ROS_INFO("[decision] ARMED: spawn=%u safe_zone=%u",
               static_cast<unsigned>(world_.field().spawn_id),
               static_cast<unsigned>(world_.field().safe_zone));
    }

    try
    {
      tree_->tickOnce();
    }
    catch (const std::exception& e)
    {
      fatal_ = true;
      timer_.stop();
      tree_->haltTree();
      publishZero();
      ROS_ERROR("[decision] tree tick failed: %s; stopped", e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  // 订阅者持有 &world_，因此 world_ 必须声明在订阅者之前（更晚析构）。
  WorldModel world_;
  ros::Subscriber online_sub_;
  ros::Subscriber state_sub_;
  ros::Subscriber field_sub_;
  ros::Subscriber event_sub_;
  ros::Publisher cmd_vel_pub_;
  ros::Timer timer_;

  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;

  double tick_rate_ = 20.0;
  bool zero_on_abort_ = true;
  bool armed_ = false;
  bool fatal_ = false;
  std::string last_idle_reason_;
};

}  // namespace rescue_control

int main(int argc, char** argv)
{
  ros::init(argc, argv, "decision_node");
  rescue_control::DecisionNode node;
  if (!node.init())
  {
    return 1;
  }
  node.start();
  ros::spin();
  node.shutdownCleanup();
  return 0;
}
