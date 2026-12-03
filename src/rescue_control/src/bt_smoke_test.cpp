#include <behaviortree_cpp/bt_factory.h>
#include <ros/ros.h>

#include <string>

class RosOk : public BT::SyncActionNode
{
public:
  RosOk(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    return ros::ok() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class Log : public BT::SyncActionNode
{
public:
  Log(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("message") };
  }

  BT::NodeStatus tick() override
  {
    auto msg = getInput<std::string>("message");
    if (!msg)
    {
      ROS_ERROR("missing required input [message]");
      return BT::NodeStatus::FAILURE;
    }
    ROS_INFO("%s", msg.value().c_str());
    return BT::NodeStatus::SUCCESS;
  }
};

static const char* kXml = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="SmokeTest">
    <Sequence>
      <RosOk/>
      <Log message="BehaviorTree.CPP 4.11 + ROS 1 integration OK"/>
    </Sequence>
  </BehaviorTree>
</root>
)";

int main(int argc, char** argv)
{
  ros::init(argc, argv, "bt_smoke_test", ros::init_options::AnonymousName);

  // 3.8 的 API 与 4.11 不兼容，这里显式拦住旧版本库。
  const int required_version = 4 * 10000 + 11 * 100;
  if (BT::LibraryVersionNumber() < required_version)
  {
    ROS_FATAL("BehaviorTree.CPP %s found, 4.11+ required",
              BT::LibraryVersionString());
    return 1;
  }
  ROS_INFO("BehaviorTree.CPP version: %s", BT::LibraryVersionString());

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<RosOk>("RosOk");
  factory.registerNodeType<Log>("Log");
  factory.registerBehaviorTreeFromText(kXml);

  auto tree = factory.createTree("SmokeTest");
  const auto status = tree.tickWhileRunning();
  ROS_INFO("tree status: %s", BT::toStr(status).c_str());

  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
