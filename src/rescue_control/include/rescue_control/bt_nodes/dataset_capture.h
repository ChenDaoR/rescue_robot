#pragma once

#include <behaviortree_cpp/decorator_node.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <rescue_control/dataset_recorder.h>

namespace rescue_control {

// 采图随子树运行，独立单线程回调队列处理图像编码和写盘。
class DatasetCapture : public BT::DecoratorNode {
 public:
  DatasetCapture(const std::string& name, const BT::NodeConfig& config,
                 const ros::NodeHandle& private_nh);
  ~DatasetCapture() override;
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

 private:
  void stopCapture();
  ros::NodeHandle config_nh_;
  ros::CallbackQueue queue_;
  ros::NodeHandle capture_nh_;
  std::unique_ptr<DatasetRecorder> recorder_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
  bool attempted_ = false;
};

}  // namespace rescue_control
