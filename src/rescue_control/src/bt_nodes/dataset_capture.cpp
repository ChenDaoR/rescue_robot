#include <rescue_control/bt_nodes/dataset_capture.h>

namespace rescue_control {

DatasetCapture::DatasetCapture(const std::string& name, const BT::NodeConfig& config,
                               const ros::NodeHandle& private_nh)
    : BT::DecoratorNode(name, config), config_nh_(private_nh, "dataset_capture") {
  capture_nh_.setCallbackQueue(&queue_);
}

DatasetCapture::~DatasetCapture() {
  stopCapture();
}

BT::PortsList DatasetCapture::providedPorts() {
  return {BT::InputPort<bool>("enabled", false, "enable low-frequency image capture")};
}

BT::NodeStatus DatasetCapture::tick() {
  bool enabled = false;
  if (!getInput("enabled", enabled)) {
    ROS_ERROR_THROTTLE(5.0, "[DatasetCapture:%s] invalid enabled input; capture disabled", name().c_str());
  }
  if (!enabled) {
    stopCapture();
  } else if (!attempted_) {
    attempted_ = true;
    try {
      recorder_.reset(new DatasetRecorder(capture_nh_, loadDatasetCaptureOptions(config_nh_)));
      spinner_.reset(new ros::AsyncSpinner(1, &queue_));
      spinner_->start();
      ROS_INFO("[DatasetCapture:%s] capture enabled", name().c_str());
    } catch (const std::exception& error) {
      stopCapture();
      attempted_ = true;
      ROS_ERROR("[DatasetCapture:%s] capture unavailable: %s", name().c_str(), error.what());
    }
  }

  setStatus(BT::NodeStatus::RUNNING);
  const auto result = child_node_->executeTick();
  if (result != BT::NodeStatus::RUNNING) {
    stopCapture();
    resetChild();
  }
  return result;
}

void DatasetCapture::stopCapture() {
  if (spinner_) {
    spinner_->stop();
    spinner_.reset();
  }
  if (recorder_) {
    recorder_.reset();
    ROS_INFO("[DatasetCapture:%s] capture stopped", name().c_str());
  }
  queue_.clear();
  attempted_ = false;
}

void DatasetCapture::halt() {
  BT::DecoratorNode::halt();
  stopCapture();
}

}  // namespace rescue_control
