// 独立采图入口，与行为树共用图像保存逻辑。
#include <rescue_control/dataset_recorder.h>
#include <ros/ros.h>
#include <std_srvs/Trigger.h>
#include <exception>

int main(int argc, char** argv) {
  ros::init(argc, argv, "yolo_dataset_capture");
  try {
    const ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    bool continuous_enabled = true;
    private_nh.param("continuous_enabled", continuous_enabled, true);
    rescue_control::DatasetRecorder capture(
        nh, rescue_control::loadDatasetCaptureOptions(private_nh), continuous_enabled);
    const auto trigger = private_nh.advertiseService<std_srvs::Trigger::Request,
                                                    std_srvs::Trigger::Response>(
        "capture_once", [&capture](std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
          response.success = capture.captureOnce(response.message);
          if (response.success) {
            ROS_INFO("Single image saved: %s", response.message.c_str());
          } else {
            ROS_WARN("Single image capture failed: %s", response.message.c_str());
          }
          return true;
        });
    ROS_INFO("Single image trigger service: %s", trigger.getService().c_str());
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("Dataset capture failed: %s", error.what());
    return 1;
  }
  return 0;
}
