#pragma once

#include <memory>
#include <string>
#include <ros/ros.h>

namespace rescue_control {

struct DatasetCaptureOptions {
  std::string image_topic;
  std::string output_dir;
  std::string image_format;
  double capture_hz = 1.0;
  double max_frame_age_sec = 1.0;
  int jpeg_quality = 95;
  int png_compression = 3;
};

DatasetCaptureOptions loadDatasetCaptureOptions(const ros::NodeHandle& nh);

// 订阅与采样共用调用方指定的单线程回调队列。析构前须停止该队列的执行。
class DatasetRecorder {
 public:
  DatasetRecorder(const ros::NodeHandle& nh, const DatasetCaptureOptions& options,
                  bool continuous_enabled = true);
  ~DatasetRecorder();
  // 须在订阅者所用的同一个单线程回调队列中调用。成功时返回完整文件路径。
  bool captureOnce(std::string& message);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rescue_control
