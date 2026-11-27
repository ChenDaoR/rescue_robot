// 双路相机 YOLO11 RKNN 检测节点。
// 每路相机一个独立的 rknn_app_context 与独立订阅回调线程；
// 订阅 <cameraN>/image_raw，逐帧发布 Detection2DArray 到 <cameraN>/detections。
// 不依赖 cv_bridge / OpenCV：直接读 sensor_msgs::Image 的 data。

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Image.h>

#include <rescue_control/Detection2D.h>
#include <rescue_control/Detection2DArray.h>

#include "yolo11.h"

namespace rescue_control {

struct CameraConfig {
  std::string name;
  std::string image_topic;
  std::string detection_topic;
  bool enabled;
};

class CameraDetector {
 public:
  CameraDetector(const ros::NodeHandle& nh, const CameraConfig& config,
                 const std::string& model_path, float conf_threshold,
                 float nms_threshold)
      : nh_(nh),
        config_(config),
        model_path_(model_path),
        conf_threshold_(conf_threshold),
        nms_threshold_(nms_threshold) {
    std::memset(&ctx_, 0, sizeof(ctx_));
  }

  ~CameraDetector() { release(); }

  bool start() {
    if (init_yolo11_model(model_path_.c_str(), &ctx_) != 0) {
      ROS_ERROR("[%s] failed to load model %s", config_.name.c_str(),
                model_path_.c_str());
      return false;
    }

    // 队列长度 1：处理不过来就丢帧，避免延迟累积。
    sub_ = nh_.subscribe(config_.image_topic, 1, &CameraDetector::onImage, this);
    pub_ = nh_.advertise<Detection2DArray>(config_.detection_topic, 1);
    ROS_INFO("[%s] %s -> %s (model %dx%d)", config_.name.c_str(),
             config_.image_topic.c_str(), config_.detection_topic.c_str(),
             ctx_.model_width, ctx_.model_height);
    return true;
  }

  void onImage(const sensor_msgs::ImageConstPtr& msg) {
    image_buffer_t src;
    std::memset(&src, 0, sizeof(src));
    std::vector<uint8_t> rgb_buffer;

    // 推理侧按紧密排列的 RGB 处理；step 不是 width*3 时先重排到紧凑缓冲。
    if (msg->encoding == "rgb8" && msg->step == msg->width * 3) {
      src.virt_addr = const_cast<unsigned char*>(msg->data.data());
    } else if (msg->encoding == "rgb8" || msg->encoding == "bgr8") {
      const bool swap_rb = (msg->encoding == "bgr8");
      rgb_buffer.resize(static_cast<size_t>(msg->width) * msg->height * 3);
      for (uint32_t y = 0; y < msg->height; ++y) {
        const uint8_t* src_row = msg->data.data() + y * msg->step;
        uint8_t* dst_row = rgb_buffer.data() + y * msg->width * 3;
        for (uint32_t x = 0; x < msg->width; ++x) {
          dst_row[3 * x + 0] = src_row[3 * x + (swap_rb ? 2 : 0)];
          dst_row[3 * x + 1] = src_row[3 * x + 1];
          dst_row[3 * x + 2] = src_row[3 * x + (swap_rb ? 0 : 2)];
        }
      }
      src.virt_addr = rgb_buffer.data();
    } else {
      ROS_WARN_THROTTLE(5.0, "[%s] unsupported encoding '%s' (need rgb8/bgr8)",
                        config_.name.c_str(), msg->encoding.c_str());
      return;
    }

    src.width = static_cast<int>(msg->width);
    src.height = static_cast<int>(msg->height);
    src.format = IMAGE_FORMAT_RGB888;
    src.size = src.width * src.height * 3;

    object_detect_result_list results;
    if (inference_yolo11_model(&ctx_, &src, &results, conf_threshold_,
                               nms_threshold_) != 0) {
      ROS_ERROR_THROTTLE(1.0, "[%s] inference failed", config_.name.c_str());
      return;
    }

    Detection2DArray out;
    out.header = msg->header;
    out.image_width = msg->width;
    out.image_height = msg->height;
    out.detections.reserve(static_cast<size_t>(results.count));
    for (int i = 0; i < results.count; ++i) {
      const object_detect_result& r = results.results[i];
      Detection2D det;
      det.header = msg->header;
      det.class_id = static_cast<uint8_t>(r.cls_id);
      det.class_name = coco_cls_to_name(r.cls_id);
      det.score = r.prop;
      det.x1 = clampCoord(r.box.left, msg->width);
      det.y1 = clampCoord(r.box.top, msg->height);
      det.x2 = clampCoord(r.box.right, msg->width);
      det.y2 = clampCoord(r.box.bottom, msg->height);
      out.detections.push_back(det);
    }
    pub_.publish(out);
  }

 private:
  static uint16_t clampCoord(int value, uint32_t limit) {
    const int upper = static_cast<int>(limit > 0 ? limit - 1 : 0);
    return static_cast<uint16_t>(std::max(0, std::min(value, upper)));
  }

  void release() {
    sub_.shutdown();
    if (ctx_.rknn_ctx != 0) {
      release_yolo11_model(&ctx_);
    }
  }

  ros::NodeHandle nh_;
  CameraConfig config_;
  std::string model_path_;
  float conf_threshold_;
  float nms_threshold_;
  rknn_app_context_t ctx_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
};

}  // namespace rescue_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "yolo11_detector");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string model_path;
  if (!pnh.getParam("model_path", model_path) || model_path.empty()) {
    ROS_FATAL("~model_path is required (path to .rknn model)");
    return 1;
  }
  std::string label_path;
  pnh.param("label_path", label_path, std::string(""));
  float conf_threshold = 0.5f;
  float nms_threshold = 0.45f;
  pnh.param("conf_threshold", conf_threshold, conf_threshold);
  pnh.param("nms_threshold", nms_threshold, nms_threshold);

  if (init_post_process(label_path.empty() ? nullptr : label_path.c_str()) != 0) {
    ROS_FATAL("failed to load labels: %s", label_path.c_str());
    return 1;
  }

  std::vector<std::unique_ptr<rescue_control::CameraDetector>> detectors;
  for (int i = 1; i <= 2; ++i) {
    const std::string prefix = "camera" + std::to_string(i);
    rescue_control::CameraConfig config;
    pnh.param(prefix + "/enabled", config.enabled, true);
    if (!config.enabled) {
      ROS_INFO("%s disabled by parameter", prefix.c_str());
      continue;
    }
    pnh.param(prefix + "/name", config.name, prefix);
    pnh.param(prefix + "/image_topic", config.image_topic,
              "/" + config.name + "/image_raw");
    pnh.param(prefix + "/detection_topic", config.detection_topic,
              "/" + config.name + "/detections");

    std::unique_ptr<rescue_control::CameraDetector> detector(
        new rescue_control::CameraDetector(nh, config, model_path,
                                           conf_threshold, nms_threshold));
    if (!detector->start()) {
      ROS_ERROR("%s failed to start; continuing without it", prefix.c_str());
      continue;
    }
    detectors.push_back(std::move(detector));
  }

  if (detectors.empty()) {
    ROS_FATAL("no detector started; exiting");
    deinit_post_process();
    return 1;
  }

  ROS_INFO("yolo11_detector ready: %zu camera(s), conf=%.2f nms=%.2f",
           detectors.size(), conf_threshold, nms_threshold);

  ros::AsyncSpinner spinner(static_cast<uint32_t>(detectors.size()));
  spinner.start();
  ros::waitForShutdown();

  detectors.clear();
  deinit_post_process();
  return 0;
}
