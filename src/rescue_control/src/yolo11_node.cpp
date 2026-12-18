// 双路相机 YOLO11 RKNN 检测节点。
// 每路相机一个独立的 rknn_app_context 与独立订阅回调线程；
// 订阅 <cameraN>/image_raw，逐帧发布 Detection2DArray 到 <cameraN>/detections。
// 不依赖 cv_bridge：直接读 sensor_msgs::Image 的 data。
// 可选（~cameraN/publish_debug_image，逐路独立）发布画了框的图像 <cameraN>/debug_image。

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Image.h>

#include <image_transport/image_transport.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <rescue_control/Detection2D.h>
#include <rescue_control/Detection2DArray.h>

#include "yolo11.h"

namespace rescue_control {

struct CameraConfig {
  std::string name;
  std::string image_topic;
  std::string detection_topic;
  std::string debug_topic;
  bool enabled;
};

class CameraDetector {
 public:
  CameraDetector(const ros::NodeHandle& nh, const CameraConfig& config,
                 const std::string& model_path, float conf_threshold,
                 float nms_threshold, bool publish_debug_image)
      : nh_(nh),
        config_(config),
        model_path_(model_path),
        conf_threshold_(conf_threshold),
        nms_threshold_(nms_threshold),
        publish_debug_image_(publish_debug_image) {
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
    if (publish_debug_image_) {
      // 走 image_transport 是为了能用 /compressed 远程看图；代价是每帧也会推给
      // compressedDepth 插件，有人按传输方式订阅时会刷 "Compression requires ..."，
      // 那是该插件对非深度图的固有告警，忽略即可。
      it_.reset(new image_transport::ImageTransport(nh_));
      debug_pub_ = it_->advertise(config_.debug_topic, 1);
    }
    ROS_INFO("[%s] %s -> %s (model %dx%d)%s", config_.name.c_str(),
             config_.image_topic.c_str(), config_.detection_topic.c_str(),
             ctx_.model_width, ctx_.model_height,
             publish_debug_image_ ? ", debug image on" : "");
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

    if (debug_pub_) {
      publishDebugImage(msg, src.virt_addr, out);
    }
  }

 private:
  static uint16_t clampCoord(int value, uint32_t limit) {
    const int upper = static_cast<int>(limit > 0 ? limit - 1 : 0);
    return static_cast<uint16_t>(std::max(0, std::min(value, upper)));
  }

  // rgb 指向紧排的 RGB（原消息本身，或 bgr8/带 padding 时重排出来的缓冲）。
  // cv::Scalar 直接写进通道 0/1/2，这里通道就是 R/G/B。
  void publishDebugImage(const sensor_msgs::ImageConstPtr& msg,
                         const unsigned char* rgb,
                         const Detection2DArray& detections) {
    static const cv::Scalar kPalette[] = {
        cv::Scalar(0, 200, 0),    // 0 material
        cv::Scalar(230, 40, 40),  // 1 danger
        cv::Scalar(240, 200, 0),  // 2 core
        cv::Scalar(0, 170, 240),  // 3 casualty
    };
    constexpr int kPaletteSize = sizeof(kPalette) / sizeof(kPalette[0]);

    cv::Mat canvas(static_cast<int>(msg->height), static_cast<int>(msg->width),
                   CV_8UC3);
    const size_t row_bytes = static_cast<size_t>(msg->width) * 3;
    for (uint32_t y = 0; y < msg->height; ++y) {
      std::memcpy(canvas.ptr(static_cast<int>(y)), rgb + y * row_bytes, row_bytes);
    }

    // 线宽与字号随图像宽度缩放，否则高分辨率原图上框线太细看不清
    const int thickness = std::max(2, static_cast<int>(msg->width) / 800);
    const double font_scale =
        std::max(0.5, std::min(2.0, static_cast<double>(msg->width) / 1500.0));
    const int text_thickness = std::max(1, thickness - 1);
    const int pad = std::max(4, thickness * 2);

    for (const Detection2D& det : detections.detections) {
      const cv::Scalar color = kPalette[det.class_id % kPaletteSize];
      const cv::Point p1(det.x1, det.y1);
      const cv::Point p2(det.x2, det.y2);
      cv::rectangle(canvas, p1, p2, color, thickness);
      char label[64];
      std::snprintf(label, sizeof(label), "%s %.2f", det.class_name.c_str(),
                    det.score);
      int baseline = 0;
      const cv::Size text = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX,
                                            font_scale, text_thickness, &baseline);
      const int top = std::max(p1.y - text.height - pad, 0);
      cv::rectangle(canvas, cv::Point(p1.x, top),
                    cv::Point(p1.x + text.width + pad, top + text.height + pad),
                    color, cv::FILLED);
      cv::putText(canvas, label, cv::Point(p1.x + pad / 2, top + text.height + pad / 2),
                  cv::FONT_HERSHEY_SIMPLEX, font_scale, cv::Scalar(255, 255, 255),
                  text_thickness);
    }

    sensor_msgs::Image out;
    out.header = msg->header;
    out.height = msg->height;
    out.width = msg->width;
    out.encoding = "rgb8";
    out.is_bigendian = 0;
    out.step = static_cast<uint32_t>(row_bytes);
    out.data.assign(canvas.data, canvas.data + canvas.total() * canvas.elemSize());
    debug_pub_.publish(out);
  }

  void release() {
    sub_.shutdown();
    if (debug_pub_) {
      debug_pub_.shutdown();
    }
    if (ctx_.rknn_ctx != 0) {
      release_yolo11_model(&ctx_);
    }
  }

  ros::NodeHandle nh_;
  CameraConfig config_;
  std::string model_path_;
  float conf_threshold_;
  float nms_threshold_;
  bool publish_debug_image_;
  rknn_app_context_t ctx_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
  std::unique_ptr<image_transport::ImageTransport> it_;
  image_transport::Publisher debug_pub_;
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
    pnh.param(prefix + "/enabled", config.enabled, i == 1);
    if (!config.enabled) {
      ROS_INFO("%s disabled by parameter", prefix.c_str());
      continue;
    }
    pnh.param(prefix + "/name", config.name, prefix);
    pnh.param(prefix + "/image_topic", config.image_topic,
              "/" + config.name + "/image_raw");
    pnh.param(prefix + "/detection_topic", config.detection_topic,
              "/" + config.name + "/detections");
    pnh.param(prefix + "/debug_topic", config.debug_topic,
              "/" + config.name + "/debug_image");
    bool publish_debug_image = false;
    pnh.param(prefix + "/publish_debug_image", publish_debug_image, false);

    std::unique_ptr<rescue_control::CameraDetector> detector(
        new rescue_control::CameraDetector(nh, config, model_path,
                                           conf_threshold, nms_threshold,
                                           publish_debug_image));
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
