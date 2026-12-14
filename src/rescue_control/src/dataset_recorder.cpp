// 从已有 ROS 相机话题低频采样，保存未裁剪、未叠加标记的图像。
#include <rescue_control/dataset_recorder.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

namespace rescue_control {

namespace fs = boost::filesystem;
namespace enc = sensor_msgs::image_encodings;

fs::path createImageDirectory(std::string output_dir) {
  if (output_dir.compare(0, 2, "~/") == 0) {
    const char* home = std::getenv("HOME");
    if (home == nullptr || *home == '\0') {
      throw std::runtime_error("HOME is required to expand ~output_dir");
    }
    output_dir.replace(0, 1, home);
  }
  const fs::path root(output_dir);
  if (!root.is_absolute()) {
    throw std::invalid_argument("~output_dir must be an absolute path or start with ~/");
  }
  fs::create_directories(root);
  const std::string stamp = std::to_string(ros::WallTime::now().toNSec());
  const fs::path session = root / fs::unique_path("capture_" + stamp + "_%%%%%%%%");
  if (!fs::create_directory(session)) {
    throw std::runtime_error("Could not create a unique capture directory");
  }
  const fs::path images = session / "images";
  fs::create_directory(images);
  return images;
}

class DatasetRecorder::Impl {
 public:
  Impl(const ros::NodeHandle& nh, const DatasetCaptureOptions& options,
       bool continuous_enabled) : nh_(nh) {
    const auto& topic = options.image_topic;
    const auto& output_dir = options.output_dir;
    const auto& format = options.image_format;
    const double capture_hz = options.capture_hz;
    const double max_frame_age_sec = options.max_frame_age_sec;
    const int jpeg_quality = options.jpeg_quality;
    const int png_compression = options.png_compression;

    if (topic.empty() || !std::isfinite(capture_hz) || capture_hz <= 0.0 ||
        !std::isfinite(max_frame_age_sec) || max_frame_age_sec <= 0.0) {
      throw std::invalid_argument("Set a nonempty ~image_topic and positive ~capture_hz and ~max_frame_age_sec");
    }
    const double period_sec = 1.0 / capture_hz;
    const double max_duration_sec = std::numeric_limits<std::int32_t>::max();
    if (period_sec < 1e-9 || period_sec > max_duration_sec ||
        max_frame_age_sec < 1e-9 || max_frame_age_sec > max_duration_sec) {
      throw std::invalid_argument("Capture period and maximum frame age are outside the ROS duration range");
    }
    const ros::WallDuration period(period_sec);
    max_frame_age_ = ros::WallDuration(max_frame_age_sec);
    if ((format != "jpg" && format != "png") || jpeg_quality < 0 ||
        jpeg_quality > 100 || png_compression < 0 || png_compression > 9) {
      throw std::invalid_argument("Use jpg or png, JPEG quality 0–100 and PNG compression 0–9");
    }
    extension_ = "." + format;
    encode_params_ = format == "jpg"
        ? std::vector<int>{cv::IMWRITE_JPEG_QUALITY, jpeg_quality}
        : std::vector<int>{cv::IMWRITE_PNG_COMPRESSION, png_compression};

    images_dir_ = createImageDirectory(output_dir);
    image_sub_ = nh_.subscribe(topic, 1, &Impl::onImage, this);
    if (continuous_enabled) {
      capture_timer_ = nh_.createSteadyTimer(period, &Impl::capture, this);
    }
    ROS_INFO("Image capture: topic=%s continuous=%s rate=%.3g Hz directory=%s",
             image_sub_.getTopic().c_str(), continuous_enabled ? "true" : "false",
             capture_hz, images_dir_.c_str());
  }

  ~Impl() {
    ROS_INFO("Saved %zu images to %s", images_saved_, images_dir_.c_str());
  }

  bool captureOnce(std::string& message) {
    const auto msg = latest_;
    pending_ = false;
    if (!msg || ros::SteadyTime::now() - received_at_ > max_frame_age_) {
      message = "No fresh image available on " + image_sub_.getTopic();
      return false;
    }

    const bool mono = msg->encoding == enc::MONO8;
    const bool rgb = msg->encoding == enc::RGB8;
    if (!mono && !rgb && msg->encoding != enc::BGR8) {
      message = "Unsupported image encoding: " + msg->encoding;
      return false;
    }
    const auto max_dim = static_cast<unsigned int>(std::numeric_limits<int>::max());
    const unsigned int channels = mono ? 1 : 3;
    if (msg->width == 0 || msg->height == 0 || msg->width > max_dim ||
        msg->height > max_dim || msg->step / channels < msg->width ||
        msg->data.size() / msg->step < msg->height) {
      message = "Invalid image dimensions, row stride or data size";
      return false;
    }

    const fs::path temporary = images_dir_ / (".capture" + extension_);
    try {
      // OpenCV 按实际行步长读取，RGB 图像转为编码器使用的 BGR 通道顺序。
      const cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         mono ? CV_8UC1 : CV_8UC3,
                         const_cast<unsigned char*>(msg->data.data()), msg->step);
      cv::Mat image;
      if (rgb) {
        cv::cvtColor(view, image, cv::COLOR_RGB2BGR);
      } else {
        image = view;
      }
      const auto stamp = msg->header.stamp.isZero() ? ros::WallTime::now().toNSec()
                                                    : msg->header.stamp.toNSec();
      const fs::path destination = images_dir_ /
          (std::to_string(stamp) + "_" + std::to_string(images_saved_ + 1) + extension_);
      // 同目录写入后再改名，避免最终文件名指向尚未写完的图片。
      if (!cv::imwrite(temporary.string(), image, encode_params_)) {
        throw std::runtime_error("Image encoder could not write the file");
      }
      fs::rename(temporary, destination);
      ++images_saved_;
      ROS_INFO_THROTTLE(5.0, "Saved %zu images. Latest: %s", images_saved_, destination.c_str());
      message = destination.string();
      return true;
    } catch (const std::exception& error) {
      boost::system::error_code cleanup_error;
      fs::remove(temporary, cleanup_error);
      message = "Could not save an image in " + images_dir_.string() + ": " + error.what();
      return false;
    }
  }

 private:
  void onImage(const sensor_msgs::ImageConstPtr& msg) {
    latest_ = msg;
    received_at_ = ros::SteadyTime::now();
    pending_ = true;
  }

  void capture(const ros::SteadyTimerEvent&) {
    // 连拍仅处理新到的一帧，手动触发可保存仍在帧龄限制内的最近图像。
    if (!pending_) {
      ROS_WARN_THROTTLE(5.0, "Waiting for a new image on %s", image_sub_.getTopic().c_str());
      return;
    }
    std::string message;
    if (!captureOnce(message)) {
      ROS_WARN_THROTTLE(5.0, "%s", message.c_str());
    }
  }

  ros::NodeHandle nh_;
  ros::Subscriber image_sub_;
  ros::SteadyTimer capture_timer_;
  sensor_msgs::ImageConstPtr latest_;
  bool pending_ = false;
  ros::SteadyTime received_at_;
  ros::WallDuration max_frame_age_;
  fs::path images_dir_;
  std::string extension_;
  std::vector<int> encode_params_;
  std::size_t images_saved_ = 0;
};

DatasetCaptureOptions loadDatasetCaptureOptions(const ros::NodeHandle& nh) {
  DatasetCaptureOptions options;
  nh.param<std::string>("image_topic", options.image_topic, "/camera1/image_raw");
  nh.param<std::string>("output_dir", options.output_dir, "~/.ros/yolo_dataset");
  nh.param<std::string>("image_format", options.image_format, "jpg");
  nh.param("capture_hz", options.capture_hz, 1.0);
  nh.param("max_frame_age_sec", options.max_frame_age_sec, 1.0);
  nh.param("jpeg_quality", options.jpeg_quality, 95);
  nh.param("png_compression", options.png_compression, 3);
  return options;
}

DatasetRecorder::DatasetRecorder(const ros::NodeHandle& nh,
                                 const DatasetCaptureOptions& options,
                                 bool continuous_enabled)
    : impl_(new Impl(nh, options, continuous_enabled)) {}

bool DatasetRecorder::captureOnce(std::string& message) {
  return impl_->captureOnce(message);
}

DatasetRecorder::~DatasetRecorder() = default;

}  // namespace rescue_control
