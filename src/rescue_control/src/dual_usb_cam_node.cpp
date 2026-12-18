// 双 USB 相机节点：一个进程管理两路相机。
// 每路相机使用独立的 usb_cam::UsbCam 实例与独立采集线程，
// 采集循环、camera_info 与发布互不阻塞；不自行封装 V4L2/OpenCV VideoCapture。
// 发布（image_transport CameraPublisher）：
//   /<camera_name>/image_raw      sensor_msgs/Image
//   /<camera_name>/camera_info    sensor_msgs/CameraInfo

#include <atomic>
#include <cerrno>
#include <cstring>
#include <memory>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include <camera_info_manager/camera_info_manager.h>
#include <image_transport/image_transport.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <usb_cam/usb_cam.h>

namespace rescue_control {

struct CameraConfig {
  std::string name;
  std::string device;
  std::string io_method;
  std::string pixel_format;
  std::string color_format;
  int width;
  int height;
  int framerate;
  std::string frame_id;
  std::string camera_info_url;
  std::string topic;
  int focus_auto;
  int exposure_auto;
};

class CameraWorker {
 public:
  CameraWorker(const ros::NodeHandle& nh, const CameraConfig& config)
      : config_(config),
        camera_nh_(nh, config.name),
        camera_info_(camera_nh_, config.name, config.camera_info_url),
        image_transport_(camera_nh_),
        running_(false) {
    // 每路相机独立子命名空间：话题 /<name>/image_raw，
    // 服务 /<name>/set_camera_info，避免两个 CameraInfoManager 抢同一服务名。
    publisher_ = image_transport_.advertiseCamera(config.topic, 2);
  }

  ~CameraWorker() { stop(); }

  bool start() {
    struct stat info;
    if (::stat(config_.device.c_str(), &info) != 0) {
      ROS_ERROR("[%s] device %s does not exist (errno=%d: %s). "
                "Check 'ls /dev/video*'; on WSL2 attach the USB camera "
                "with usbipd before launching.",
                config_.name.c_str(), config_.device.c_str(), errno,
                std::strerror(errno));
      return false;
    }
    if (!S_ISCHR(info.st_mode)) {
      ROS_ERROR("[%s] %s is not a character device; expected /dev/videoX",
                config_.name.c_str(), config_.device.c_str());
      return false;
    }
    if (::access(config_.device.c_str(), R_OK | W_OK) != 0) {
      ROS_ERROR("[%s] no read/write permission on %s (errno=%d: %s); "
                "add the current user to the 'video' group",
                config_.name.c_str(), config_.device.c_str(), errno,
                std::strerror(errno));
      return false;
    }

    const usb_cam::UsbCam::io_method io =
        usb_cam::UsbCam::io_method_from_string(config_.io_method);
    if (io == usb_cam::UsbCam::IO_METHOD_UNKNOWN) {
      ROS_ERROR("[%s] invalid io_method '%s' (read/mmap/userptr)",
                config_.name.c_str(), config_.io_method.c_str());
      return false;
    }

    const usb_cam::UsbCam::pixel_format format =
        usb_cam::UsbCam::pixel_format_from_string(config_.pixel_format);
    if (format == usb_cam::UsbCam::PIXEL_FORMAT_UNKNOWN) {
      ROS_ERROR("[%s] invalid pixel_format '%s' (yuyv/uyvy/mjpeg/rgb24/grey)",
                config_.name.c_str(), config_.pixel_format.c_str());
      return false;
    }

    const usb_cam::UsbCam::color_format color =
        usb_cam::UsbCam::color_format_from_string(config_.color_format);
    if (color == usb_cam::UsbCam::COLOR_FORMAT_UNKNOWN) {
      ROS_ERROR("[%s] invalid color_format '%s' (yuv420p/yuv422p)",
                config_.name.c_str(), config_.color_format.c_str());
      return false;
    }

    ROS_INFO("[%s] opening %s: %dx%d @ %d fps, pixel_format=%s, io_method=%s",
             config_.name.c_str(), config_.device.c_str(), config_.width,
             config_.height, config_.framerate, config_.pixel_format.c_str(),
             config_.io_method.c_str());

    // usb_cam 内部完成 V4L2 打开、格式协商与流启动；失败路径由 usb_cam 处理。
    // 延迟构造：设备检查通过后才创建 UsbCam，避免未启动实例在析构时
    // 调用 shutdown() 二次 close 并直接 exit()。
    camera_.reset(new usb_cam::UsbCam());
    camera_->start(config_.device, io, format, color, config_.width,
                   config_.height, config_.framerate);

    // 负值表示保持驱动默认，不主动修改。
    if (config_.focus_auto >= 0) {
      camera_->set_auto_focus(config_.focus_auto);
    }
    if (config_.exposure_auto >= 0) {
      camera_->set_v4l_parameter("exposure_auto", config_.exposure_auto);
    }

    running_ = true;
    thread_ = std::thread(&CameraWorker::captureLoop, this);
    return true;
  }

  void stop() {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
    // 只依靠 unique_ptr 析构执行一次 shutdown()；不显式调用，
    // 否则析构时二次 shutdown 会 close(-1) 并触发 usb_cam 的 exit()。
    camera_.reset();
  }

 private:
  void captureLoop() {
    sensor_msgs::Image image;
    image.header.frame_id = config_.frame_id;

    while (ros::ok() && running_.load()) {
      // grab_image 阻塞到本帧就绪；每路相机各自一个线程，互不阻塞。
      camera_->grab_image(&image);
      if (!ros::ok() || !running_.load()) {
        break;
      }

      image.header.stamp = ros::Time::now();
      image.header.frame_id = config_.frame_id;

      sensor_msgs::CameraInfo info = camera_info_.getCameraInfo();
      info.header = image.header;
      info.width = image.width;
      info.height = image.height;
      publisher_.publish(image, info);
    }
  }

  CameraConfig config_;
  ros::NodeHandle camera_nh_;
  camera_info_manager::CameraInfoManager camera_info_;
  image_transport::ImageTransport image_transport_;
  image_transport::CameraPublisher publisher_;
  std::unique_ptr<usb_cam::UsbCam> camera_;
  std::thread thread_;
  std::atomic<bool> running_;
};

class DualUsbCamNode {
 public:
  DualUsbCamNode() : nh_() {}

  ~DualUsbCamNode() { shutdown(); }

  bool init() {
    const char* labels[2] = {"camera1", "camera2"};
    CameraConfig configs[2];
    bool configured[2] = {};
    ros::NodeHandle pnh("~");
    std::size_t enabled_count = 0;
    for (int i = 0; i < 2; ++i) {
      bool enabled;
      pnh.param(std::string(labels[i]) + "/enabled", enabled, i == 0);
      if (!enabled) {
        continue;
      }
      ++enabled_count;
      configured[i] = loadCameraConfig(labels[i], &configs[i]);
    }

    if (!configured[0] && !configured[1]) {
      ROS_FATAL("no enabled camera has a valid configuration; exiting");
      return false;
    }
    if (configured[0] && configured[1]) {
      if (configs[0].name == configs[1].name) {
        ROS_ERROR("camera1 and camera2 must have different names (both '%s')",
                  configs[0].name.c_str());
        return false;
      }
      if (configs[0].device == configs[1].device) {
        ROS_ERROR("camera1 and camera2 must use different devices (both %s)",
                  configs[0].device.c_str());
        return false;
      }
    }

    // 单路相机失败不退出：记录错误后继续运行可用的一路。
    for (int i = 0; i < 2; ++i) {
      if (!configured[i]) {
        continue;
      }
      std::unique_ptr<CameraWorker> worker(new CameraWorker(nh_, configs[i]));
      if (!worker->start()) {
        ROS_ERROR("%s (%s) failed to start; continuing without it",
                  labels[i], configs[i].device.c_str());
        continue;
      }
      cameras_.push_back(std::move(worker));
    }

    if (cameras_.empty()) {
      ROS_FATAL("no enabled camera could be started; exiting");
      return false;
    }
    if (cameras_.size() < enabled_count) {
      ROS_WARN("%zu of %zu enabled cameras started", cameras_.size(), enabled_count);
    } else {
      ROS_INFO("%zu camera(s) started", cameras_.size());
    }
    return true;
  }

  void shutdown() {
    for (auto& camera : cameras_) {
      camera->stop();
    }
    cameras_.clear();
  }

 private:
  bool loadCameraConfig(const std::string& prefix, CameraConfig* config) {
    ros::NodeHandle pnh("~");
    pnh.param(prefix + "/name", config->name, prefix);
    pnh.param(prefix + "/device", config->device, std::string());
    pnh.param(prefix + "/io_method", config->io_method, std::string("mmap"));
    pnh.param(prefix + "/pixel_format", config->pixel_format,
              std::string("yuyv"));
    pnh.param(prefix + "/color_format", config->color_format,
              std::string("yuv422p"));
    pnh.param(prefix + "/width", config->width, 640);
    pnh.param(prefix + "/height", config->height, 480);
    pnh.param(prefix + "/framerate", config->framerate, 30);
    pnh.param(prefix + "/frame_id", config->frame_id, config->name);
    pnh.param(prefix + "/camera_info_url", config->camera_info_url,
              std::string());
    pnh.param(prefix + "/topic", config->topic, std::string("image_raw"));
    pnh.param(prefix + "/focus_auto", config->focus_auto, -1);
    pnh.param(prefix + "/exposure_auto", config->exposure_auto, -1);

    if (config->device.empty()) {
      ROS_ERROR("~%s/device is required (e.g. /dev/video0)",
                prefix.c_str());
      return false;
    }
    if (config->name.empty() ||
        config->name.find('/') != std::string::npos) {
      ROS_ERROR("~%s/name must be a non-empty string without '/'",
                prefix.c_str());
      return false;
    }
    if (config->topic.empty()) {
      ROS_ERROR("~%s/topic must not be empty", prefix.c_str());
      return false;
    }
    if (config->width <= 0 || config->height <= 0 || config->framerate <= 0) {
      ROS_ERROR("~%s: width/height/framerate must be positive", prefix.c_str());
      return false;
    }
    if (config->frame_id.empty()) {
      config->frame_id = config->name;
    }
    return true;
  }

  ros::NodeHandle nh_;
  std::vector<std::unique_ptr<CameraWorker>> cameras_;
};

}  // namespace rescue_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "dual_usb_cam");
  rescue_control::DualUsbCamNode node;
  if (!node.init()) {
    node.shutdown();
    return 1;
  }
  ros::spin();
  node.shutdown();
  return 0;
}
