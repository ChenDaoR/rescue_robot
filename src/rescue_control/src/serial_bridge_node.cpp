// 上下位机串口桥：把决策话题按协议转发给下位机，并把回帧解析成 ROS 话题。
//
// 协议见 doc/commu/上位机协议_v2.md：
//   - 下行：cmd_vel / cmd_move / cmd_vel_time / cmd_pose / cmd_servo / estop
//   - 上行：ack / move_done / state / event / field_status / uptime / online
//
// 坐标约定：+x 向前、+y 向左，与 /block_perception/odom_aligned 一致；下位机已同步，
// 节点不做轴交换，只换算单位（Twist 用 m/s、rad/s，协议要 cm/s、mrad/s）。
#include <rescue_control/servo_limits.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <ros/ros.h>

#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <std_msgs/UInt32.h>

#include <rescue_control/CmdAck.h>
#include <rescue_control/FieldStatus.h>
#include <rescue_control/MoveCommand.h>
#include <rescue_control/MoveDone.h>
#include <rescue_control/PoseCommand.h>
#include <rescue_control/ServoCommand.h>
#include <rescue_control/TimedVelCommand.h>
#include <rescue_control/VehicleEvent.h>
#include <rescue_control/VehicleState.h>

#include "rescue_control/host_protocol.h"

namespace {

namespace host_proto = rescue_control::host_proto;

constexpr double kMaxLinearCmS = 200.0;
constexpr double kMaxAngularMradS = 3000.0;
constexpr double kMaxPoseLinearCmS = 130.0;
constexpr double kMaxPoseAngularMradS = 13000.0;
constexpr double kMaxMoveCm = 3000.0;
constexpr double kMinServoDeg = 0.0;
constexpr double kMaxServoDeg = 270.0;

int16_t clampI16(double v, double limit) {
  return static_cast<int16_t>(std::lround(std::max(-limit, std::min(limit, v))));
}

struct CarVel {
  int16_t vx_cm_s = 0;
  int16_t vy_cm_s = 0;
  int16_t wz_mrad_s = 0;
};

CarVel toCarVel(const geometry_msgs::Twist& twist) {
  CarVel v;
  v.vx_cm_s = clampI16(twist.linear.x * 100.0, kMaxLinearCmS);
  v.vy_cm_s = clampI16(twist.linear.y * 100.0, kMaxLinearCmS);
  v.wz_mrad_s = clampI16(twist.angular.z * 1000.0, kMaxAngularMradS);
  return v;
}

std::vector<uint8_t> velPayload(const CarVel& v) {
  std::vector<uint8_t> p;
  p.reserve(6);
  host_proto::putI16(p, v.vx_cm_s);
  host_proto::putI16(p, v.vy_cm_s);
  host_proto::putI16(p, v.wz_mrad_s);
  return p;
}

// 场地系 = /block_perception/odom_aligned（+x 前、+y 左、逆时针为正），只换单位
std::vector<uint8_t> posePayload(const rescue_control::PoseCommand& msg) {
  std::vector<uint8_t> p;
  p.reserve(8);
  host_proto::putI16(p, clampI16(msg.vx_w * 100.0, kMaxPoseLinearCmS));
  host_proto::putI16(p, clampI16(msg.vy_w * 100.0, kMaxPoseLinearCmS));
  double deg = std::fmod(static_cast<double>(msg.yaw) * (180.0 / M_PI) * 10.0, 3600.0);
  if (deg < 0.0) {
    deg += 3600.0;
  }
  host_proto::putU16(p, static_cast<uint16_t>(std::lround(deg) % 3600));
  host_proto::putI16(p, clampI16(msg.wz * 1000.0, kMaxPoseAngularMradS));
  return p;
}

speed_t baudToSpeed(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    default: return 0;
  }
}

class SerialPort {
 public:
  ~SerialPort() { closePort(); }

  bool openPort(const std::string& path, int baud, std::string* err) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ >= 0) {
      return true;
    }
    const speed_t speed = baudToSpeed(baud);
    if (speed == 0) {
      *err = "unsupported baudrate " + std::to_string(baud);
      return false;
    }
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      *err = "open failed: " + std::string(std::strerror(errno));
      return false;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
      *err = "tcgetattr failed: " + std::string(std::strerror(errno));
      ::close(fd);
      return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
      *err = "tcsetattr failed: " + std::string(std::strerror(errno));
      ::close(fd);
      return false;
    }
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
  }

  void closePort() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool isOpen() const { return fd_ >= 0; }
  int fd() const { return fd_; }

  ssize_t readSome(uint8_t* buf, size_t len) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ < 0) {
      return -1;
    }
    return ::read(fd_, buf, len);
  }

  bool writeAll(const std::vector<uint8_t>& data, std::string* err) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ < 0) {
      *err = "serial port not open";
      return false;
    }
    size_t off = 0;
    while (off < data.size()) {
      const ssize_t n = ::write(fd_, data.data() + off, data.size() - off);
      if (n > 0) {
        off += static_cast<size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        pollfd pfd{fd_, POLLOUT, 0};
        const int r = ::poll(&pfd, 1, 100);
        if (r > 0 || (r < 0 && errno == EINTR)) {
          continue;
        }
        *err = "write timeout";
        return false;
      }
      *err = "write failed: " + std::string(std::strerror(errno));
      return false;
    }
    return true;
  }

 private:
  int fd_ = -1;
  mutable std::mutex mutex_;
};

}  // namespace

namespace rescue_control {

class SerialBridge {
 public:
  SerialBridge(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh) {}

  ~SerialBridge() {
    stop_ = true;
    if (reader_.joinable()) {
      reader_.join();
    }
    if (serial_.isOpen()) {
      std::string err;
      serial_.writeAll(host_proto::encode(host_proto::kCmdVel, nextSeq(), zero_vel_.data(),
                                         zero_vel_.size()),
                       &err);
      serial_.closePort();
    }
  }

  bool init() {
    zero_vel_ = velPayload(CarVel());

    pnh_.param<std::string>("port", port_, "/dev/ttyACM0");
    pnh_.param("baudrate", baud_, 921600);
    pnh_.param("reconnect_interval", reconnect_interval_, 2.0);
    pnh_.param("ping_period", ping_period_, 0.2);
    pnh_.param("offline_timeout", offline_timeout_, 0.5);
    pnh_.param("vel_rate", vel_rate_, 20.0);
    pnh_.param("cmd_vel_timeout", cmd_vel_timeout_, 0.5);
    pnh_.param("pose_rate", pose_rate_, 10.0);
    pnh_.param("cmd_pose_timeout", cmd_pose_timeout_, 0.3);
    pnh_.param("auto_field_ack", auto_field_ack_, true);

    std::string topic;
    const auto subscribe = [&](const std::string& param, const std::string& def) {
      pnh_.param<std::string>(param, topic, def);
      return topic;
    };

    pnh_.param<std::string>("ack_topic", ack_topic_, "/vehicle/ack");
    pnh_.param<std::string>("move_done_topic", move_done_topic_, "/vehicle/move_done");
    pnh_.param<std::string>("state_topic", state_topic_, "/vehicle/state");
    pnh_.param<std::string>("event_topic", event_topic_, "/vehicle/event");
    pnh_.param<std::string>("field_status_topic", field_status_topic_, "/vehicle/field_status");
    pnh_.param<std::string>("uptime_topic", uptime_topic_, "/vehicle/uptime");
    pnh_.param<std::string>("online_topic", online_topic_, "/vehicle/online");

    ack_pub_ = nh_.advertise<rescue_control::CmdAck>(ack_topic_, 10);
    move_done_pub_ = nh_.advertise<rescue_control::MoveDone>(move_done_topic_, 10);
    state_pub_ = nh_.advertise<rescue_control::VehicleState>(state_topic_, 10);
    event_pub_ = nh_.advertise<rescue_control::VehicleEvent>(event_topic_, 10);
    field_pub_ = nh_.advertise<rescue_control::FieldStatus>(field_status_topic_, 10, true);
    uptime_pub_ = nh_.advertise<std_msgs::UInt32>(uptime_topic_, 10);
    online_pub_ = nh_.advertise<std_msgs::Bool>(online_topic_, 10, true);

    // 话题名留空表示不订阅该类指令
    const std::string vel_topic = subscribe("cmd_vel_topic", "/decision/cmd_vel");
    const std::string move_topic = subscribe("cmd_move_topic", "/decision/cmd_move");
    const std::string vel_time_topic = subscribe("cmd_vel_time_topic", "/decision/cmd_vel_time");
    const std::string pose_topic = subscribe("cmd_pose_topic", "/decision/cmd_pose");
    const std::string servo_topic = subscribe("servo_topic", "/decision/cmd_servo");
    const std::string estop_topic = subscribe("estop_topic", "/decision/estop");

    if (!vel_topic.empty()) {
      vel_sub_ = nh_.subscribe(vel_topic, 1, &SerialBridge::onCmdVel, this);
    }
    if (!move_topic.empty()) {
      move_sub_ = nh_.subscribe(move_topic, 1, &SerialBridge::onCmdMove, this);
    }
    if (!vel_time_topic.empty()) {
      vel_time_sub_ = nh_.subscribe(vel_time_topic, 1, &SerialBridge::onCmdVelTime, this);
    }
    if (!pose_topic.empty()) {
      pose_sub_ = nh_.subscribe(pose_topic, 1, &SerialBridge::onCmdPose, this);
    }
    if (!servo_topic.empty()) {
      servo_sub_ = nh_.subscribe(servo_topic, 1, &SerialBridge::onServo, this);
    }
    if (!estop_topic.empty()) {
      estop_sub_ = nh_.subscribe(estop_topic, 1, &SerialBridge::onEstop, this);
    }

    if (vel_rate_ <= 0.0) {
      vel_rate_ = 20.0;
    }
    if (pose_rate_ <= 0.0) {
      pose_rate_ = 10.0;
    }
    vel_timer_ = nh_.createTimer(ros::Duration(1.0 / vel_rate_), &SerialBridge::onVelTimer, this);
    pose_timer_ = nh_.createTimer(ros::Duration(1.0 / pose_rate_), &SerialBridge::onPoseTimer, this);
    ping_timer_ = nh_.createTimer(ros::Duration(std::max(0.02, ping_period_)),
                                  &SerialBridge::onPingTimer, this);

    reader_ = std::thread(&SerialBridge::readLoop, this);

    ROS_INFO("serial_bridge: %s @ %d baud, cmd_vel repeat %.0f Hz (stop %.2f s), "
             "cmd_pose repeat %.0f Hz (stop %.2f s)",
             port_.c_str(), baud_, vel_rate_, cmd_vel_timeout_, pose_rate_,
             cmd_pose_timeout_);
    return true;
  }

 private:
  uint8_t nextSeq() { return seq_.fetch_add(1); }

  bool send(uint8_t type, const std::vector<uint8_t>& payload, uint8_t* seq_out) {
    const uint8_t seq = nextSeq();
    if (seq_out != nullptr) {
      *seq_out = seq;
    }
    const std::vector<uint8_t> frame =
        host_proto::encode(type, seq, payload.data(), payload.size());
    std::string err;
    if (!serial_.writeAll(frame, &err)) {
      ROS_WARN_THROTTLE(2.0, "serial write failed: %s", err.c_str());
      return false;
    }
    return true;
  }

  // 与下位机直通：+x 前、+y 左
  void onCmdVel(const geometry_msgs::Twist::ConstPtr& msg) {
    cmd_vel_payload_ = velPayload(toCarVel(*msg));
    have_cmd_vel_ = true;
    last_cmd_vel_stamp_ = ros::Time::now();
    // 下位机收到 CMD_VEL 会退出场地系模式，这里也停发 pose，避免两种指令互相打架
    have_cmd_pose_ = false;
  }

  void onCmdPose(const rescue_control::PoseCommand::ConstPtr& msg) {
    cmd_pose_payload_ = posePayload(*msg);
    have_cmd_pose_ = true;
    last_cmd_pose_stamp_ = ros::Time::now();
    have_cmd_vel_ = false;
  }

  void onCmdVelTime(const rescue_control::TimedVelCommand::ConstPtr& msg) {
    const CarVel v = toCarVel(msg->twist);
    std::vector<uint8_t> p = velPayload(v);
    host_proto::putU16(p, std::max<uint16_t>(1, msg->dur_ms));

    uint8_t seq = 0;
    if (!send(host_proto::kCmdVelTime, p, &seq)) {
      return;
    }
    move_pending_ = true;
    move_type_ = host_proto::kCmdVelTime;
    move_seq_ = seq;
    move_deadline_ = ros::Time::now() + ros::Duration(msg->dur_ms / 1000.0 + 2.0);
    have_cmd_vel_ = false;
    have_cmd_pose_ = false;
    ROS_INFO("CMD_VEL_TIME seq=%u: run for %u ms", seq, msg->dur_ms);
  }

  void onCmdMove(const rescue_control::MoveCommand::ConstPtr& msg) {
    const int16_t car_x = clampI16(static_cast<double>(msg->x_cm), kMaxMoveCm);
    const int16_t car_y = clampI16(static_cast<double>(msg->y_cm), kMaxMoveCm);
    const uint16_t speed =
        std::max<uint16_t>(5, std::min<uint16_t>(100, msg->speed_cm_s));

    std::vector<uint8_t> p;
    p.reserve(6);
    host_proto::putI16(p, car_x);
    host_proto::putI16(p, car_y);
    host_proto::putU16(p, speed);

    uint8_t seq = 0;
    if (!send(host_proto::kCmdMove, p, &seq)) {
      return;
    }
    const double dist = std::hypot(static_cast<double>(msg->x_cm), static_cast<double>(msg->y_cm));
    move_pending_ = true;
    move_type_ = host_proto::kCmdMove;
    move_seq_ = seq;
    move_deadline_ = ros::Time::now() + ros::Duration(dist / speed + 3.0);
    have_cmd_vel_ = false;
    have_cmd_pose_ = false;
    ROS_INFO("CMD_MOVE seq=%u: %.0f cm at %u cm/s", seq, dist, speed);
  }

  void onServo(const rescue_control::ServoCommand::ConstPtr& msg) {
    if (!std::isfinite(msg->angle_deg) ||
        (msg->id == 2 && !rescue_control::servoAngleAllowed(msg->id, msg->angle_deg))) {
      ROS_ERROR("CMD_SERVO rejected: id=%u angle=%.2f", msg->id, msg->angle_deg);
      return;
    }
    const double deg =
        std::max(kMinServoDeg, std::min(kMaxServoDeg, static_cast<double>(msg->angle_deg)));
    std::vector<uint8_t> p;
    p.reserve(3);
    p.push_back(msg->id);
    host_proto::putU16(p, static_cast<uint16_t>(std::lround(deg * 10.0)));
    uint8_t seq = 0;
    if (send(host_proto::kCmdServo, p, &seq)) {
      ROS_INFO("CMD_SERVO seq=%u: id=%u %.1f deg", seq, msg->id, deg);
    }
  }

  void onEstop(const std_msgs::Bool::ConstPtr& msg) {
    if (!msg->data) {
      return;
    }
    std::vector<uint8_t> p{0};
    uint8_t seq = 0;
    if (send(host_proto::kEstop, p, &seq)) {
      ROS_WARN("ESTOP seq=%u sent", seq);
      have_cmd_vel_ = false;
      have_cmd_pose_ = false;
      move_pending_ = false;
    }
  }

  // CMD_VEL 没有 ACK、没有超时保护，靠定时重发抵抗丢帧，靠超时补发零速停车
  void onVelTimer(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    if (move_pending_) {
      if (now < move_deadline_) {
        return;
      }
      ROS_WARN("no MOVE_DONE before deadline, cmd_vel control resumed");
      move_pending_ = false;
    }
    if (!have_cmd_vel_) {
      return;
    }
    if (cmd_vel_timeout_ > 0.0 && (now - last_cmd_vel_stamp_).toSec() > cmd_vel_timeout_) {
      ROS_WARN("no cmd_vel for %.2f s, sent zero velocity", cmd_vel_timeout_);
      send(host_proto::kCmdVel, zero_vel_, nullptr);
      have_cmd_vel_ = false;
      return;
    }
    send(host_proto::kCmdVel, cmd_vel_payload_, nullptr);
  }

  // CMD_POSE：下位机 300 ms 收不到就自停并回 EVENT(3)，这里按 pose_rate 重发。
  // 超时后停发，不在桥侧补零速——让下位机走自己的超时流程（会回 EVENT(3)）。
  void onPoseTimer(const ros::TimerEvent&) {
    if (!have_cmd_pose_) {
      return;
    }
    if (move_pending_) {
      return;  // 动作中不发，避免打断 CMD_MOVE / CMD_VEL_TIME
    }
    const ros::Time now = ros::Time::now();
    if (cmd_pose_timeout_ > 0.0 && (now - last_cmd_pose_stamp_).toSec() > cmd_pose_timeout_) {
      ROS_WARN("no cmd_pose for %.2f s, stopped repeating; vehicle stops by its own 300 ms timeout",
               cmd_pose_timeout_);
      have_cmd_pose_ = false;
      return;
    }
    send(host_proto::kCmdPose, cmd_pose_payload_, nullptr);
  }

  void onPingTimer(const ros::TimerEvent&) {
    if (!serial_.isOpen()) {
      publishOnline(false);
      return;
    }
    send(host_proto::kPing, {}, nullptr);
    publishOnline((ros::Time::now() - last_pong_stamp_).toSec() <= offline_timeout_);
  }

  void publishOnline(bool online) {
    if (online_known_ && online == online_) {
      return;
    }
    online_known_ = true;
    online_ = online;
    std_msgs::Bool msg;
    msg.data = online;
    online_pub_.publish(msg);
    if (online) {
      ROS_INFO("vehicle online");
    } else {
      ROS_WARN("vehicle offline");
    }
  }

  void readLoop() {
    while (ros::ok() && !stop_) {
      if (!serial_.isOpen()) {
        std::string err;
        if (!serial_.openPort(port_, baud_, &err)) {
          ROS_WARN_THROTTLE(10.0, "open %s failed: %s, retry in %.1f s", port_.c_str(), err.c_str(),
                            reconnect_interval_);
          std::this_thread::sleep_for(std::chrono::milliseconds(
              static_cast<int>(std::max(0.1, reconnect_interval_) * 1000)));
          continue;
        }
        ROS_INFO("serial port opened: %s @ %d", port_.c_str(), baud_);
        parser_.clear();
        // 刚接上先发一次停车，避免下位机保留上一条速度
        send(host_proto::kCmdVel, zero_vel_, nullptr);
      }

      pollfd pfd{serial_.fd(), POLLIN, 0};
      const int r = ::poll(&pfd, 1, 100);
      if (r < 0) {
        if (errno == EINTR) {
          continue;
        }
        ROS_WARN("poll failed: %s, reopening port", std::strerror(errno));
        serial_.closePort();
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(reconnect_interval_ * 1000)));
        continue;
      }
      if (r == 0) {
        continue;
      }
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        ROS_WARN("serial port disconnected (revents=0x%x), reconnect in %.1f s", pfd.revents, reconnect_interval_);
        serial_.closePort();
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(reconnect_interval_ * 1000)));
        continue;
      }

      uint8_t buf[256];
      const ssize_t n = serial_.readSome(buf, sizeof(buf));
      if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) {
          continue;
        }
        ROS_WARN("read failed: %s, reopening port", std::strerror(errno));
        serial_.closePort();
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(reconnect_interval_ * 1000)));
        continue;
      }
      if (n == 0) {
        continue;
      }

      parser_.feed(buf, static_cast<size_t>(n));
      host_proto::Frame frame;
      while (parser_.pop(&frame)) {
        handleFrame(frame);
      }
    }
  }

  void handleFrame(const host_proto::Frame& frame) {
    const std::vector<uint8_t>& p = frame.payload;
    switch (frame.type) {
      case host_proto::kAckFrame: {
        if (p.size() != 3) {
          ROS_WARN("ACK payload len %zu, expected 3", p.size());
          return;
        }
        rescue_control::CmdAck msg;
        msg.cmd_type = p[0];
        msg.cmd_seq = p[1];
        msg.result = p[2];
        ack_pub_.publish(msg);
        if (msg.result != host_proto::kResultOk) {
          ROS_WARN("ACK: cmd=0x%02X seq=%u result=%u", msg.cmd_type, msg.cmd_seq, msg.result);
          if (move_pending_ && msg.cmd_type == move_type_ && msg.cmd_seq == move_seq_) {
            move_pending_ = false;
          }
        }
        break;
      }
      case host_proto::kMoveDoneFrame: {
        if (p.size() != 3) {
          ROS_WARN("MOVE_DONE payload len %zu, expected 3", p.size());
          return;
        }
        rescue_control::MoveDone msg;
        msg.cmd_type = p[0];
        msg.cmd_seq = p[1];
        msg.result = p[2];
        move_done_pub_.publish(msg);
        ROS_INFO("MOVE_DONE: cmd=0x%02X seq=%u result=%u", msg.cmd_type, msg.cmd_seq, msg.result);
        if (move_pending_ && msg.cmd_type == move_type_ && msg.cmd_seq == move_seq_) {
          move_pending_ = false;
        }
        break;
      }
      case host_proto::kFieldStatusFrame: {
        if (p.size() != 2) {
          ROS_WARN("FIELD_STATUS payload len %zu, expected 2", p.size());
          return;
        }
        rescue_control::FieldStatus msg;
        msg.spawn_id = p[0];
        msg.safe_zone = p[1];
        field_pub_.publish(msg);
        ROS_INFO("FIELD_STATUS: spawn_id=%u, %s zone", msg.spawn_id, msg.safe_zone == 1 ? "red" : "blue");
        if (auto_field_ack_) {
          send(host_proto::kHostAck, {frame.type, frame.seq}, nullptr);
        }
        break;
      }
      case host_proto::kStateFrame: {
        if (p.size() != 7) {
          ROS_WARN("STATE payload len %zu, expected 7", p.size());
          return;
        }
        rescue_control::VehicleState msg;
        msg.source = p[0];
        msg.fault = host_proto::getU16(&p[1]);
        msg.uptime_ms = host_proto::getU32(&p[3]);
        state_pub_.publish(msg);
        const char* name = p[0] == 0 ? "rc" : (p[0] == 1 ? "host" : "force-stop");
        ROS_INFO("STATE: control source=%s", name);
        break;
      }
      case host_proto::kEventFrame: {
        if (p.size() != 2) {
          ROS_WARN("EVENT payload len %zu, expected 2", p.size());
          return;
        }
        rescue_control::VehicleEvent msg;
        msg.code = p[0];
        msg.data = p[1];
        event_pub_.publish(msg);
        if (msg.code == 2) {
          ROS_WARN("vehicle reports ESTOP was received");
          move_pending_ = false;
          have_cmd_vel_ = false;
          have_cmd_pose_ = false;
        } else if (msg.code == 3) {
          ROS_WARN("vehicle reports CMD_POSE timeout, stopped and left field-frame mode");
          have_cmd_pose_ = false;
        } else {
          ROS_INFO("EVENT: code=%u data=%u", msg.code, msg.data);
        }
        break;
      }
      case host_proto::kPongFrame: {
        if (p.size() != 4) {
          ROS_WARN("PONG payload len %zu, expected 4", p.size());
          return;
        }
        const uint32_t uptime = host_proto::getU32(p.data());
        if (last_pong_known_ && uptime < last_uptime_) {
          ROS_WARN("uptime went backwards (%u ms), vehicle rebooted", uptime);
        }
        last_uptime_ = uptime;
        last_pong_known_ = true;
        last_pong_stamp_ = ros::Time::now();
        std_msgs::UInt32 msg;
        msg.data = uptime;
        uptime_pub_.publish(msg);
        break;
      }
      default:
        ROS_DEBUG("unhandled frame TYPE=0x%02X len=%zu", frame.type, p.size());
        break;
    }
  }

  ros::NodeHandle& nh_;
  ros::NodeHandle& pnh_;

  SerialPort serial_;
  host_proto::StreamParser parser_;
  std::thread reader_;
  std::atomic<bool> stop_{false};
  std::atomic<uint8_t> seq_{0};

  std::string port_;
  int baud_ = 921600;
  double reconnect_interval_ = 2.0;
  double ping_period_ = 0.2;
  double offline_timeout_ = 0.5;
  double vel_rate_ = 20.0;
  double cmd_vel_timeout_ = 0.5;
  double pose_rate_ = 10.0;
  double cmd_pose_timeout_ = 0.3;
  bool auto_field_ack_ = true;

  std::string ack_topic_, move_done_topic_, state_topic_, event_topic_, field_status_topic_,
      uptime_topic_, online_topic_;

  ros::Subscriber vel_sub_, move_sub_, vel_time_sub_, pose_sub_, servo_sub_, estop_sub_;
  ros::Publisher ack_pub_, move_done_pub_, state_pub_, event_pub_, field_pub_, uptime_pub_,
      online_pub_;
  ros::Timer vel_timer_, pose_timer_, ping_timer_;

  std::vector<uint8_t> zero_vel_;
  std::vector<uint8_t> cmd_vel_payload_ = velPayload(CarVel());
  bool have_cmd_vel_ = false;
  ros::Time last_cmd_vel_stamp_;

  std::vector<uint8_t> cmd_pose_payload_ = posePayload(rescue_control::PoseCommand());
  bool have_cmd_pose_ = false;
  ros::Time last_cmd_pose_stamp_;

  bool move_pending_ = false;
  uint8_t move_type_ = 0;
  uint8_t move_seq_ = 0;
  ros::Time move_deadline_;

  bool online_ = false;
  bool online_known_ = false;
  ros::Time last_pong_stamp_;
  bool last_pong_known_ = false;
  uint32_t last_uptime_ = 0;
};

}  // namespace rescue_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "serial_bridge");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  rescue_control::SerialBridge bridge(nh, pnh);
  if (!bridge.init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
