// 上下位机串口协议（doc/commu/上位机协议_v2.md）
//
// 帧格式：0xAA 0x55 | TYPE | SEQ | LEN | PAYLOAD | SUM | 0x0D 0x0A
// 多字节数值小端；SUM 是 TYPE..PAYLOAD 末字节的 8 位累加和。
#ifndef RESCUE_CONTROL_HOST_PROTOCOL_H
#define RESCUE_CONTROL_HOST_PROTOCOL_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace rescue_control {
namespace host_proto {

constexpr uint8_t kHead0 = 0xAA;
constexpr uint8_t kHead1 = 0x55;
constexpr uint8_t kTail0 = 0x0D;
constexpr uint8_t kTail1 = 0x0A;

constexpr size_t kMaxPayload = 48;
constexpr size_t kOverhead = 8;  // 帧头 2 + TYPE + SEQ + LEN + SUM + 帧尾 2

// 上位机 → 车
enum HostToCar : uint8_t {
  kCmdVel = 0x01,      // i16 vx(前), i16 vy(左), i16 wz(mrad/s，逆时针为正)
  kCmdVelTime = 0x02,  // 同上 + u16 dur_ms
  kCmdMove = 0x03,     // i16 x_cm(前), i16 y_cm(左), u16 speed_cm_s
  kCmdServo = 0x04,    // u8 id, u16 angle_0p1deg
  kPing = 0x05,
  kCmdPose = 0x07,     // i16 vx_w(前), i16 vy_w(左), u16 yaw_0p1deg, i16 wz
  kHostAck = 0xAC,     // u8 acked_type, u8 acked_seq
  kEstop = 0xFF,       // u8 reason（可省）
};

// 车 → 上位机
enum CarToHost : uint8_t {
  kAckFrame = 0x00,          // u8 acked_type, u8 acked_seq, u8 result
  kFieldStatusFrame = 0x01,  // u8 spawn_id, u8 safe_zone
  kStateFrame = 0x02,        // u8 source, u16 fault, u32 uptime_ms
  kEventFrame = 0x06,        // u8 code, u8 data
  kMoveDoneFrame = 0x08,     // u8 cmd_type, u8 cmd_seq, u8 result
  kPongFrame = 0x0F,         // u32 uptime_ms
};

// result 结果码（ACK 与 MOVE_DONE 共用）
enum Result : uint8_t {
  kResultOk = 0,
  kResultFrameError = 1,
  kResultUnsupported = 2,
  kResultModeReject = 3,
};

struct Frame {
  uint8_t type = 0;
  uint8_t seq = 0;
  std::vector<uint8_t> payload;
};

uint8_t checksum(uint8_t type, uint8_t seq, const uint8_t* payload, size_t len);

// 返回完整帧字节；payload 超过 kMaxPayload 时返回空 vector。
std::vector<uint8_t> encode(uint8_t type, uint8_t seq, const uint8_t* payload, size_t len);

// 小端读写辅助
inline void putI16(std::vector<uint8_t>& out, int16_t v) {
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}
inline void putU16(std::vector<uint8_t>& out, uint16_t v) {
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}
inline int16_t getI16(const uint8_t* p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}
inline uint16_t getU16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}
inline uint32_t getU32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// 流式解析：持续喂入串口字节，按协议 §2 的重同步规则（任一步失败只丢 1 字节）
// 逐帧取出。半帧一直保留，等后续字节补齐。
class StreamParser {
 public:
  void feed(const uint8_t* data, size_t len);
  bool pop(Frame* out);

  // 丢弃的字节数，用于判断链路噪声（正常应远小于帧长）
  uint64_t discarded() const { return discarded_; }
  void clear();

 private:
  void drop(size_t n);
  std::vector<uint8_t> buf_;
  uint64_t discarded_ = 0;
};

}  // namespace host_proto
}  // namespace rescue_control

#endif  // RESCUE_CONTROL_HOST_PROTOCOL_H
