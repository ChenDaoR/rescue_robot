#include "rescue_control/host_protocol.h"

namespace rescue_control {
namespace host_proto {

uint8_t checksum(uint8_t type, uint8_t seq, const uint8_t* payload, size_t len) {
  uint32_t sum = static_cast<uint32_t>(type) + seq + static_cast<uint32_t>(len);
  for (size_t i = 0; i < len; ++i) {
    sum += payload[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

std::vector<uint8_t> encode(uint8_t type, uint8_t seq, const uint8_t* payload, size_t len) {
  if (len > kMaxPayload) {
    return {};
  }
  std::vector<uint8_t> out;
  out.reserve(kOverhead + len);
  out.push_back(kHead0);
  out.push_back(kHead1);
  out.push_back(type);
  out.push_back(seq);
  out.push_back(static_cast<uint8_t>(len));
  for (size_t i = 0; i < len; ++i) {
    out.push_back(payload[i]);
  }
  out.push_back(checksum(type, seq, payload, len));
  out.push_back(kTail0);
  out.push_back(kTail1);
  return out;
}

void StreamParser::feed(const uint8_t* data, size_t len) {
  buf_.insert(buf_.end(), data, data + len);
}

void StreamParser::drop(size_t n) {
  if (n > buf_.size()) {
    n = buf_.size();
  }
  buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(n));
  discarded_ += n;
}

void StreamParser::clear() {
  buf_.clear();
  discarded_ = 0;
}

bool StreamParser::pop(Frame* out) {
  while (buf_.size() >= 5) {  // 找到 LEN 至少需要 5 字节
    if (buf_[0] != kHead0 || buf_[1] != kHead1) {
      // 快进到下一个可能的帧头，逐字节丢弃以对齐协议的重同步规则
      size_t i = 1;
      while (i + 1 < buf_.size() && !(buf_[i] == kHead0 && buf_[i + 1] == kHead1)) {
        ++i;
      }
      drop(i);
      continue;
    }

    const size_t len = buf_[4];
    if (len > kMaxPayload) {
      drop(1);
      continue;
    }

    const size_t total = kOverhead + len;
    if (buf_.size() < total) {
      return false;  // 半帧，等后续字节
    }

    uint8_t sum = 0;
    for (size_t i = 2; i < 5 + len; ++i) {
      sum = static_cast<uint8_t>(sum + buf_[i]);
    }
    if (buf_[5 + len] != sum || buf_[6 + len] != kTail0 || buf_[7 + len] != kTail1) {
      drop(1);
      continue;
    }

    out->type = buf_[2];
    out->seq = buf_[3];
    out->payload.assign(buf_.begin() + 5, buf_.begin() + 5 + static_cast<long>(len));
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(total));
    return true;
  }
  return false;
}

}  // namespace host_proto
}  // namespace rescue_control
