// SharedTopic / SharedTopicClient 线上协议编解码（与下位机 LibXR 保持一致）
//
// LibXR v1：16 字节头 + payload + 1 字节 CRC8（不兼容 legacy_wire_format）。
//   0: 0x5A; 1..3: 长度 LE24; 4..7: topic CRC32 LE32;
//   8..13: 时间戳微秒 LE48; 14: version=1; 15: header CRC8;
//   16..: payload; 尾 CRC8 覆盖头和 payload。
// 依据附件 LibXR/src/middleware/message/packet/packet.hpp。
//
// CRC8：多项式 0x8C（反射后的 0x31），初值 0xFF，无最终取反
// CRC32：多项式 0xEDB88320，初值 0xFFFFFFFF，**无最终取反**（与 zlib 差一次 ^0xFFFFFFFF）
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace ros2_libxr
{

constexpr std::uint8_t kStPrefix = 0x5A;
constexpr std::uint8_t kStVersion = 0x01;
constexpr std::size_t kStHeaderSize = 16;  // prefix..crc8
constexpr std::size_t kStBaseSize = 17;    // header + 尾部 crc8

std::uint8_t Crc8(const void * data, std::size_t len);
std::uint32_t Crc32(const void * data, std::size_t len);
std::uint32_t TopicNameCrc32(const std::string & name);

// 组帧，返回写入字节数；容量不足返回 0。
std::size_t EncodeSharedTopic(std::uint32_t topic_crc32, const void * payload,
                              std::size_t payload_len, std::uint64_t timestamp_us,
                              std::uint8_t * dst, std::size_t cap);

// 增量解析 SharedTopic 字节流（自动重同步、丢弃坏帧）。
class SharedTopicParser
{
public:
  struct Frame
  {
    std::uint32_t topic_crc32{0};
    std::uint64_t timestamp_us{0};
    const std::uint8_t * payload{nullptr};
    std::size_t payload_len{0};
  };
  using Handler = std::function<void(const Frame &)>;

  explicit SharedTopicParser(std::size_t max_buffer = 8192);
  ~SharedTopicParser();
  SharedTopicParser(const SharedTopicParser &) = delete;
  SharedTopicParser & operator=(const SharedTopicParser &) = delete;

  void set_handler(Handler handler) { handler_ = std::move(handler); }
  void push(const std::uint8_t * data, std::size_t len);
  void reset() { len_ = 0; }

  std::uint64_t frames_ok() const { return frames_ok_; }
  std::uint64_t frames_bad() const { return frames_bad_; }
  std::uint64_t bytes_dropped() const { return bytes_dropped_; }
  std::uint64_t bytes_consumed() const { return bytes_consumed_; }

private:
  void parse();

  std::uint8_t * buf_{nullptr};
  std::size_t cap_{0};
  std::size_t len_{0};
  Handler handler_;
  std::uint64_t frames_ok_{0};
  std::uint64_t frames_bad_{0};
  std::uint64_t bytes_dropped_{0};
  std::uint64_t bytes_consumed_{0};
};

}  // namespace ros2_libxr
