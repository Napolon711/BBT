// Fixed vectors follow attached LibXR packet/packet.hpp; CRC fixture computed
// independently with the bitwise poly=0x8c/init=0xff algorithm.
#include "ros2_libxr/shared_topic.hpp"
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace ros2_libxr;
void check(bool condition, const char * what)
{
  if (!condition) throw std::runtime_error(what);
}
int main()
{
  const std::vector<std::uint8_t> golden = {
    0x5a,0x03,0,0,0x44,0x33,0x22,0x11,0x06,0x05,0x04,0x03,0x02,0x01,0x01,0x0a,
    0x10,0x20,0x30,0x35};
  const std::vector<std::uint8_t> payload = {0x10,0x20,0x30};
  std::vector<std::uint8_t> encoded(512);
  auto n = EncodeSharedTopic(0x11223344, payload.data(), payload.size(),
                             0x010203040506, encoded.data(), encoded.size());
  check(n == golden.size() && std::equal(golden.begin(), golden.end(), encoded.begin()),
        "native header/CRC golden vector");
  check(EncodeSharedTopic(1, nullptr, 1, 0, encoded.data(), encoded.size()) == 0,
        "null nonempty payload rejected");
  check(EncodeSharedTopic(1, payload.data(), payload.size(), 0, encoded.data(), 19) == 0,
        "insufficient output capacity");
  for (std::size_t cut = 0; cut <= golden.size(); ++cut) {
    SharedTopicParser parser;
    int count = 0;
    parser.set_handler([&](const SharedTopicParser::Frame & f) {
      check(f.topic_crc32 == 0x11223344 && f.timestamp_us == 0x010203040506,
            "little endian topic/timestamp");
      check(f.payload_len == 3 && std::equal(payload.begin(), payload.end(), f.payload),
            "payload ownership during callback");
      ++count;
    });
    parser.push(golden.data(), cut);
    parser.push(golden.data() + cut, golden.size() - cut);
    check(count == 1, "all fragmentation boundaries");
  }
  SharedTopicParser parser(512);
  int count = 0;
  parser.set_handler([&](const SharedTopicParser::Frame &) { ++count; });
  std::vector<std::uint8_t> stream = {0,1,2,3};
  auto bad = golden;
  bad[14] = 2;
  bad[15] = Crc8(bad.data(), 15); // valid CRC but unsupported version
  stream.insert(stream.end(), bad.begin(), bad.end());
  bad = golden; bad.back() ^= 1;
  stream.insert(stream.end(), bad.begin(), bad.end());
  bad = golden; bad[1] = bad[2] = bad[3] = 0xff;
  bad[15] = Crc8(bad.data(), 15);
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), golden.begin(), golden.end());
  stream.insert(stream.end(), golden.begin(), golden.end());
  parser.push(stream.data(), stream.size());
  check(count == 2 && parser.frames_bad() >= 3, "corrupt/version/oversized resync");
  // Length >255 exercises all length bytes; timestamp truncation follows LibXR LE48.
  std::vector<std::uint8_t> long_payload(300, 0x42);
  n = EncodeSharedTopic(1, long_payload.data(), long_payload.size(),
                        0xffff010203040506ULL, encoded.data(), encoded.size());
  check(encoded[1] == 0x2c && encoded[2] == 1 && encoded[3] == 0, "LE24 length");
  parser.set_handler([&](const SharedTopicParser::Frame & f) {
    check(f.payload_len == 300 && f.timestamp_us == 0x010203040506, "LE48 wrap");
    ++count;
  });
  parser.push(encoded.data(), n);
  check(count == 3, "long frame");
  n = EncodeSharedTopic(1, nullptr, 0, 0, encoded.data(), encoded.size());
  parser.set_handler([&](const SharedTopicParser::Frame & f) {
    check(f.payload_len == 0, "empty frame"); ++count;
  });
  parser.push(encoded.data(), n);
  check(count == 4 && n == 17, "empty frame size");
  bool rejected = false;
  try { SharedTopicParser too_small(0); } catch (const std::invalid_argument &) { rejected = true; }
  check(rejected, "small parser buffer rejected");
  const auto bad_before_reset = parser.frames_bad();
  parser.push(golden.data(), 10);
  parser.reset();
  parser.set_handler([&](const SharedTopicParser::Frame & f) {
    check(f.payload_len == 3 && std::equal(payload.begin(), payload.end(), f.payload),
          "clean frame after reset");
    ++count;
  });
  parser.push(golden.data(), golden.size());
  check(count == 5 && parser.frames_bad() == bad_before_reset,
        "reset clears partial frame without counting bad frames");
  std::cout << "PASS native LibXR golden bytes, LE24/LE48, split/coalesced frames, CRC/version/resync\n";
}
