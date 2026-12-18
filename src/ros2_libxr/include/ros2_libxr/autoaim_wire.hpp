// 本机 127.0.0.1 UDP 自瞄桥接线上协议定义（与 LibXR SharedTopic v1 配合使用）
// 注意：本协议仅走本机 UDP，严禁经串口桥下发电控。
#pragma once

#include <cstdint>

namespace ros2_libxr
{

inline constexpr const char * kTopicAimCommand = "aim_command";
inline constexpr const char * kTopicAimCue = "aim_cue";
inline constexpr const char * kTopicAimReceipt = "aim_receipt";
inline constexpr const char * kTopicAimTargets = "aim_targets";

#pragma pack(push, 1)

struct AimCommandWire
{
  std::uint64_t request_id{0};
  std::int32_t target_type{0};  // 0 无 / 1 地面车 / 2 前哨
  // 已映射为自瞄内部 ArmorNumber：地面车 role - 1（ONE=0, THREE=2, FOUR=3, GUARD=6），
  // 前哨固定 5（OUTPOST），无目标 0；无法识别为 -1。
  std::int32_t target_id{0};
  std::uint8_t fire{0};
  std::uint8_t free_fire{0};
};

// 高频水平粗指向预瞄（仅 target_yaw，不含 target_pitch）
struct AimCueWire
{
  std::uint64_t request_id{0};
  std::uint8_t valid{0};
  double target_yaw{0.0};
};

struct AimReceiptWire
{
  std::uint64_t request_id{0};
};

struct AimTargetItemWire
{
  std::uint16_t id{0};
  std::uint8_t tracking{0};
  std::uint8_t reserved{0};
  float distance_m{0.0f};
  float bearing_gimbal{0.0f};
  std::uint64_t stamp_us{0};
};

struct AimTargetsWire
{
  float gimbal_yaw{0.0f};
  std::uint8_t count{0};
  std::uint8_t reserved[3]{};
  AimTargetItemWire targets[5]{};
};

#pragma pack(pop)

static_assert(sizeof(AimCommandWire) == 18, "AimCommandWire size must be 18 bytes");
static_assert(sizeof(AimCueWire) == 17, "AimCueWire size must be 17 bytes");
static_assert(sizeof(AimReceiptWire) == 8, "AimReceiptWire size must be 8 bytes");
static_assert(sizeof(AimTargetItemWire) == 20, "AimTargetItemWire size must be 20 bytes");
static_assert(sizeof(AimTargetsWire) == 108, "AimTargetsWire size must be 108 bytes");

}  // namespace ros2_libxr
