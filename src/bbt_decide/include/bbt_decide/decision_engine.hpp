// BBT 决策 D（纯 C++ 规则核心 + BehaviorTree.CPP，不依赖 ROS）。
// 设计依据：docs/decision-logic.md 第 2 节、docs/refactor-plan.md 第 3.2 节。
// 决策只读 map_config 的开关与点 Property，不按地图名分支、不做路由、不判可达。
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "bbt_decide/map_config.hpp"

namespace bbt_decide
{

struct DecisionParams
{
  double hp_low_ratio = 0.30;
  double hp_high_ratio = 0.60;
  int ammo_low = 50;
  int ammo_high = 150;
  int remote_ammo_threshold = 30;
  int remote_ammo_min_gold = 200;
  double buy_cooldown_sec = 10.0;
  double local_ammo_cooldown_sec = 2.0;
  double home_free_ammo_wait_sec = 1.0;
  int outpost_retaliation_damage = 120;
  double patrol_dwell_sec = 15.0;
  int debounce_frames = 3;
  double debounce_min_hold_sec = 2.0;
};

// 从 decision_params.yaml 加载阈值参数，并校验合法性。
bool load_decision_params(const std::string& path, DecisionParams& params, std::string& error);

enum class RefereeOperation : uint8_t
{
  None = 0,
  RemoteAmmo = 1,
  LocalAmmo = 2,
};

struct RefereeBuyIntent
{
  RefereeOperation operation = RefereeOperation::None;
  uint16_t ammo_amount = 0;  // 仅 LocalAmmo 使用（正数且为 10 的整数倍）；RemoteAmmo 固定买 100 发，本字段为 0。
};

struct AimIntent
{
  int32_t target_type = 0;  // 0 无指定，1 机器人，2 前哨建筑，3 基地
  int32_t target_id = 0;    // 前哨：0 己方阵地前哨站，1 对方阵地前哨站
  bool fire = false;
  bool free_fire = false;

  bool operator==(const AimIntent& other) const
  {
    return target_type == other.target_type && target_id == other.target_id &&
           fire == other.fire && free_fire == other.free_fire;
  }
};

struct DecisionInput
{
  double now_sec = 0.0;

  // 裁判状态（来自 A 的 /referee/state，不含队友/敌方坐标）
  bool has_referee_data = false;
  bool referee_alive = false;
  uint8_t game_progress = 0;  // 4 表示比赛进行中
  uint16_t hp = 0;
  uint16_t max_hp = 0;
  bool ammo_known = false;
  int32_t ammo = 0;
  uint16_t gold = 0;
  bool can_remote_ammo = true;
  bool team_allowance_known = false;
  uint16_t team_allowance_left = 0;
  bool out_of_combat = false;
  int64_t injury_total_damage = 0;

  // 前哨状态：控制码 0=己方完全控制，1=己方临时控制，2=己方未控制
  bool own_outpost_known = false;
  uint16_t own_outpost_hp = 0;
  uint8_t own_outpost_ctrl = 0;
  bool enemy_outpost_known = false;
  uint8_t enemy_outpost_ctrl = 0;

  // 本车位姿（来自 B 的 /sentry_pose，decision 坐标系）
  bool has_pose = false;
  Vec2 pose_xy;

  // B 的执行状态
  uint8_t nav_phase = 0;  // 0 空闲，1 普通导航，2 过洞，3 操作手占用
  std::optional<int32_t> nav_succeeded_target_id;  // B 报告最终点到达（SUCCEEDED）的点 ID

  // A 的执行状态
  bool referee_request_in_flight = false;
};

// 发往自瞄的水平粗指向预瞄意图（AimCue）：仅锁定前哨且允许开火时有效
struct AimCueIntent
{
  bool valid = false;
  double target_yaw = 0.0;  // 绝对目标偏航角，rad，[-pi, pi]，零点己方朝向对方 +X，左正右负
};

struct DecisionOutput
{
  bool has_nav_goal = false;
  int32_t target_point_id = -1;
  std::vector<int32_t> route_point_ids;  // BBT 当前规则固定为空数组

  RefereeBuyIntent referee_intent;
  AimIntent aim_intent;
  AimCueIntent cue_intent;
};

// 决策跨帧运行事实（全部由 DecisionEngine 持有，不存放在 BT 节点对象里）。
struct DecisionState
{
  bool home_latch = false;
  bool ammo_low_latched = false;

  int32_t active_target_id = -1;
  Property active_target_property = Property::Home;
  double active_target_since_sec = 0.0;
  bool active_target_reached = false;
  double active_target_reached_sec = 0.0;

  bool last_own_outpost_known = false;
  uint16_t last_own_outpost_hp = 0;
  uint8_t last_own_outpost_ctrl = 0;
  bool last_enemy_outpost_known = false;
  uint8_t last_enemy_outpost_ctrl = 0;

  int32_t pending_candidate_id = -1;
  int pending_candidate_streak = 0;

  // 重进巡逻时记录首次选中的最近巡逻点，避免防抖 3 帧内在中垂线上来回跳变。
  int32_t patrol_entry_id = -1;

  std::optional<int64_t> arrived_outpost_damage_base;
  bool retaliation_free_fire = false;

  bool has_last_remote_ammo_req = false;
  double last_remote_ammo_req_sec = 0.0;
  bool has_last_local_ammo_req = false;
  double last_local_ammo_req_sec = 0.0;
};

class DecisionEngine
{
public:
  // tree_xml_path 为空时使用编译期默认路径（trees/decision.xml）。
  DecisionEngine(Profile profile, bool enable_tunnel, DecisionParams params,
                 const std::string& tree_xml_path = "");
  ~DecisionEngine();

  DecisionEngine(const DecisionEngine&) = delete;
  DecisionEngine& operator=(const DecisionEngine&) = delete;

  DecisionOutput tick(const DecisionInput& input);

  const DecisionState& state() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bbt_decide
