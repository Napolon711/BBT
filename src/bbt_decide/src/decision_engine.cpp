// BBT 决策 D 的实现：加载阈值参数，构造 BehaviorTree.CPP 决策树，并执行第 2 节全部规则。
#include "bbt_decide/decision_engine.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <behaviortree_cpp/bt_factory.h>
#include <yaml-cpp/yaml.h>

namespace bbt_decide
{
namespace
{
constexpr uint8_t kGameProgressInMatch = 4;
constexpr uint8_t kNavPhaseTunnel = 2;
constexpr uint8_t kNavPhaseOperator = 3;
constexpr uint8_t kOutpostCtrlOwnFull = 0;

constexpr int32_t kAimTargetNone = 0;
constexpr int32_t kAimTargetOutpost = 2;
constexpr int32_t kAimOutpostOwn = 0;
constexpr int32_t kAimOutpostEnemy = 1;

constexpr AimIntent kAimHoldFire{kAimTargetNone, 0, false, false};
constexpr AimIntent kAimFreeFire{kAimTargetNone, 0, true, true};
constexpr AimIntent kAimOwnOutpost{kAimTargetOutpost, kAimOutpostOwn, true, false};
constexpr AimIntent kAimEnemyOutpost{kAimTargetOutpost, kAimOutpostEnemy, true, false};

double dist_sq(Vec2 a, Vec2 b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return dx * dx + dy * dy;
}

template <typename T>
bool read_optional_param(const YAML::Node& root, const char* key, T& out, std::string& error)
{
  const auto node = root[key];
  if (!node || node.IsNull()) return true;
  try
  {
    out = node.as<T>();
    return true;
  }
  catch (const YAML::Exception&)
  {
    error = std::string("decision_params.yaml 字段类型错误：") + key;
    return false;
  }
}

bool is_finite(double v) { return std::isfinite(v); }

bool is_supply_property(Property property)
{
  return property == Property::Home || property == Property::OwnOutpostGain ||
         property == Property::EnemyOutpostGain;
}

bool is_outpost_task_property(Property property)
{
  return property == Property::Retake || property == Property::Outpost;
}

}  // namespace

bool load_decision_params(const std::string& path, DecisionParams& params, std::string& error)
{
  YAML::Node root;
  try
  {
    root = YAML::LoadFile(path);
  }
  catch (const std::exception& e)
  {
    error = std::string("无法读取决策参数文件 ") + path + "：" + e.what();
    return false;
  }
  if (!root || !root.IsMap())
  {
    error = "决策参数文件根节点必须是映射：" + path;
    return false;
  }

  DecisionParams loaded;
  if (!read_optional_param(root, "hp_low_ratio", loaded.hp_low_ratio, error) ||
      !read_optional_param(root, "hp_high_ratio", loaded.hp_high_ratio, error) ||
      !read_optional_param(root, "ammo_low", loaded.ammo_low, error) ||
      !read_optional_param(root, "ammo_high", loaded.ammo_high, error) ||
      !read_optional_param(root, "remote_ammo_threshold", loaded.remote_ammo_threshold, error) ||
      !read_optional_param(root, "remote_ammo_min_gold", loaded.remote_ammo_min_gold, error) ||
      !read_optional_param(root, "buy_cooldown_sec", loaded.buy_cooldown_sec, error) ||
      !read_optional_param(root, "local_ammo_cooldown_sec", loaded.local_ammo_cooldown_sec, error) ||
      !read_optional_param(root, "home_free_ammo_wait_sec", loaded.home_free_ammo_wait_sec, error) ||
      !read_optional_param(root, "outpost_retaliation_damage", loaded.outpost_retaliation_damage, error) ||
      !read_optional_param(root, "patrol_dwell_sec", loaded.patrol_dwell_sec, error) ||
      !read_optional_param(root, "debounce_frames", loaded.debounce_frames, error) ||
      !read_optional_param(root, "debounce_min_hold_sec", loaded.debounce_min_hold_sec, error))
  {
    return false;
  }

  if (!is_finite(loaded.hp_low_ratio) || !is_finite(loaded.hp_high_ratio) ||
      loaded.hp_low_ratio <= 0.0 || loaded.hp_low_ratio >= loaded.hp_high_ratio ||
      loaded.hp_high_ratio > 1.0)
  {
    error = "决策参数非法：要求 0 < hp_low_ratio < hp_high_ratio <= 1";
    return false;
  }
  if (loaded.ammo_low < 0 || loaded.ammo_high < loaded.ammo_low ||
      loaded.remote_ammo_threshold < 0 || loaded.remote_ammo_min_gold < 0)
  {
    error = "决策参数非法：弹量或金币阈值不能为负，且 ammo_high >= ammo_low";
    return false;
  }
  if (!is_finite(loaded.buy_cooldown_sec) || loaded.buy_cooldown_sec < 0.0 ||
      !is_finite(loaded.local_ammo_cooldown_sec) || loaded.local_ammo_cooldown_sec < 0.0 ||
      !is_finite(loaded.home_free_ammo_wait_sec) || loaded.home_free_ammo_wait_sec < 0.0 ||
      !is_finite(loaded.patrol_dwell_sec) || loaded.patrol_dwell_sec <= 0.0 ||
      !is_finite(loaded.debounce_min_hold_sec) || loaded.debounce_min_hold_sec < 0.0 ||
      loaded.debounce_frames < 1 || loaded.outpost_retaliation_damage <= 0)
  {
    error = "决策参数非法：时间、防抖帧数或反击伤害阈值超出合法范围";
    return false;
  }

  params = loaded;
  error.clear();
  return true;
}

struct DecisionEngine::Impl
{
  Profile profile;
  bool enable_tunnel = false;
  DecisionParams params;
  DecisionState state;

  // 缓存当前点表中的各类点指针（指向 profile.tables[enable_tunnel].points 中的元素）
  const Point* home_point = nullptr;
  const Point* retake_point = nullptr;
  const Point* outpost_point = nullptr;
  std::vector<const Point*> patrol_points;
  std::vector<const Point*> outpost_gain_points;  // 按点表书写顺序保存 OwnOutpostGain / EnemyOutpostGain

  // 每拍临时工作区
  DecisionInput input;
  DecisionOutput output;
  int current_region_idx = -1;
  bool in_active_supply_point = false;
  int32_t candidate_id = -1;

  BT::BehaviorTreeFactory factory;
  BT::Tree tree;

  Impl(Profile prof, bool tunnel, DecisionParams p, const std::string& tree_xml_path)
      : profile(std::move(prof)), enable_tunnel(tunnel), params(p)
  {
    const auto& tbl = active_table();
    const auto homes = points_with_property(tbl, Property::Home);
    if (homes.size() != 1)
    {
      throw std::invalid_argument("DecisionEngine 要求所选点表恰好包含 1 个 home 点");
    }
    home_point = homes.front();

    const auto retakes = points_with_property(tbl, Property::Retake);
    if (!retakes.empty()) retake_point = retakes.front();

    const auto outposts = points_with_property(tbl, Property::Outpost);
    if (!outposts.empty()) outpost_point = outposts.front();

    patrol_points = points_with_property(tbl, Property::Patrol);

    for (const auto& pt : tbl.points)
    {
      if (pt.property == Property::OwnOutpostGain || pt.property == Property::EnemyOutpostGain)
      {
        outpost_gain_points.push_back(&pt);
      }
    }

    register_nodes();
    const std::string xml_path = tree_xml_path.empty() ? std::string(BBT_DECISION_TREE_PATH) : tree_xml_path;
    tree = factory.createTreeFromFile(xml_path);
  }

  const PointTable& active_table() const { return table(profile, enable_tunnel); }

  bool outpost_gain_available(Property prop) const
  {
    if (!profile.enable_outpost || !input.has_referee_data) return false;
    if (prop == Property::OwnOutpostGain)
    {
      return state.last_own_outpost_known && state.last_own_outpost_ctrl == kOutpostCtrlOwnFull;
    }
    if (prop == Property::EnemyOutpostGain)
    {
      return state.last_enemy_outpost_known && state.last_enemy_outpost_ctrl == kOutpostCtrlOwnFull;
    }
    return false;
  }

  bool is_at_active_supply_point() const
  {
    if (state.active_target_id < 0 || !state.active_target_reached) return false;
    if (!is_supply_property(state.active_target_property)) return false;
    if (state.active_target_property == Property::Home) return true;
    return outpost_gain_available(state.active_target_property);
  }

  void commit_target(const Point& pt)
  {
    state.active_target_id = pt.id;
    state.active_target_property = pt.property;
    state.active_target_since_sec = input.now_sec;
    state.active_target_reached = false;
    state.active_target_reached_sec = 0.0;
    state.pending_candidate_id = -1;
    state.pending_candidate_streak = 0;
    state.arrived_outpost_damage_base.reset();
    state.retaliation_free_fire = false;
  }

  // ---- BT 节点实现 ----

  BT::NodeStatus read_and_prepare_tick()
  {
    output = DecisionOutput{};
    candidate_id = -1;

    current_region_idx = input.has_pose ? classify(profile, input.pose_xy) : -1;

    if (input.has_referee_data && input.referee_alive)
    {
      if (input.own_outpost_known)
      {
        state.last_own_outpost_known = true;
        state.last_own_outpost_hp = input.own_outpost_hp;
        state.last_own_outpost_ctrl = input.own_outpost_ctrl;
      }
      else
      {
        state.last_own_outpost_known = false;
      }
      if (input.enemy_outpost_known)
      {
        state.last_enemy_outpost_known = true;
        state.last_enemy_outpost_ctrl = input.enemy_outpost_ctrl;
      }
      else
      {
        state.last_enemy_outpost_known = false;
      }
    }

    // 操作手接管（nav_phase == 3）或过洞（nav_phase == 2）期间，清掉已到点锁存，允许归位后重发目标并避免误判仍在补给点。
    if (input.nav_phase == kNavPhaseOperator || input.nav_phase == kNavPhaseTunnel)
    {
      state.active_target_reached = false;
      state.active_target_reached_sec = 0.0;
      state.arrived_outpost_damage_base.reset();
      state.retaliation_free_fire = false;
    }
    else if (state.active_target_id >= 0 && input.nav_succeeded_target_id.has_value() &&
             *input.nav_succeeded_target_id == state.active_target_id)
    {
      // 同步 B 的最终点到达（SUCCEEDED），到点状态锁存直到换目标、操作手接管或退出比赛。
      if (!state.active_target_reached)
      {
        state.active_target_reached = true;
        state.active_target_reached_sec = input.now_sec;
        if (is_outpost_task_property(state.active_target_property))
        {
          state.arrived_outpost_damage_base = input.injury_total_damage;
          state.retaliation_free_fire = false;
        }
      }
    }

    in_active_supply_point = is_at_active_supply_point();
    if (!in_active_supply_point)
    {
      state.has_last_local_ammo_req = false;
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus is_match_running() const
  {
    return (input.game_progress == kGameProgressInMatch) ? BT::NodeStatus::SUCCESS
                                                         : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus update_home_latch()
  {
    if (!input.has_referee_data || !input.referee_alive)
    {
      return BT::NodeStatus::SUCCESS;
    }

    const bool hp_known = input.max_hp > 0;
    const double hp_ratio = hp_known ? (static_cast<double>(input.hp) / static_cast<double>(input.max_hp)) : 1.0;
    const bool low_hp = hp_known && (hp_ratio < params.hp_low_ratio);
    const bool hp_ok = !hp_known || (hp_ratio >= params.hp_high_ratio);

    const bool ammo_monitored = profile.monitor_ammo && input.ammo_known;
    const bool low_ammo = ammo_monitored && (input.ammo < params.ammo_low);
    const bool ammo_ok = !ammo_monitored || (input.ammo >= params.ammo_high);

    if (low_ammo)
    {
      state.ammo_low_latched = true;
    }
    else if (ammo_ok)
    {
      state.ammo_low_latched = false;
    }

    if (!state.home_latch && (low_hp || low_ammo))
    {
      state.home_latch = true;
    }
    else if (state.home_latch && hp_ok && ammo_ok)
    {
      state.home_latch = false;
      state.ammo_low_latched = false;
    }

    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus try_local_ammo()
  {
    if (!profile.monitor_ammo || !input.has_referee_data || !input.referee_alive ||
        !input.ammo_known || !in_active_supply_point || input.referee_request_in_flight)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (input.ammo >= params.ammo_high)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (state.active_target_property == Property::Home &&
        (input.now_sec - state.active_target_reached_sec) < params.home_free_ammo_wait_sec)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (state.has_last_local_ammo_req &&
        (input.now_sec - state.last_local_ammo_req_sec) < params.local_ammo_cooldown_sec)
    {
      return BT::NodeStatus::FAILURE;
    }

    // 10 金币 10 发，一次补足到 ammo_high（向上取整到 10 的倍数），金币与队伍余量不足时按 10 的倍数尽量买。
    const int need = params.ammo_high - input.ammo;
    const int desired = ((need + 9) / 10) * 10;
    const int affordable = (static_cast<int>(input.gold) / 10) * 10;
    int amount = std::min(desired, affordable);
    if (input.team_allowance_known)
    {
      const int allowance = (static_cast<int>(input.team_allowance_left) / 10) * 10;
      amount = std::min(amount, allowance);
    }
    if (amount < 10)
    {
      return BT::NodeStatus::FAILURE;
    }

    output.referee_intent = RefereeBuyIntent{RefereeOperation::LocalAmmo, static_cast<uint16_t>(amount)};
    state.has_last_local_ammo_req = true;
    state.last_local_ammo_req_sec = input.now_sec;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus try_remote_ammo()
  {
    if (!profile.remote_ammo || !input.has_referee_data || !input.referee_alive ||
        !input.ammo_known || in_active_supply_point || input.referee_request_in_flight)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (input.ammo >= params.remote_ammo_threshold || !input.out_of_combat ||
        !input.can_remote_ammo || static_cast<int>(input.gold) < params.remote_ammo_min_gold)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (state.has_last_remote_ammo_req &&
        (input.now_sec - state.last_remote_ammo_req_sec) < params.buy_cooldown_sec)
    {
      return BT::NodeStatus::FAILURE;
    }

    output.referee_intent = RefereeBuyIntent{RefereeOperation::RemoteAmmo, 0};
    state.has_last_remote_ammo_req = true;
    state.last_remote_ammo_req_sec = input.now_sec;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus is_home_latch_active() const
  {
    return state.home_latch ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus pick_supply_target()
  {
    state.patrol_entry_id = -1;

    // 如果已经站在可用的前哨增益点上（例如补完弹但血还没回到 60%），留在原地等锁存解除。
    if (in_active_supply_point &&
        (state.active_target_property == Property::OwnOutpostGain ||
         state.active_target_property == Property::EnemyOutpostGain))
    {
      candidate_id = state.active_target_id;
      return BT::NodeStatus::SUCCESS;
    }

    // 2.5 节去向表：
    // 1. 只缺血（未触发低弹锁存）-> home 点
    // 2. 缺弹，且本车与可用前哨增益点在同一区域 -> 取点表顺序靠前的可用前哨增益点
    // 3. 其余情况 -> home 点
    if (state.ammo_low_latched && profile.enable_outpost && current_region_idx >= 0)
    {
      for (const Point* pt : outpost_gain_points)
      {
        if (!outpost_gain_available(pt->property)) continue;
        if (region_index(profile, pt->region) == current_region_idx)
        {
          candidate_id = pt->id;
          return BT::NodeStatus::SUCCESS;
        }
      }
    }

    candidate_id = home_point->id;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus is_outpost_enabled() const
  {
    return profile.enable_outpost ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus need_retake() const
  {
    if (!input.has_referee_data || !state.last_own_outpost_known)
    {
      return BT::NodeStatus::FAILURE;
    }
    const bool need = (state.last_own_outpost_hp == 0) ||
                      (state.last_own_outpost_ctrl != kOutpostCtrlOwnFull);
    return need ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus pick_retake_point()
  {
    if (!retake_point) return BT::NodeStatus::FAILURE;
    state.patrol_entry_id = -1;
    candidate_id = retake_point->id;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus need_outpost() const
  {
    if (!input.has_referee_data || !state.last_enemy_outpost_known)
    {
      return BT::NodeStatus::FAILURE;
    }
    const bool need = (state.last_enemy_outpost_ctrl != kOutpostCtrlOwnFull);
    return need ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus pick_outpost_point()
  {
    if (!outpost_point) return BT::NodeStatus::FAILURE;
    state.patrol_entry_id = -1;
    candidate_id = outpost_point->id;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus pick_patrol_or_home_fallback()
  {
    if (patrol_points.empty())
    {
      state.patrol_entry_id = -1;
      candidate_id = home_point->id;
      return BT::NodeStatus::SUCCESS;
    }

    // 检查当前生效目标是否已在巡逻环中
    int active_patrol_idx = -1;
    for (size_t i = 0; i < patrol_points.size(); ++i)
    {
      if (patrol_points[i]->id == state.active_target_id)
      {
        active_patrol_idx = static_cast<int>(i);
        break;
      }
    }

    if (active_patrol_idx >= 0)
    {
      state.patrol_entry_id = -1;
      const bool dwell_expired =
          (input.now_sec - state.active_target_since_sec) >= params.patrol_dwell_sec;
      if (state.active_target_reached || dwell_expired)
      {
        const size_t next_idx = (static_cast<size_t>(active_patrol_idx) + 1) % patrol_points.size();
        candidate_id = patrol_points[next_idx]->id;
      }
      else
      {
        candidate_id = patrol_points[static_cast<size_t>(active_patrol_idx)]->id;
      }
      return BT::NodeStatus::SUCCESS;
    }

    // 首次进入巡逻或当前生效目标不在巡逻点之中：选最近巡逻点（无位姿取第一个）。
    if (state.patrol_entry_id < 0 || !find_point(active_table(), state.patrol_entry_id))
    {
      const Point* chosen = patrol_points.front();
      if (input.has_pose)
      {
        double best_d2 = std::numeric_limits<double>::infinity();
        for (const Point* pt : patrol_points)
        {
          const double d2 = dist_sq(input.pose_xy, pt->xy);
          if (d2 < best_d2)
          {
            best_d2 = d2;
            chosen = pt;
          }
        }
      }
      state.patrol_entry_id = chosen->id;
    }

    candidate_id = state.patrol_entry_id;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus apply_target_debounce_and_commit()
  {
    const Point* candidate_pt = find_point(active_table(), candidate_id);
    if (!candidate_pt)
    {
      return BT::NodeStatus::FAILURE;
    }

    if (state.active_target_id < 0)
    {
      // 普通自主目标首次建立时立即生效
      commit_target(*candidate_pt);
    }
    else if (candidate_id == state.active_target_id)
    {
      // 相同目标不重置生效时间，清零候选防抖计数
      state.pending_candidate_id = -1;
      state.pending_candidate_streak = 0;
    }
    else
    {
      if (candidate_id == state.pending_candidate_id)
      {
        ++state.pending_candidate_streak;
      }
      else
      {
        state.pending_candidate_id = candidate_id;
        state.pending_candidate_streak = 1;
      }

      const bool hold_satisfied =
          state.active_target_reached ||
          ((input.now_sec - state.active_target_since_sec) >= params.debounce_min_hold_sec);
      if (state.pending_candidate_streak >= params.debounce_frames && hold_satisfied)
      {
        commit_target(*candidate_pt);
      }
    }

    output.has_nav_goal = true;
    output.target_point_id = state.active_target_id;
    output.route_point_ids.clear();
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus compute_aim_intent()
  {
    // 过洞期间（phase 2）抑制开火
    if (input.nav_phase == kNavPhaseTunnel)
    {
      output.aim_intent = kAimHoldFire;
      return BT::NodeStatus::SUCCESS;
    }

    // 未收到裁判数据时不开火；比赛中裁判链路失效时交给自瞄自由开火
    if (!input.has_referee_data)
    {
      output.aim_intent = kAimHoldFire;
      return BT::NodeStatus::SUCCESS;
    }
    if (!input.referee_alive)
    {
      output.aim_intent = kAimFreeFire;
      return BT::NodeStatus::SUCCESS;
    }

    // 到达 retake / outpost 后优先打对应阵地前哨；累计受伤比到点时多 120 则改自由开火（离开前不切回）
    if (state.active_target_reached && is_outpost_task_property(state.active_target_property))
    {
      if (!state.retaliation_free_fire && state.arrived_outpost_damage_base.has_value())
      {
        if (input.injury_total_damage < *state.arrived_outpost_damage_base)
        {
          // 复活后裁判累计总伤归零，重新对齐当前基准
          state.arrived_outpost_damage_base = input.injury_total_damage;
        }
        const int64_t delta = input.injury_total_damage - *state.arrived_outpost_damage_base;
        if (delta >= params.outpost_retaliation_damage)
        {
          state.retaliation_free_fire = true;
        }
      }

      if (state.retaliation_free_fire)
      {
        output.aim_intent = kAimFreeFire;
      }
      else if (state.active_target_property == Property::Retake)
      {
        output.aim_intent = kAimOwnOutpost;
      }
      else
      {
        output.aim_intent = kAimEnemyOutpost;
      }
      return BT::NodeStatus::SUCCESS;
    }

    output.aim_intent = kAimFreeFire;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus enter_standby()
  {
    state.home_latch = false;
    state.ammo_low_latched = false;
    state.active_target_id = -1;
    state.active_target_property = Property::Home;
    state.active_target_since_sec = 0.0;
    state.active_target_reached = false;
    state.active_target_reached_sec = 0.0;
    state.last_own_outpost_known = false;
    state.last_own_outpost_hp = 0;
    state.last_own_outpost_ctrl = 0;
    state.last_enemy_outpost_known = false;
    state.last_enemy_outpost_ctrl = 0;
    state.pending_candidate_id = -1;
    state.pending_candidate_streak = 0;
    state.patrol_entry_id = -1;
    state.arrived_outpost_damage_base.reset();
    state.retaliation_free_fire = false;
    state.has_last_remote_ammo_req = false;
    state.has_last_local_ammo_req = false;

    output.has_nav_goal = false;
    output.target_point_id = -1;
    output.route_point_ids.clear();
    output.referee_intent = RefereeBuyIntent{};
    output.aim_intent = kAimHoldFire;
    return BT::NodeStatus::SUCCESS;
  }

  void register_nodes()
  {
    factory.registerSimpleAction("ReadAndPrepareTick", [this](BT::TreeNode&) { return read_and_prepare_tick(); });
    factory.registerSimpleCondition("IsMatchRunning", [this](BT::TreeNode&) { return is_match_running(); });
    factory.registerSimpleAction("UpdateHomeLatch", [this](BT::TreeNode&) { return update_home_latch(); });
    factory.registerSimpleAction("TryLocalAmmo", [this](BT::TreeNode&) { return try_local_ammo(); });
    factory.registerSimpleAction("TryRemoteAmmo", [this](BT::TreeNode&) { return try_remote_ammo(); });
    factory.registerSimpleCondition("IsHomeLatchActive", [this](BT::TreeNode&) { return is_home_latch_active(); });
    factory.registerSimpleAction("PickSupplyTarget", [this](BT::TreeNode&) { return pick_supply_target(); });
    factory.registerSimpleCondition("IsOutpostEnabled", [this](BT::TreeNode&) { return is_outpost_enabled(); });
    factory.registerSimpleCondition("NeedRetake", [this](BT::TreeNode&) { return need_retake(); });
    factory.registerSimpleAction("PickRetakePoint", [this](BT::TreeNode&) { return pick_retake_point(); });
    factory.registerSimpleCondition("NeedOutpost", [this](BT::TreeNode&) { return need_outpost(); });
    factory.registerSimpleAction("PickOutpostPoint", [this](BT::TreeNode&) { return pick_outpost_point(); });
    factory.registerSimpleAction("PickPatrolOrHomeFallback",
                                 [this](BT::TreeNode&) { return pick_patrol_or_home_fallback(); });
    factory.registerSimpleAction("ApplyTargetDebounceAndCommit",
                                 [this](BT::TreeNode&) { return apply_target_debounce_and_commit(); });
    factory.registerSimpleAction("ComputeAimIntent", [this](BT::TreeNode&) { return compute_aim_intent(); });
    factory.registerSimpleAction("EnterStandby", [this](BT::TreeNode&) { return enter_standby(); });
  }
};

DecisionEngine::DecisionEngine(Profile profile, bool enable_tunnel, DecisionParams params,
                               const std::string& tree_xml_path)
    : impl_(std::make_unique<Impl>(std::move(profile), enable_tunnel, params, tree_xml_path))
{
}

DecisionEngine::~DecisionEngine() = default;

DecisionOutput DecisionEngine::tick(const DecisionInput& input)
{
  impl_->input = input;
  impl_->tree.tickOnce();
  DecisionOutput& out = impl_->output;
  out.cue_intent = AimCueIntent{};
  const AimIntent& aim = out.aim_intent;
  if (aim.target_type == kAimTargetOutpost && !aim.free_fire && aim.fire &&
      aim.target_id >= 0 && aim.target_id <= 1 && input.has_pose &&
      std::isfinite(input.pose_xy.x) && std::isfinite(input.pose_xy.y) &&
      impl_->profile.has_outposts)
  {
    const Vec2 post = impl_->profile.outposts[static_cast<size_t>(aim.target_id)];
    const double dx = post.x - input.pose_xy.x;
    const double dy = post.y - input.pose_xy.y;
    if (std::isfinite(dx) && std::isfinite(dy) && std::hypot(dx, dy) >= 1e-4)
    {
      double yaw = std::atan2(dy, dx);
      yaw = std::remainder(yaw, 2.0 * 3.14159265358979323846);
      if (yaw <= -3.14159265358979323846) yaw += 2.0 * 3.14159265358979323846;
      out.cue_intent.valid = true;
      out.cue_intent.target_yaw = yaw;
    }
  }
  return out;
}

const DecisionState& DecisionEngine::state() const { return impl_->state; }

}  // namespace bbt_decide
