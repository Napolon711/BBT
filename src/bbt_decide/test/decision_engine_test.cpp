// 决策 D 单元测试（docs/refactor-plan.md 第 2 步）：
// 按规则分组验证：参数加载、回家锁存、补血补弹去向表、买弹规则、前哨去向表、
// 巡逻顺序与防抖、自瞄意图与反击受伤累计、开关关闭时不发请求及无前哨地图适配。
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include "bbt_decide/decision_engine.hpp"

using namespace bbt_decide;
#define CHECK(x)                                                               \
  do                                                                           \
  {                                                                            \
    if (!(x))                                                                  \
      throw std::runtime_error(std::string(__FILE__) + ":" +                   \
                               std::to_string(__LINE__) + ": " #x);            \
  } while (0)

namespace
{
constexpr AimIntent kHoldFire{0, 0, false, false};
constexpr AimIntent kFreeFire{0, 0, true, true};
constexpr AimIntent kOwnOutpost{2, 0, true, false};
constexpr AimIntent kEnemyOutpost{2, 1, true, false};

// UC 过洞表里的典型点坐标（decision 坐标系）
constexpr Vec2 kPoseOwnLow{2.61, 1.52};  // home 100，在 own_low
constexpr Vec2 kPoseMid{14.0, 7.5};      // 中央高地 mid

Profile load_uc(bool enable_tunnel)
{
  Profile profile;
  std::string error;
  const std::string path = std::string(SRC_DIR) + "/config/maps.yaml";
  if (!load_maps(path, "UC", enable_tunnel, profile, error))
  {
    throw std::runtime_error("load_maps failed: " + error);
  }
  return profile;
}

DecisionParams load_shipped_params()
{
  DecisionParams params;
  std::string error;
  const std::string path = std::string(SRC_DIR) + "/config/decision_params.yaml";
  if (!load_decision_params(path, params, error))
  {
    throw std::runtime_error("load_decision_params failed: " + error);
  }
  return params;
}

// 构造一个比赛进行中、满血满弹、前哨安好、位于 own_low 的基准输入。
DecisionInput make_match_input(double now_sec = 0.0)
{
  DecisionInput in;
  in.now_sec = now_sec;
  in.has_referee_data = true;
  in.referee_alive = true;
  in.game_progress = 4;
  in.hp = 400;
  in.max_hp = 400;
  in.ammo_known = true;
  in.ammo = 200;
  in.gold = 300;
  in.out_of_combat = false;
  in.injury_total_damage = 0;
  in.own_outpost_known = true;
  in.own_outpost_hp = 1500;
  in.own_outpost_ctrl = 0;
  in.enemy_outpost_known = true;
  in.enemy_outpost_ctrl = 0;
  in.has_pose = true;
  in.pose_xy = kPoseOwnLow;
  in.nav_phase = 1;
  return in;
}

// 连续推进 N 帧（默认步进 0.05s = 20 Hz）。
DecisionOutput tick_n(DecisionEngine& engine, DecisionInput in, int count, double dt = 0.05)
{
  DecisionOutput out;
  for (int i = 0; i < count; ++i)
  {
    out = engine.tick(in);
    in.now_sec += dt;
  }
  return out;
}

// 构造一个简化无前哨地图（类 UL：enable_outpost=false, monitor_ammo=false, remote_ammo=false）。
Profile make_ul_like_profile(bool with_patrol = true)
{
  Profile prof;
  prof.name = "UL_TEST";
  prof.monitor_ammo = false;
  prof.remote_ammo = false;
  prof.enable_outpost = false;
  prof.enable_base_gain = false;
  prof.enable_fortress_gain = false;
  prof.regions.push_back(Region{"arena", {{{0.0, 0.0}, {12.0, 0.0}, {12.0, 8.0}, {0.0, 8.0}}}});
  auto& tbl = prof.tables[0];
  tbl.points.push_back(Point{1, Property::Home, {1.0, 1.0}, "arena"});
  if (with_patrol)
  {
    tbl.points.push_back(Point{10, Property::Patrol, {4.0, 4.0}, "arena"});
    tbl.points.push_back(Point{20, Property::Patrol, {8.0, 4.0}, "arena"});
    tbl.points.push_back(Point{30, Property::Patrol, {8.0, 6.0}, "arena"});
  }
  return prof;
}

// 1. 参数加载与非法参数校验
void test_decision_params_loading()
{
  const auto params = load_shipped_params();
  CHECK(std::abs(params.hp_low_ratio - 0.30) < 1e-9);
  CHECK(std::abs(params.hp_high_ratio - 0.60) < 1e-9);
  CHECK(params.ammo_low == 50);
  CHECK(params.ammo_high == 150);
  CHECK(params.remote_ammo_threshold == 30);
  CHECK(params.remote_ammo_min_gold == 200);
  CHECK(std::abs(params.buy_cooldown_sec - 10.0) < 1e-9);
  CHECK(std::abs(params.local_ammo_cooldown_sec - 2.0) < 1e-9);
  CHECK(std::abs(params.home_free_ammo_wait_sec - 1.0) < 1e-9);
  CHECK(params.outpost_retaliation_damage == 120);
  CHECK(std::abs(params.patrol_dwell_sec - 15.0) < 1e-9);
  CHECK(params.debounce_frames == 3);
  CHECK(std::abs(params.debounce_min_hold_sec - 2.0) < 1e-9);

  // 非法阈值必须拒绝
  char tmp[] = "/tmp/bbt_params_XXXXXX";
  const int fd = mkstemp(tmp);
  CHECK(fd >= 0);
  close(fd);
  {
    std::ofstream out(tmp);
    out << "hp_low_ratio: 0.70\nhp_high_ratio: 0.60\n";
  }
  DecisionParams bad;
  std::string err;
  CHECK(!load_decision_params(tmp, bad, err));
  std::remove(tmp);
}

// 2. 回家锁存规则（2.2 节）
void test_home_latch_rules()
{
  DecisionEngine engine(load_uc(true), true, load_shipped_params());

  // 初始满血满弹不锁存
  auto in = make_match_input(0.0);
  engine.tick(in);
  CHECK(!engine.state().home_latch);

  // 血量低于 30%（119/400 = 29.75%）触发锁存
  in.now_sec = 0.05;
  in.hp = 119;
  engine.tick(in);
  CHECK(engine.state().home_latch);

  // 血量回到 59% 不解除
  in.now_sec = 0.10;
  in.hp = 236;
  engine.tick(in);
  CHECK(engine.state().home_latch);

  // 血量回到 60% 但弹量只有 149（<150）仍不解除（血弹须同时恢复）
  in.now_sec = 0.15;
  in.hp = 240;
  in.ammo = 149;
  engine.tick(in);
  CHECK(engine.state().home_latch);

  // 弹量恢复到 150（无需先到 home 点），锁存解除
  in.now_sec = 0.20;
  in.ammo = 150;
  engine.tick(in);
  CHECK(!engine.state().home_latch);

  // 低弹量（49 < 50）触发锁存
  in.now_sec = 0.25;
  in.hp = 400;
  in.ammo = 49;
  engine.tick(in);
  CHECK(engine.state().home_latch);
  CHECK(engine.state().ammo_low_latched);

  // 弹量未知：不阻止已恢复血量的解除；也不单独触发低弹锁存
  in.now_sec = 0.30;
  in.ammo_known = false;
  in.ammo = 0;
  engine.tick(in);
  CHECK(!engine.state().home_latch);

  in.now_sec = 0.35;
  in.hp = 400;
  in.ammo_known = false;
  in.ammo = 0;
  engine.tick(in);
  CHECK(!engine.state().home_latch);

  // 比赛外待机清零锁存
  in.now_sec = 0.40;
  in.hp = 50;
  engine.tick(in);
  CHECK(engine.state().home_latch);
  in.now_sec = 0.45;
  in.game_progress = 5;
  const auto standby = engine.tick(in);
  CHECK(!engine.state().home_latch);
  CHECK(!standby.has_nav_goal);
  CHECK(standby.aim_intent == kHoldFire);
}

// 3. 补血补弹去向表（2.5 节）
void test_supply_destination_table()
{
  const auto params = load_shipped_params();

  // Case A: 在 mid，只缺血（HP < 30%, 弹量足）-> 回 home (100)
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.hp = 100;
    in.ammo = 200;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 100);
  }

  // Case B: 在 mid，缺弹，己方与对方前哨均完全控制 -> 取表序靠前的 201
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.ammo = 40;
    in.own_outpost_ctrl = 0;
    in.enemy_outpost_ctrl = 0;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 201);
  }

  // Case C: 在 mid，缺弹，己方未完全控制、对方被我方完全控制 -> 去 203
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.ammo = 40;
    in.own_outpost_ctrl = 1;
    in.enemy_outpost_ctrl = 0;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 203);
  }

  // Case D: 在 mid，缺弹，两边都不是我方完全控制 -> 回 home (100)
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.ammo = 40;
    in.own_outpost_ctrl = 2;
    in.enemy_outpost_ctrl = 1;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 100);
  }

  // Case E: 不在 mid（在 own_low），缺弹，即使己方前哨完全控制 -> 回 home (100)
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseOwnLow;
    in.ammo = 40;
    in.own_outpost_ctrl = 0;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 100);
  }

  // Case F: 在 mid，既缺血又缺弹 -> 去 201；到了 201 补完弹但血还没回到 60% -> 留在 201 等回血
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.hp = 100;   // 25%
    in.ammo = 40;
    auto out = engine.tick(in);
    CHECK(out.target_point_id == 201);

    // 到达 201，触发本地换弹补足到 150 发（需要 110 发）
    in.now_sec = 3.0;
    in.nav_succeeded_target_id = 201;
    out = engine.tick(in);
    CHECK(out.referee_intent.operation == RefereeOperation::LocalAmmo);
    CHECK(out.referee_intent.ammo_amount == 110);

    // 弹已补到 150，血才 50% -> 仍锁存且留在 201 等回到 60%
    in.now_sec = 4.0;
    in.nav_succeeded_target_id.reset();
    in.ammo = 150;
    in.hp = 200;
    out = tick_n(engine, in, 5);
    CHECK(engine.state().home_latch);
    CHECK(out.target_point_id == 201);

    // 此时若己方前哨失控 -> 不再可用，经 3 帧防抖退回 home (100)
    in.now_sec = 5.0;
    in.own_outpost_ctrl = 2;
    out = tick_n(engine, in, 3);
    CHECK(out.target_point_id == 100);
  }

  // Case G: UC 不过洞表没有前哨增益点，即使在 mid 缺弹也自然回 home (100)
  {
    DecisionEngine engine(load_uc(false), false, params);
    auto in = make_match_input(0.0);
    in.pose_xy = kPoseMid;
    in.ammo = 40;
    in.own_outpost_ctrl = 0;
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 100);
  }
}

// 4. 买弹规则（本地换弹 + 远程换弹 + 冷却 + 在补给点不远程买）
void test_ammo_purchasing()
{
  DecisionEngine engine(load_uc(true), true, load_shipped_params());

  // 路上：弹 25 (<30)，未脱战 -> 不买
  auto in = make_match_input(0.0);
  in.ammo = 25;
  in.gold = 250;
  in.out_of_combat = false;
  auto out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 路上：脱战但金币 199 (<200) -> 不买
  in.now_sec = 1.0;
  in.out_of_combat = true;
  in.gold = 199;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 路上：无远程资格（can_remote_ammo=false）-> 不买
  in.now_sec = 1.5;
  in.gold = 200;
  in.can_remote_ammo = false;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 路上：脱战、弹 25 (<30)、金币 200、有资格 -> 发 REMOTE_AMMO
  in.now_sec = 2.0;
  in.can_remote_ammo = true;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::RemoteAmmo);
  CHECK(out.referee_intent.ammo_amount == 0);

  // 10s 冷却内不重发
  in.now_sec = 11.9;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 满 10s 但上一个请求仍在途（in-flight）-> 不发
  in.now_sec = 12.1;
  in.referee_request_in_flight = true;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 请求结束且过 10s -> 再次可发
  in.now_sec = 12.2;
  in.referee_request_in_flight = false;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::RemoteAmmo);

  // 到达 home 点瞬间（未满 home_free_ammo_wait_sec=1.0s）：先等待补给区免费领弹，不发 LOCAL_AMMO 也不远程买
  in.now_sec = 25.0;
  in.nav_succeeded_target_id = 100;
  in.out_of_combat = false;
  in.ammo = 23;
  in.gold = 300;
  in.team_allowance_known = true;
  in.team_allowance_left = 105;  // 限制最多买 100 发
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 到 home 满 1.0s 后触发 LOCAL_AMMO（按 team_allowance_left 截断到 100 发），且不要求脱战
  in.now_sec = 26.0;
  in.nav_succeeded_target_id.reset();
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::LocalAmmo);
  CHECK(out.referee_intent.ammo_amount == 100);

  // 经过 local_ammo_cooldown_sec=2.0s 且队伍余量充足时可再次本地补足
  in.now_sec = 28.0;
  in.ammo = 123;
  in.team_allowance_left = 500;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::LocalAmmo);
  CHECK(out.referee_intent.ammo_amount == 30);

  // 站在 home 点且金币不足买本地换弹（gold = 0），即使脱战且过了冷却也不能远程买
  in.now_sec = 40.0;
  in.ammo = 23;
  in.out_of_combat = true;
  in.gold = 0;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 比赛结束进待机后立即开下一局（间隔 < 10s）：远程买弹冷却应已清零
  in.now_sec = 41.0;
  in.game_progress = 5;
  engine.tick(in);
  in.now_sec = 42.0;
  in.game_progress = 4;
  in.pose_xy = kPoseOwnLow;
  in.ammo = 20;
  in.gold = 300;
  in.out_of_combat = true;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::RemoteAmmo);
}

// 5. 前哨去向表（2.3 节），同时覆盖 UC 过洞表（30/114）和 UC 不过洞表（307/308）
void test_outpost_destination_table()
{
  const auto params = load_shipped_params();

  auto verify_table = [&](bool enable_tunnel, int expected_retake, int expected_outpost) {
    // 己方血=0 且控制码=0 -> 仍去 retake（区别于旧版）
    {
      DecisionEngine engine(load_uc(enable_tunnel), enable_tunnel, params);
      auto in = make_match_input(0.0);
      in.own_outpost_hp = 0;
      in.own_outpost_ctrl = 0;
      const auto out = engine.tick(in);
      CHECK(out.target_point_id == expected_retake);
    }

    // 己方临时控制(1) + 对方未控制(2) -> 己方 retake 优先
    {
      DecisionEngine engine(load_uc(enable_tunnel), enable_tunnel, params);
      auto in = make_match_input(0.0);
      in.own_outpost_hp = 500;
      in.own_outpost_ctrl = 1;
      in.enemy_outpost_ctrl = 2;
      const auto out = engine.tick(in);
      CHECK(out.target_point_id == expected_retake);

      // 己方恢复安好后，经防抖切到对方 outpost
      in.now_sec = 2.5;
      in.own_outpost_hp = 1500;
      in.own_outpost_ctrl = 0;
      const auto switched = tick_n(engine, in, 3);
      CHECK(switched.target_point_id == expected_outpost);
    }

    // 己方安好、对方控制码=1 且血量=0 -> 仍去 outpost（与对方血量无关）
    {
      DecisionEngine engine(load_uc(enable_tunnel), enable_tunnel, params);
      auto in = make_match_input(0.0);
      in.enemy_outpost_ctrl = 1;
      const auto out = engine.tick(in);
      CHECK(out.target_point_id == expected_outpost);
    }

    // 未知状态不当作失守 -> 落入巡逻（不选 retake/outpost）
    {
      DecisionEngine engine(load_uc(enable_tunnel), enable_tunnel, params);
      auto in = make_match_input(0.0);
      in.own_outpost_known = false;
      in.own_outpost_hp = 0;
      in.own_outpost_ctrl = 2;
      in.enemy_outpost_known = false;
      in.enemy_outpost_ctrl = 2;
      const auto out = engine.tick(in);
      CHECK(out.target_point_id != expected_retake);
      CHECK(out.target_point_id != expected_outpost);
    }

    // 回家锁存成立时优先回家，覆盖前哨候选
    {
      DecisionEngine engine(load_uc(enable_tunnel), enable_tunnel, params);
      auto in = make_match_input(0.0);
      in.hp = 80;
      in.own_outpost_ctrl = 2;
      const auto out = engine.tick(in);
      CHECK(out.target_point_id == 100);
    }
  };

  verify_table(true, 30, 114);
  verify_table(false, 307, 308);
}

// 6. 巡逻顺序、到点/15秒切点与目标防抖（2.4 节）
void test_patrol_order_and_debounce()
{
  const auto params = load_shipped_params();

  // UC 过洞表巡逻顺序：28 -> 40 -> 70 -> 101 -> 28（无位姿从第 1 个 28 开始）
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.has_pose = false;

    // 首次建立立即生效
    auto out = engine.tick(in);
    CHECK(out.target_point_id == 28);

    // 到达 28 后，2 帧内仍保持 28，第 3 帧切到 40（已到达不需等满 2s）
    in.now_sec = 0.50;
    in.nav_succeeded_target_id = 28;
    out = engine.tick(in);
    CHECK(out.target_point_id == 28);
    in.now_sec = 0.55;
    in.nav_succeeded_target_id.reset();  // 到达状态已锁存
    out = engine.tick(in);
    CHECK(out.target_point_id == 28);
    in.now_sec = 0.60;
    out = engine.tick(in);
    CHECK(out.target_point_id == 40);

    // 40 未到达，14.9s 不切；满 15s 后连续 3 帧切到 70
    in.now_sec = 15.5;  // 距 0.60 仅 14.9s
    out = tick_n(engine, in, 3, 0.01);
    CHECK(out.target_point_id == 40);

    in.now_sec = 15.65;  // 距 0.60 超过 15.0s
    out = tick_n(engine, in, 3, 0.05);
    CHECK(out.target_point_id == 70);

    // 70 到达 -> 101 -> 到达 -> 回到 28
    in.now_sec = 16.0;
    in.nav_succeeded_target_id = 70;
    out = tick_n(engine, in, 3);
    CHECK(out.target_point_id == 101);

    in.now_sec = 17.0;
    in.nav_succeeded_target_id = 101;
    out = tick_n(engine, in, 3);
    CHECK(out.target_point_id == 28);
  }

  // 有位姿进入巡逻时选最近的巡逻点（UC 不过洞表 301-306，站在 305 附近应首帧选 305）
  {
    DecisionEngine engine(load_uc(false), false, params);
    auto in = make_match_input(0.0);
    in.pose_xy = {9.17, 4.73};  // 305 的坐标
    auto out = engine.tick(in);
    CHECK(out.target_point_id == 305);

    // 未到达且未满 2s 时，即使更高优先级 retake 连续 3 帧也不立即切换，满 2s 后立刻切换
    in.own_outpost_ctrl = 2;
    in.now_sec = 0.5;
    out = tick_n(engine, in, 5, 0.05);  // 到 0.70s < 2.0s
    CHECK(out.target_point_id == 305);

    in.now_sec = 2.05;
    out = engine.tick(in);
    CHECK(out.target_point_id == 307);
  }

  // 无 patrol 点时退选 home，且不建立回家锁存
  {
    DecisionEngine engine(make_ul_like_profile(false), false, params);
    auto in = make_match_input(0.0);
    in.pose_xy = {2.0, 2.0};
    const auto out = engine.tick(in);
    CHECK(out.has_nav_goal && out.target_point_id == 1);
    CHECK(!engine.state().home_latch);
  }
}

// 7. 自瞄意图与到点反击受伤累计（2.6 节）
void test_aim_intent_and_retaliation()
{
  DecisionEngine engine(load_uc(true), true, load_shipped_params());

  // 比赛未进行：不开火
  auto in = make_match_input(0.0);
  in.game_progress = 3;
  CHECK(engine.tick(in).aim_intent == kHoldFire);

  // 去 retake (30) 路上：自由开火
  in.game_progress = 4;
  in.now_sec = 1.0;
  in.own_outpost_ctrl = 2;
  in.injury_total_damage = 50;  // 路上挨过的打不算到点后的伤害
  auto out = engine.tick(in);
  CHECK(out.target_point_id == 30);
  CHECK(out.aim_intent == kFreeFire);

  // 过洞期间（phase 2）：抑制开火
  in.now_sec = 1.5;
  in.nav_phase = 2;
  CHECK(engine.tick(in).aim_intent == kHoldFire);

  // 到达 retake 点：切优先打己方阵地前哨 (2, 0, true, false)
  in.now_sec = 2.0;
  in.nav_phase = 1;
  in.nav_succeeded_target_id = 30;
  in.injury_total_damage = 80;  // 记下到点瞬间基准 = 80
  out = engine.tick(in);
  CHECK(out.aim_intent == kOwnOutpost);

  // 挨打累计 +119（80 + 119 = 199）：仍保持打前哨
  in.now_sec = 2.5;
  in.nav_succeeded_target_id.reset();
  in.injury_total_damage = 199;
  CHECK(engine.tick(in).aim_intent == kOwnOutpost);

  // 挨打累计 +120（80 + 120 = 200）：切自由开火；之后回血不切回
  in.now_sec = 3.0;
  in.injury_total_damage = 200;
  CHECK(engine.tick(in).aim_intent == kFreeFire);
  in.now_sec = 3.5;
  in.hp = 400;
  CHECK(engine.tick(in).aim_intent == kFreeFire);

  // 换到对方 outpost (114)：路上自由开火，到达后发 (2, 1, true, false)，伤害基准重记
  in.now_sec = 4.0;
  in.own_outpost_ctrl = 0;
  in.enemy_outpost_ctrl = 2;
  out = tick_n(engine, in, 3);
  CHECK(out.target_point_id == 114);
  CHECK(out.aim_intent == kFreeFire);

  in.now_sec = 5.0;
  in.nav_succeeded_target_id = 114;
  in.injury_total_damage = 250;  // 新基准 = 250
  CHECK(engine.tick(in).aim_intent == kEnemyOutpost);

  // 比赛中裁判链路失效：交由自瞄自由开火；未收过裁判数据：不开火
  in.now_sec = 5.5;
  in.nav_succeeded_target_id.reset();
  in.referee_alive = false;
  CHECK(engine.tick(in).aim_intent == kFreeFire);
  in.now_sec = 6.0;
  in.has_referee_data = false;
  CHECK(engine.tick(in).aim_intent == kHoldFire);
}

// 8. 开关关闭时不发请求 & 无前哨地图集成验证（类 UL）
void test_switches_off_ul_like_map()
{
  DecisionEngine engine(make_ul_like_profile(true), false, load_shipped_params());

  // 弹量 10、脱战、金币 500、两座前哨都失守，但开关全关 -> 不锁存、不买弹、不去前哨、直接巡逻
  auto in = make_match_input(0.0);
  in.pose_xy = {4.1, 4.0};  // 靠近巡逻点 10
  in.hp = 400;
  in.ammo = 10;
  in.gold = 500;
  in.out_of_combat = true;
  in.own_outpost_hp = 0;
  in.own_outpost_ctrl = 2;
  in.enemy_outpost_ctrl = 2;

  auto out = engine.tick(in);
  CHECK(!engine.state().home_latch);
  CHECK(out.target_point_id == 10);
  CHECK(out.referee_intent.operation == RefereeOperation::None);
  CHECK(out.aim_intent == kFreeFire);

  // 血量掉到 25% -> 回家锁存生效，回 home (1)
  in.now_sec = 3.0;
  in.hp = 100;
  out = tick_n(engine, in, 3);
  CHECK(engine.state().home_latch);
  CHECK(out.target_point_id == 1);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  // 到达 home，弹量仍是 10 -> monitor_ammo=false 不发 LOCAL_AMMO；血回到 60% 即解除锁存回到巡逻
  in.now_sec = 6.0;
  in.nav_succeeded_target_id = 1;
  out = engine.tick(in);
  CHECK(out.referee_intent.operation == RefereeOperation::None);

  in.now_sec = 7.0;
  in.nav_succeeded_target_id.reset();
  in.hp = 240;
  out = tick_n(engine, in, 3);
  CHECK(!engine.state().home_latch);
  CHECK(out.target_point_id == 10);
  CHECK(out.referee_intent.operation == RefereeOperation::None);
}

// 9. 操作手接管清除到点锁存、复活归零后伤害基准重计、裁判短时闪断保持前哨状态
void test_operator_takeover_revive_and_referee_flicker()
{
  const auto params = load_shipped_params();

  // 9.1 到达 retake 点后被操作手接管（nav_phase=3）：自瞄立即恢复自由开火
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.own_outpost_ctrl = 2;
    auto out = engine.tick(in);
    CHECK(out.target_point_id == 30);

    in.now_sec = 1.0;
    in.nav_succeeded_target_id = 30;
    in.injury_total_damage = 200;
    out = engine.tick(in);
    CHECK(out.aim_intent == kOwnOutpost);

    // 操作手接管 -> 到点状态清除，自瞄自由开火
    in.now_sec = 1.5;
    in.nav_succeeded_target_id.reset();
    in.nav_phase = 3;
    out = engine.tick(in);
    CHECK(!engine.state().active_target_reached);
    CHECK(out.aim_intent == kFreeFire);

    // 复活后再次到达 retake（injury_total_damage 归零，随后又累计 120 伤）
    in.now_sec = 3.0;
    in.nav_phase = 1;
    in.nav_succeeded_target_id = 30;
    in.injury_total_damage = 200;
    out = engine.tick(in);
    CHECK(out.aim_intent == kOwnOutpost);

    // 模拟复活归零后再受 50 伤 -> 基准重对齐为 50，不触发反击
    in.now_sec = 4.0;
    in.nav_succeeded_target_id.reset();
    in.injury_total_damage = 50;
    out = engine.tick(in);
    CHECK(out.aim_intent == kOwnOutpost);

    // 在 50 基础上再受 120 伤（170）-> 触发自由开火
    in.now_sec = 4.5;
    in.injury_total_damage = 170;
    out = engine.tick(in);
    CHECK(out.aim_intent == kFreeFire);
  }

  // 9.2 裁判链路短时闪断（referee_alive=false）：沿用最后已知前哨状态，不踢走正在打前哨或前哨补给的车；
  //     但当 referee_alive=true 且前哨转为未知（*_outpost_known=false）时，必须清除缓存退出前哨任务。
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.own_outpost_ctrl = 2;
    CHECK(engine.tick(in).target_point_id == 30);

    in.now_sec = 0.05;
    in.referee_alive = false;
    in.own_outpost_ctrl = 0;  // 链路断开期间字段不可信
    auto out = tick_n(engine, in, 5);
    CHECK(out.target_point_id == 30);
    CHECK(out.aim_intent == kFreeFire);

    // 链路恢复但前哨状态回报未知：清除缓存，经过最短保持+防抖后退回巡逻
    in.now_sec = 2.5;
    in.referee_alive = true;
    in.own_outpost_known = false;
    in.enemy_outpost_known = false;
    out = tick_n(engine, in, 3);
    CHECK(!engine.state().last_own_outpost_known);
    CHECK(!engine.state().last_enemy_outpost_known);
    CHECK(out.target_point_id != 30);
    CHECK(out.target_point_id != 114);
  }

  // 9.3 到达 home(100) 后被操作手拉走过洞（nav_phase=2）：必须清除到点锁存，不得在洞内继续发 LOCAL_AMMO
  {
    DecisionEngine engine(load_uc(true), true, params);
    auto in = make_match_input(0.0);
    in.hp = 100;
    in.ammo = 20;
    in.gold = 300;
    auto out = engine.tick(in);
    CHECK(out.target_point_id == 100);

    // 到达 home(100) 并等待满 home_free_ammo_wait_sec 后原本应触发 LOCAL_AMMO
    in.now_sec = 1.0;
    in.nav_succeeded_target_id = 100;
    engine.tick(in);
    in.now_sec = 2.5;
    in.nav_succeeded_target_id.reset();
    out = engine.tick(in);
    CHECK(out.referee_intent.operation == RefereeOperation::LocalAmmo);

    // 操作手拉去对侧触发过洞（nav_phase=2）：清除 active_target_reached，冷却过后也不再发 LOCAL_AMMO
    in.now_sec = 5.0;
    in.nav_phase = 2;
    out = engine.tick(in);
    CHECK(!engine.state().active_target_reached);
    CHECK(out.referee_intent.operation == RefereeOperation::None);
    CHECK(out.aim_intent == kHoldFire);
  }
}

}  // namespace

int main()
{
  test_decision_params_loading();
  test_home_latch_rules();
  test_supply_destination_table();
  test_ammo_purchasing();
  test_outpost_destination_table();
  test_patrol_order_and_debounce();
  test_aim_intent_and_retaliation();
  test_switches_off_ul_like_map();
  test_operator_takeover_revive_and_referee_flicker();
  std::cout << "decision engine tests passed\n";
}
