// 导航执行器 B 单元测试（docs/refactor-plan.md 第 3 步）：
// 覆盖路由规划（过洞表少段+洞中心距+等距字典序、不过洞表起伏+direct_region_pairs 0 段直达、不可达）、
// 相似变换、完整过洞事务、完整起伏事务、不可打断窗口、途经点、操作手接管与 10 秒连续脱战释放。
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "bbt_decide/navigation_engine.hpp"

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
bool near(Vec2 a, Vec2 b, double eps = 1e-6)
{
  return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps;
}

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

NavigationInput make_base_input(double now_sec = 0.0, Vec2 odom_map = {2.61, 1.52})
{
  NavigationInput in;
  in.now_sec = now_sec;
  in.game_progress = 4;
  in.referee_alive = true;
  in.out_of_combat = false;
  in.has_odom = true;
  in.odom_map = odom_map;
  in.chassis_mode = ChassisMode::Rotor;
  in.fold_state = FoldState::Unfolded;
  return in;
}

// 1. 路由测试：过洞表、不过洞表（起伏 + direct_region_pairs）、等距字典序、不可达
void test_routing_uc_tunnel_and_rough()
{
  // UC 过洞表：own_low -> mid 必须走 3 个己方洞之一，按当前位置到洞中心最近选洞
  {
    const auto prof = load_uc(true);
    const int r_own_low = region_index(prof, "own_low");
    const int r_mid = region_index(prof, "mid");
    const int r_own_high = region_index(prof, "own_high");
    const int r_enemy_low = region_index(prof, "enemy_low");
    CHECK(r_own_low >= 0 && r_mid >= 0 && r_own_high >= 0 && r_enemy_low >= 0);

    // 靠近公路洞 (center [9.32, 2.15])
    const auto step_road = plan_route_step(prof, true, r_own_low, {8.0, 2.0}, r_mid);
    CHECK(step_road.kind == RouteStepKind::Tunnel);
    CHECK(step_road.crossing_id == "own_road_tunnel");
    CHECK(step_road.entry_region_idx == r_own_low);
    CHECK(step_road.exit_region_idx == r_mid);

    // 靠近近端洞 (center [12.63, 13.46])
    const auto step_near = plan_route_step(prof, true, r_own_low, {11.0, 13.0}, r_mid);
    CHECK(step_near.kind == RouteStepKind::Tunnel);
    CHECK(step_near.crossing_id == "own_near_tunnel");

    // 同侧 own_low -> own_high 在 UC 过洞表里没有直接跨区，必须先过洞到 mid（2 段）
    const auto step_high = plan_route_step(prof, true, r_own_low, {8.0, 2.0}, r_own_high);
    CHECK(step_high.kind == RouteStepKind::Tunnel);
    CHECK(step_high.exit_region_idx == r_mid);

    // 到 enemy_low 最少 2 洞，第一步也先到 mid
    const auto step_enemy = plan_route_step(prof, true, r_own_low, {8.0, 2.0}, r_enemy_low);
    CHECK(step_enemy.kind == RouteStepKind::Tunnel);
    CHECK(step_enemy.exit_region_idx == r_mid);
  }

  // UC 不过洞表：own_low <-> own_high 通过 direct_region_pairs 直接导航（0 段）；
  // own_low -> mid 走 own_road_bumps 起伏；own_high -> mid 也经 0 段直达衔接 own_road_bumps
  {
    const auto prof = load_uc(false);
    const int r_own_low = region_index(prof, "own_low");
    const int r_own_high = region_index(prof, "own_high");
    const int r_mid = region_index(prof, "mid");
    const int r_enemy_low = region_index(prof, "enemy_low");

    const auto direct = plan_route_step(prof, false, r_own_low, {3.0, 4.0}, r_own_high);
    CHECK(direct.kind == RouteStepKind::Direct);

    const auto rough = plan_route_step(prof, false, r_own_low, {3.0, 2.0}, r_mid);
    CHECK(rough.kind == RouteStepKind::Rough);
    CHECK(rough.crossing_id == "own_road_bumps");
    CHECK(rough.entry_region_idx == r_own_low);
    CHECK(rough.exit_region_idx == r_mid);

    const auto high_to_mid = plan_route_step(prof, false, r_own_high, {3.0, 4.0}, r_mid);
    CHECK(high_to_mid.kind == RouteStepKind::Rough);
    CHECK(high_to_mid.crossing_id == "own_road_bumps");

    // 反向 mid -> own_low 交换出入口
    const auto back = plan_route_step(prof, false, r_mid, {10.0, 2.0}, r_own_low);
    CHECK(back.kind == RouteStepKind::Rough);
    CHECK(back.crossing_id == "own_road_bumps");
    CHECK(back.entry_region_idx == r_mid);
    CHECK(back.exit_region_idx == r_own_low);
    CHECK(near(back.entry_official, rough.exit_official));
    CHECK(near(back.exit_official, rough.entry_official));

    // 到 enemy_low 最少 2 段（先走 own_road_bumps 到 mid）
    const auto to_enemy = plan_route_step(prof, false, r_own_low, {3.0, 2.0}, r_enemy_low);
    CHECK(to_enemy.kind == RouteStepKind::Rough);
    CHECK(to_enemy.crossing_id == "own_road_bumps");
  }

  // 等距按 id 字典序稳定选择 + 不可达返回 Unsupported
  {
    Profile p;
    p.name = "SYNTH";
    p.regions.push_back(Region{"A", {{{0, 0}, {10, 0}, {10, 10}, {0, 10}}}});
    p.regions.push_back(Region{"B", {{{10, 0}, {20, 0}, {20, 10}, {10, 10}}}});
    p.regions.push_back(Region{"C", {{{20, 0}, {30, 0}, {30, 10}, {20, 10}}}});
    auto& tbl = p.tables[0];
    tbl.rough_crossings.push_back(
        Crossing{"z_bump", {{{9, 4}, {11, 4}, {11, 6}, {9, 6}}}, {10, 5},
                 {AlignPoint{{9, 5}, "A"}, AlignPoint{{11, 5}, "B"}}});
    tbl.rough_crossings.push_back(
        Crossing{"a_bump", {{{9, 4}, {11, 4}, {11, 6}, {9, 6}}}, {10, 5},
                 {AlignPoint{{9, 5}, "A"}, AlignPoint{{11, 5}, "B"}}});

    const auto tie = plan_route_step(p, false, 0, {5, 5}, 1);
    CHECK(tie.kind == RouteStepKind::Rough && tie.crossing_id == "a_bump");

    // C 没有任何连通边 -> Unsupported
    const auto unsup = plan_route_step(p, false, 0, {5, 5}, 2);
    CHECK(unsup.kind == RouteStepKind::Unsupported);
  }
}

// 2. 完整过洞事务 + 相似变换 + 已提交穿越不可打断窗口
void test_tunnel_transaction_and_commit_lock()
{
  auto prof = load_uc(true);
  // 设一个非平凡相似变换（map -> official），验证 odom_map -> sentry_pose_official 和官方坐标 -> map_target
  prof.transform.present = true;
  prof.transform.scale = 1.0;
  prof.transform.rotation_deg = 90.0;
  prof.transform.translation = {10.0, 0.0};
  // map (x, y) -> official (10 - y, x)

  NavigationEngine engine(prof, true);
  std::string err;
  // 非法点 ID 必须拒绝
  CHECK(!engine.submit_decision_goal(9999, {}, err));
  // 提交去 mid 的点 28（在 UC 过洞表里）
  CHECK(engine.submit_decision_goal(28, {}, err));

  // 起点在 own_low，靠近 own_road_tunnel：official (8.0, 3.5) <- map (3.5, 2.0)
  auto in = make_base_input(0.0, {3.5, 2.0});
  auto out = engine.tick(in);
  CHECK(out.has_sentry_pose && near(out.sentry_pose_official, {8.0, 3.5}));
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));  // 洞外前往入口段尚未入洞，保持 Normal 允许开火（到达入口进 SetFollow 后才报 2）
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(!engine.in_committed_crossing());

  const uint64_t entry_gid = out.start_nav2_to_pose->goal_id;

  // 洞外（NavigateEntry 期间）提交新目标：如果先取消再看，可以打断；这里继续完成入口段
  in.now_sec = 1.0;
  in.nav2_to_pose_succeeded_goal_id = entry_gid;
  out = engine.tick(in);
  // 进入 SetFollow：已提交穿越锁定，持续请求 FOLLOW
  CHECK(engine.in_committed_crossing());
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Tunnel));
  CHECK(out.chassis_mode_cmd == ChassisMode::Follow);

  // 在已提交穿越期间，即使操作手发来新坐标 AND D 换了新目标 100，也必须先完成当前洞
  in.now_sec = 1.1;
  in.nav2_to_pose_succeeded_goal_id.reset();
  in.has_operator_target = true;
  in.operator_target_official = {3.0, 3.0};
  CHECK(engine.submit_decision_goal(100, {}, err));
  in.chassis_mode = ChassisMode::Follow;
  out = engine.tick(in);
  CHECK(out.decision_goal_status == DecisionGoalStatus::Canceled);  // 旧目标进入 CANCELED
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Tunnel));
  CHECK(out.fold_cmd == FoldCmd::Fold);
  CHECK(!out.cancel_nav2_goal);
  CHECK(engine.in_committed_crossing());

  // 已折叠 -> 发 NavigateThroughPoses([中心, 出口])
  in.now_sec = 1.5;
  in.has_operator_target = false;
  in.fold_state = FoldState::Folded;
  out = engine.tick(in);
  CHECK(out.start_nav2_through_poses.has_value());
  const uint64_t through_gid = out.start_nav2_through_poses->goal_id;
  // 验证中心和出口都被正确变换到 map 系
  const Vec2 expected_center_map = prof.transform.to_map({9.32, 2.15});
  CHECK(near(out.start_nav2_through_poses->center_map, expected_center_map));

  // 穿越完成 -> 请求展开
  in.now_sec = 3.0;
  in.nav2_through_poses_succeeded_goal_id = through_gid;
  out = engine.tick(in);
  CHECK(out.fold_cmd == FoldCmd::Unfold);

  // 展开完成 -> 恢复 ROTOR
  in.now_sec = 3.5;
  in.nav2_through_poses_succeeded_goal_id.reset();
  in.fold_state = FoldState::Unfolded;
  out = engine.tick(in);
  CHECK(out.chassis_mode_cmd == ChassisMode::Rotor);

  // ROTOR 确认 -> CompleteTunnel 更新到 mid，解冻；下一拍因为暂存了操作手任务，转为执行操作手任务
  in.now_sec = 4.0;
  in.chassis_mode = ChassisMode::Rotor;
  out = engine.tick(in);
  CHECK(!engine.in_committed_crossing());
  CHECK(engine.current_region_idx() == region_index(prof, "mid"));

  // 下一拍开始执行操作手任务（此时已在 mid，目标在 own_low -> 选回 mid->own_low 的洞）
  in.now_sec = 4.05;
  in.odom_map = prof.transform.to_map({10.5, 2.15});  // mid 侧对正点附近
  out = engine.tick(in);
  CHECK(engine.has_operator_task());
  CHECK(out.start_nav2_to_pose.has_value());
}

// 3. 起伏事务（不折叠、不调 NavigateThroughPoses、不报 phase=2，对齐 27BT_UC 与设计文档）
void test_rough_crossing_transaction()
{
  const auto prof = load_uc(false);
  NavigationEngine engine(prof, false);
  // 去 mid 的不存在（UC 不过洞表无 mid 点），改用人工操作手目标在 mid 来触发 own_road_bumps
  auto in = make_base_input(0.0, {3.0, 2.0});  // own_low
  in.has_operator_target = true;
  in.operator_target_official = {11.0, 4.0};   // mid

  auto out = engine.tick(in);
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Operator));  // 起伏不报 phase=2，操作手接管中报 phase=3
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {4.21, 1.05}));  // own_road_bumps 入侧
  const uint64_t entry_gid = out.start_nav2_to_pose->goal_id;

  // 入口到达 -> SetFollow（绝不发 Fold）
  in.now_sec = 1.0;
  in.has_operator_target = false;
  in.nav2_to_pose_succeeded_goal_id = entry_gid;
  out = engine.tick(in);
  CHECK(engine.in_committed_crossing());
  CHECK(out.chassis_mode_cmd == ChassisMode::Follow);
  CHECK(!out.fold_cmd.has_value());

  // FOLLOW 确认 -> NavigateToPose 到出侧对正点 [8.61, 1.05]（不调 ThroughPoses）
  in.now_sec = 1.5;
  in.nav2_to_pose_succeeded_goal_id.reset();
  in.chassis_mode = ChassisMode::Follow;
  out = engine.tick(in);
  CHECK(!out.start_nav2_through_poses.has_value());
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {8.61, 1.05}));
  const uint64_t exit_gid = out.start_nav2_to_pose->goal_id;

  // 出侧到达 -> 恢复 ROTOR
  in.now_sec = 3.0;
  in.nav2_to_pose_succeeded_goal_id = exit_gid;
  out = engine.tick(in);
  CHECK(out.chassis_mode_cmd == ChassisMode::Rotor);
  CHECK(!out.fold_cmd.has_value());

  // ROTOR 确认 -> CompleteRough 更新到 mid；再下一拍直接 NavigateToPose 到人工终点 [11.0, 4.0]
  in.now_sec = 3.5;
  in.nav2_to_pose_succeeded_goal_id.reset();
  in.chassis_mode = ChassisMode::Rotor;
  out = engine.tick(in);
  CHECK(!engine.in_committed_crossing());
  CHECK(engine.current_region_idx() == region_index(prof, "mid"));

  in.now_sec = 3.55;
  in.odom_map = {8.61, 1.05};
  out = engine.tick(in);
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {11.0, 4.0}));
}

// 4. 操作手接管、坐标去重、10 秒连续脱战释放、途经点顺序执行与不可达保持
void test_operator_takeover_waypoints_and_unsupported()
{
  const auto prof = load_uc(false);
  NavigationEngine engine(prof, false);
  std::string err;

  // 提交带途经点的决策 Goal：[301] -> 最终 302（都在 own_low）
  CHECK(engine.submit_decision_goal(302, {301}, err));
  auto in = make_base_input(0.0, {2.61, 1.52});
  auto out = engine.tick(in);
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {9.51, 10.81}));  // 301

  // 操作手新目标打断普通导航（取消旧 Nav2 goal，切换去人工点，暂存决策 Goal）
  in.now_sec = 1.0;
  in.has_operator_target = true;
  in.operator_target_official = {5.0, 5.0};  // own_low
  out = engine.tick(in);
  CHECK(engine.has_operator_task());
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Operator));
  CHECK(out.cancel_nav2_goal);
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {5.0, 5.0}));
  CHECK(out.decision_goal_status == DecisionGoalStatus::Running);
  const uint64_t op_gid = out.start_nav2_to_pose->goal_id;

  // 到达人工点（不向 D 报成功），开始脱战计时
  in.now_sec = 2.0;
  in.nav2_to_pose_succeeded_goal_id = op_gid;
  in.out_of_combat = true;
  out = engine.tick(in);
  CHECK(out.decision_goal_status == DecisionGoalStatus::Running);
  CHECK(engine.has_operator_task());

  // 脱战 6 秒后中断交战 -> 计时清零
  in.now_sec = 8.0;
  in.nav2_to_pose_succeeded_goal_id.reset();
  in.out_of_combat = false;
  out = engine.tick(in);
  CHECK(engine.has_operator_task());

  // 重新脱战：9.9s 不释放，10.0s 释放并落回暂存的途经点 301
  in.now_sec = 9.0;
  in.out_of_combat = true;
  engine.tick(in);
  in.now_sec = 18.9;
  out = engine.tick(in);
  CHECK(engine.has_operator_task());

  in.now_sec = 19.0;
  out = engine.tick(in);
  CHECK(!engine.has_operator_task());
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {9.51, 10.81}));  // 301

  // 同一操作手坐标裁判重发 -> 不应重新触发人工任务
  in.now_sec = 19.5;
  in.has_operator_target = true;
  in.operator_target_official = {5.0, 5.0};
  out = engine.tick(in);
  CHECK(!engine.has_operator_task());

  // 完成 301 -> 推进到最终点 302 -> 完成 302 -> Action SUCCEEDED
  const uint64_t wp_gid = engine.active_nav2_goal_id();
  in.now_sec = 21.0;
  in.has_operator_target = false;
  in.nav2_to_pose_succeeded_goal_id = wp_gid;
  out = engine.tick(in);
  CHECK(out.decision_goal_status == DecisionGoalStatus::Running);

  in.now_sec = 21.05;
  in.nav2_to_pose_succeeded_goal_id.reset();
  out = engine.tick(in);
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, {8.56, 9.72}));  // 302
  const uint64_t final_gid = out.start_nav2_to_pose->goal_id;

  in.now_sec = 23.0;
  in.nav2_to_pose_succeeded_goal_id = final_gid;
  out = engine.tick(in);
  CHECK(out.decision_goal_status == DecisionGoalStatus::Succeeded);
  CHECK(out.finished_decision_target_id == 302);
  CHECK(out.phase == static_cast<uint8_t>(NavPhase::Idle));

  // 不可达跨区目标：不发 Nav2 请求，phase=1（有决策目标，对齐 27BT_UC），决策 Action 保持 RUNNING
  Profile disconnected;
  disconnected.name = "DISC";
  disconnected.enable_official_to_map_calibration = true;
  disconnected.transform.present = true;
  disconnected.regions.push_back(Region{"R1", {{{0, 0}, {5, 0}, {5, 5}, {0, 5}}}});
  disconnected.regions.push_back(Region{"R2", {{{10, 0}, {15, 0}, {15, 5}, {10, 5}}}});
  disconnected.tables[0].points.push_back(Point{1, Property::Home, {2, 2}, "R1"});
  disconnected.tables[0].points.push_back(Point{2, Property::Patrol, {12, 2}, "R2"});
  NavigationEngine disc_engine(disconnected, false);
  CHECK(disc_engine.submit_decision_goal(2, {}, err));
  auto din = make_base_input(0.0, {2.0, 2.0});
  auto dout = disc_engine.tick(din);
  CHECK(dout.phase == static_cast<uint8_t>(NavPhase::Normal));
  CHECK(!dout.start_nav2_to_pose.has_value());
  CHECK(!dout.start_nav2_through_poses.has_value());
  CHECK(dout.decision_goal_status == DecisionGoalStatus::Running);

  // 比赛结束进入 Standby：取消活动决策 Goal
  din.now_sec = 1.0;
  din.game_progress = 5;
  dout = disc_engine.tick(din);
  CHECK(dout.decision_goal_status == DecisionGoalStatus::Canceled);
  CHECK(dout.phase == static_cast<uint8_t>(NavPhase::Idle));
}

// 5. Goal ID 隔离、入口段防穿透、同段不重选震荡、无洞无起伏构型直达与保持
void test_goal_isolation_entry_safety_and_plain_config()
{
  // 5.1 Goal 替换时 canceled_decision_goal_id 与新 goal 的 succeeded_decision_goal_id 严格隔离
  {
    const auto prof = load_uc(false);
    NavigationEngine engine(prof, false);
    std::string err;
    CHECK(engine.submit_decision_goal(301, {}, err));
    const uint64_t g1 = engine.active_decision_goal_id();
    CHECK(g1 != 0);

    auto in = make_base_input(0.0, {2.61, 1.52});
    auto out = engine.tick(in);
    CHECK(out.decision_goal_status == DecisionGoalStatus::Running);
    CHECK(out.start_nav2_to_pose.has_value());

    // 在 g1 尚未到达时直接替换为 g2 (302)
    CHECK(engine.submit_decision_goal(302, {}, err));
    const uint64_t g2 = engine.active_decision_goal_id();
    CHECK(g2 != 0 && g2 != g1);

    in.now_sec = 0.05;
    out = engine.tick(in);
    CHECK(out.decision_goal_status == DecisionGoalStatus::Canceled);
    CHECK(out.canceled_decision_goal_id == g1);
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(near(out.start_nav2_to_pose->target_map, {8.56, 9.72}));  // 302
    const uint64_t nav_g2 = out.start_nav2_to_pose->goal_id;

    in.now_sec = 1.0;
    in.nav2_to_pose_succeeded_goal_id = nav_g2;
    out = engine.tick(in);
    CHECK(out.decision_goal_status == DecisionGoalStatus::Succeeded);
    CHECK(out.succeeded_decision_goal_id == g2);
    CHECK(out.finished_decision_target_id == 302);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Idle));
  }

  // 5.2 过洞入口段（TunnelEntry）：轻微偏移不重选洞；切回同区点或取消时不穿透 CompleteTunnel
  {
    const auto prof = load_uc(true);
    const int r_own_low = region_index(prof, "own_low");
    NavigationEngine engine(prof, true);
    std::string err;

    // 从 own_low 靠近 own_road_tunnel 的位置出发去 mid(28)
    CHECK(engine.submit_decision_goal(28, {}, err));
    auto in = make_base_input(0.0, {8.0, 3.0});
    auto out = engine.tick(in);
    CHECK(engine.current_region_idx() == r_own_low);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));  // 洞外前往入口段保持 Normal 允许开火
    CHECK(out.start_nav2_to_pose.has_value());
    const Vec2 chosen_entry = out.start_nav2_to_pose->target_map;

    // 同目标、入口段内位置移动到更靠近 own_near_tunnel -> 不重选、不取消 Nav2
    in.now_sec = 0.05;
    in.odom_map = {11.0, 13.0};
    out = engine.tick(in);
    CHECK(!out.cancel_nav2_goal);
    CHECK(!out.start_nav2_to_pose.has_value());
    CHECK(engine.current_region_idx() == r_own_low);

    // 半路切回同区 home(100) -> 取消洞入口，绝不穿透 CompleteTunnel 改写区域
    CHECK(engine.submit_decision_goal(100, {}, err));
    in.now_sec = 0.10;
    in.odom_map = {8.0, 3.0};
    out = engine.tick(in);
    CHECK(engine.current_region_idx() == r_own_low);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(near(out.start_nav2_to_pose->target_map, {2.61, 1.52}));
    CHECK(!near(chosen_entry, {2.61, 1.52}));
  }

  // 5.3 起伏入口段（RoughEntry）：半路切回同区点绝不穿透 CompleteRough 改写区域
  {
    const auto prof = load_uc(false);
    const int r_own_low = region_index(prof, "own_low");
    NavigationEngine engine(prof, false);

    auto in = make_base_input(0.0, {3.0, 2.0});
    in.has_operator_target = true;
    in.operator_target_official = {11.0, 4.0};  // mid，触发 own_road_bumps
    auto out = engine.tick(in);
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(near(out.start_nav2_to_pose->target_map, {4.21, 1.05}));

    // 仍在入口段时操作手改点回 own_low
    in.now_sec = 0.10;
    in.operator_target_official = {2.61, 1.52};
    out = engine.tick(in);
    CHECK(engine.current_region_idx() == r_own_low);
    CHECK(out.cancel_nav2_goal);
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(near(out.start_nav2_to_pose->target_map, {2.61, 1.52}));
  }

  // 5.4 无洞无起伏构型（enable_tunnel=false 且 rough_crossings 为空）：支持 direct_region_pairs 直达，无边保持 RUNNING
  {
    Profile plain;
    plain.name = "PLAIN";
    plain.enable_official_to_map_calibration = true;
    plain.transform.present = true;
    plain.regions.push_back(Region{"low", {{{0, 0}, {10, 0}, {10, 10}, {0, 10}}}});
    plain.regions.push_back(Region{"high", {{{10, 0}, {20, 0}, {20, 10}, {10, 10}}}});
    plain.regions.push_back(Region{"far", {{{20, 0}, {30, 0}, {30, 10}, {20, 10}}}});
    auto& tbl = plain.tables[0];
    tbl.points.push_back(Point{1, Property::Home, {2, 2}, "low"});
    tbl.points.push_back(Point{2, Property::Patrol, {15, 5}, "high"});
    tbl.points.push_back(Point{3, Property::Patrol, {25, 5}, "far"});
    tbl.direct_region_pairs.emplace_back("low", "high");

    NavigationEngine engine(plain, false);
    std::string err;
    CHECK(engine.submit_decision_goal(2, {}, err));
    const uint64_t g2 = engine.active_decision_goal_id();
    auto in = make_base_input(0.0, {2.0, 2.0});
    auto out = engine.tick(in);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(near(out.start_nav2_to_pose->target_map, {15.0, 5.0}));

    CHECK(engine.submit_decision_goal(3, {}, err));
    in.now_sec = 0.05;
    out = engine.tick(in);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));  // 有决策目标（不可达）phase=1
    CHECK(!out.start_nav2_to_pose.has_value());
    CHECK(out.decision_goal_status == DecisionGoalStatus::Canceled);
    CHECK(out.canceled_decision_goal_id == g2);

    in.now_sec = 0.10;
    out = engine.tick(in);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));  // 有决策目标（不可达）phase=1
    CHECK(!out.start_nav2_to_pose.has_value());
    CHECK(out.decision_goal_status == DecisionGoalStatus::Running);
  }
}

// 6. 本次审查修复：referee_alive 门控释放计时、操作手不可达点取消旧导航、无效 /odom 失效旧位姿
void test_referee_alive_ooc_operator_unsupported_and_invalid_odom()
{
  // 6.1 referee_alive=false 期间即使 out_of_combat=true 满 10s 也不释放；恢复 referee_alive=true 后满 10s 才释放
  {
    const auto prof = load_uc(false);
    NavigationEngine engine(prof, false);
    auto in = make_base_input(0.0, {2.61, 1.52});
    in.has_operator_target = true;
    in.operator_target_official = {5.0, 5.0};
    auto out = engine.tick(in);
    CHECK(out.start_nav2_to_pose.has_value());
    const uint64_t op_gid = out.start_nav2_to_pose->goal_id;

    // 到点时 referee_alive=true 且 out_of_combat=true，开始计时
    in.now_sec = 1.0;
    in.has_operator_target = false;
    in.nav2_to_pose_succeeded_goal_id = op_gid;
    in.out_of_combat = true;
    engine.tick(in);

    // 2.0s 时裁判断联（referee_alive=false），即使 out_of_combat 缓存仍为 true 满 12s 也不释放
    in.now_sec = 2.0;
    in.nav2_to_pose_succeeded_goal_id.reset();
    in.referee_alive = false;
    engine.tick(in);
    in.now_sec = 15.0;
    engine.tick(in);
    CHECK(engine.has_operator_task());

    // 恢复 referee_alive=true 后重新开始计时：9.9s 不释放，10.0s 释放
    in.now_sec = 16.0;
    in.referee_alive = true;
    engine.tick(in);
    in.now_sec = 25.9;
    engine.tick(in);
    CHECK(engine.has_operator_task());

    in.now_sec = 26.0;
    engine.tick(in);
    CHECK(!engine.has_operator_task());
  }

  // 6.2 普通导航去自主点途中，操作手点击场外不可达点（classify == -1）时必须立即取消旧 Nav2。
  // 全覆盖分层后场内公共边也有唯一区域（不再 -1），不可达只剩场外点。
  {
    const auto prof = load_uc(false);
    NavigationEngine engine(prof, false);
    std::string err;
    CHECK(engine.submit_decision_goal(301, {}, err));

    auto in = make_base_input(0.0, {2.61, 1.52});
    auto out = engine.tick(in);
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(engine.active_nav2_goal_id() != 0);

    in.now_sec = 0.5;
    in.has_operator_target = true;
    in.operator_target_official = {-1.0, 1.0};  // 场外，classify == -1
    out = engine.tick(in);
    CHECK(engine.has_operator_task());
    CHECK(out.cancel_nav2_goal);
    CHECK(engine.active_nav2_goal_id() == 0);
    CHECK(!out.start_nav2_to_pose.has_value());
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Operator));
  }

  // 6.3 有效 /odom 之后收到 has_odom=false 或 NaN 坐标：未冻结时清 current_region_idx 并停止导航
  {
    const auto prof = load_uc(false);
    NavigationEngine engine(prof, false);
    std::string err;
    CHECK(engine.submit_decision_goal(301, {}, err));

    auto in = make_base_input(0.0, {2.61, 1.52});
    auto out = engine.tick(in);
    CHECK(out.has_sentry_pose);
    CHECK(engine.current_region_idx() >= 0);
    CHECK(engine.active_nav2_goal_id() != 0);

    in.now_sec = 0.1;
    in.has_odom = false;
    in.odom_map = {std::numeric_limits<double>::quiet_NaN(), 0.0};
    out = engine.tick(in);
    CHECK(!out.has_sentry_pose);
    CHECK(engine.current_region_idx() == -1);
    CHECK(out.cancel_nav2_goal);
    CHECK(engine.active_nav2_goal_id() == 0);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));  // 失定位但决策目标仍在 phase=1
  }
}

// 非平凡相似变换与阵营无关：B 引擎不做蓝方镜像，红蓝两局共用同一份标定变换。
void test_calibration_transform_team_independent()
{
  auto prof = load_uc(false);
  prof.enable_official_to_map_calibration = true;
  prof.transform.present = true;
  prof.transform.scale = 1.025;
  prof.transform.rotation_deg = 31.0;
  prof.transform.translation = {1.0, 1.0};
  NavigationEngine engine(prof, false);
  std::string err;
  CHECK(engine.submit_decision_goal(100, {}, err));  // home，己方系 (2.61, 1.52)

  const Vec2 expected_map = prof.transform.to_map({2.61, 1.52});
  CHECK(near(prof.transform.to_official(expected_map), {2.61, 1.52}));
  auto in = make_base_input(0.0, expected_map);
  auto out = engine.tick(in);
  CHECK(out.has_sentry_pose);
  CHECK(near(out.sentry_pose_official, {2.61, 1.52}));
  CHECK(out.start_nav2_to_pose.has_value());
  CHECK(near(out.start_nav2_to_pose->target_map, expected_map));
}

// 7. 未标定门控（enable_official_to_map_calibration=false）与微米级操作手新坐标立即取消重发
void test_uncalibrated_calibration_gate_and_operator_micro_change()
{
  // 7.1 enable_official_to_map_calibration=false 时未标定硬停车
  {
    auto prof = load_uc(false);
    prof.enable_official_to_map_calibration = false;
    NavigationEngine engine(prof, false);
    CHECK(!engine.calibration_enabled());
    CHECK(!engine.map_to_official({2.61, 1.52}).has_value());

    std::string err;
    CHECK(engine.submit_decision_goal(100, {}, err));
    auto in = make_base_input(0.0, {2.61, 1.52});
    auto out = engine.tick(in);
    CHECK(!out.has_sentry_pose);
    CHECK(engine.current_region_idx() == -1);
    CHECK(!out.start_nav2_to_pose.has_value());
    CHECK(out.decision_goal_status == DecisionGoalStatus::Running);
    CHECK(out.phase == static_cast<uint8_t>(NavPhase::Normal));
  }

  // 7.2 普通人工导航途中收到微小变化（< 1e-6 m）的新操作手坐标：立即取消旧 Nav2 并下发新目标
  {
    const auto prof = load_uc(false);
    NavigationEngine engine(prof, false);
    auto in = make_base_input(0.0, {2.61, 1.52});
    in.has_operator_target = true;
    in.operator_target_official = {5.0, 5.0};
    auto out = engine.tick(in);
    CHECK(out.start_nav2_to_pose.has_value());
    const uint64_t first_gid = out.start_nav2_to_pose->goal_id;

    in.now_sec = 0.05;
    in.operator_target_official = {5.0 + 1e-7, 5.0};
    out = engine.tick(in);
    CHECK(out.cancel_nav2_goal);
    CHECK(out.start_nav2_to_pose.has_value());
    CHECK(out.start_nav2_to_pose->goal_id != first_gid);
  }
}
}  // namespace

int main()
{
  test_routing_uc_tunnel_and_rough();
  test_tunnel_transaction_and_commit_lock();
  test_rough_crossing_transaction();
  test_operator_takeover_waypoints_and_unsupported();
  test_goal_isolation_entry_safety_and_plain_config();
  test_referee_alive_ooc_operator_unsupported_and_invalid_odom();
  test_calibration_transform_team_independent();
  test_uncalibrated_calibration_gate_and_operator_micro_change();
  std::cout << "navigation engine tests passed\n";
}
