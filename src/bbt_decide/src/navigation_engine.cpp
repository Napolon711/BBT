// BBT 导航执行器 B 的实现：区域路由（0-1 BFS + 距离平局裁剪）、
// 过洞/起伏事务、操作手接管与 10 秒连续脱战释放，全部运行事实保存在 Impl 中。
#include "bbt_decide/navigation_engine.hpp"

#include <cmath>
#include <deque>
#include <limits>
#include <utility>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/action_node.h>

namespace bbt_decide
{
namespace
{
class CallbackStatefulAction : public BT::StatefulActionNode
{
public:
  using Callback = std::function<BT::NodeStatus()>;
  CallbackStatefulAction(const std::string& name, const BT::NodeConfig& config, Callback cb)
      : BT::StatefulActionNode(name, config), cb_(std::move(cb)) {}

  static BT::PortsList providedPorts() { return {}; }

private:
  BT::NodeStatus onStart() override { return cb_(); }
  BT::NodeStatus onRunning() override { return cb_(); }
  void onHalted() override {}
  Callback cb_;
};

constexpr uint8_t kGameProgressInMatch = 4;
constexpr double kOperatorReleaseSec = 10.0;
constexpr double kCoordEps = 1e-6;
constexpr int kInfHops = 1000000;

bool is_finite_vec(Vec2 p) { return std::isfinite(p.x) && std::isfinite(p.y); }

double dist_sq(Vec2 a, Vec2 b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return dx * dx + dy * dy;
}

bool same_coord(Vec2 a, Vec2 b)
{
  return std::abs(a.x - b.x) <= kCoordEps && std::abs(a.y - b.y) <= kCoordEps;
}

struct CrossingEdge
{
  RouteStepKind kind = RouteStepKind::None;
  const Crossing* crossing = nullptr;
  int region_a = -1;
  int region_b = -1;
};

struct RegionGraph
{
  int num_regions = 0;
  std::vector<std::vector<int>> direct_adj;
  std::vector<CrossingEdge> crossings;
};

RegionGraph build_region_graph(const Profile& profile, bool enable_tunnel)
{
  RegionGraph graph;
  graph.num_regions = static_cast<int>(profile.regions.size());
  graph.direct_adj.resize(static_cast<size_t>(graph.num_regions));

  const PointTable& tbl = table(profile, enable_tunnel);
  for (const auto& pair : tbl.direct_region_pairs)
  {
    const int a = region_index(profile, pair.first);
    const int b = region_index(profile, pair.second);
    if (a >= 0 && b >= 0 && a != b)
    {
      graph.direct_adj[static_cast<size_t>(a)].push_back(b);
      graph.direct_adj[static_cast<size_t>(b)].push_back(a);
    }
  }

  const auto& list = enable_tunnel ? tbl.tunnels : tbl.rough_crossings;
  const RouteStepKind kind = enable_tunnel ? RouteStepKind::Tunnel : RouteStepKind::Rough;
  for (const auto& c : list)
  {
    const int ra = region_index(profile, c.align[0].region);
    const int rb = region_index(profile, c.align[1].region);
    if (ra >= 0 && rb >= 0 && ra != rb)
    {
      graph.crossings.push_back(CrossingEdge{kind, &c, ra, rb});
    }
  }
  return graph;
}

// 0-1 BFS：从目标 region 反向求每个 region 到目标所需的最少通道（洞/起伏）段数。
std::vector<int> compute_min_crossings(const RegionGraph& graph, int target_region_idx)
{
  std::vector<int> h(static_cast<size_t>(graph.num_regions), kInfHops);
  if (target_region_idx < 0 || target_region_idx >= graph.num_regions) return h;

  // 邻接列表：每个 region 关联哪些 crossing
  std::vector<std::vector<std::pair<int, int>>> crossing_adj(static_cast<size_t>(graph.num_regions));
  for (const auto& e : graph.crossings)
  {
    crossing_adj[static_cast<size_t>(e.region_a)].emplace_back(e.region_b, 1);
    crossing_adj[static_cast<size_t>(e.region_b)].emplace_back(e.region_a, 1);
  }

  std::deque<int> dq;
  h[static_cast<size_t>(target_region_idx)] = 0;
  dq.push_back(target_region_idx);

  while (!dq.empty())
  {
    const int u = dq.front();
    dq.pop_front();
    const int du = h[static_cast<size_t>(u)];

    for (int v : graph.direct_adj[static_cast<size_t>(u)])
    {
      if (du < h[static_cast<size_t>(v)])
      {
        h[static_cast<size_t>(v)] = du;
        dq.push_front(v);
      }
    }
    for (const auto& [v, w] : crossing_adj[static_cast<size_t>(u)])
    {
      if (du + w < h[static_cast<size_t>(v)])
      {
        h[static_cast<size_t>(v)] = du + w;
        dq.push_back(v);
      }
    }
  }
  return h;
}

}  // namespace

RouteStep plan_route_step(const Profile& profile, bool enable_tunnel,
                          int current_region_idx, Vec2 current_pose_official,
                          int target_region_idx)
{
  RouteStep step;
  if (current_region_idx < 0 || target_region_idx < 0 || !is_finite_vec(current_pose_official))
  {
    step.kind = RouteStepKind::Unsupported;
    return step;
  }
  if (current_region_idx == target_region_idx)
  {
    step.kind = RouteStepKind::Direct;
    return step;
  }

  const RegionGraph graph = build_region_graph(profile, enable_tunnel);
  const std::vector<int> h = compute_min_crossings(graph, target_region_idx);
  const int cur_h = h[static_cast<size_t>(current_region_idx)];
  if (cur_h >= kInfHops)
  {
    step.kind = RouteStepKind::Unsupported;
    return step;
  }
  if (cur_h == 0)
  {
    step.kind = RouteStepKind::Direct;
    return step;
  }

  // 收集当前 region 经 0 代价 direct_region_pairs 可直达的所有区域，从中找满足 h[next] == cur_h - 1 的通道。
  std::vector<bool> zero_reachable(static_cast<size_t>(graph.num_regions), false);
  std::deque<int> q;
  zero_reachable[static_cast<size_t>(current_region_idx)] = true;
  q.push_back(current_region_idx);
  while (!q.empty())
  {
    const int u = q.front();
    q.pop_front();
    for (int v : graph.direct_adj[static_cast<size_t>(u)])
    {
      if (!zero_reachable[static_cast<size_t>(v)])
      {
        zero_reachable[static_cast<size_t>(v)] = true;
        q.push_back(v);
      }
    }
  }

  double best_d2 = std::numeric_limits<double>::infinity();
  std::string best_id;
  bool found = false;

  auto consider_edge = [&](const CrossingEdge& e, int entry_side, int exit_side) {
    const int entry_reg = (entry_side == 0) ? e.region_a : e.region_b;
    const int exit_reg = (exit_side == 0) ? e.region_a : e.region_b;
    if (!zero_reachable[static_cast<size_t>(entry_reg)]) return;
    if (h[static_cast<size_t>(exit_reg)] != cur_h - 1) return;

    const Vec2 metric_pt =
        (e.kind == RouteStepKind::Tunnel) ? e.crossing->center : e.crossing->align[entry_side].p;
    const double d2 = dist_sq(current_pose_official, metric_pt);
    const bool better = !found || (d2 < best_d2 - 1e-12) ||
                        (std::abs(d2 - best_d2) <= 1e-12 && e.crossing->id < best_id);
    if (better)
    {
      found = true;
      best_d2 = d2;
      best_id = e.crossing->id;
      step.kind = e.kind;
      step.crossing_id = e.crossing->id;
      step.entry_official = e.crossing->align[entry_side].p;
      step.center_official = e.crossing->center;
      step.exit_official = e.crossing->align[exit_side].p;
      step.entry_region_idx = entry_reg;
      step.exit_region_idx = exit_reg;
    }
  };

  for (const auto& e : graph.crossings)
  {
    consider_edge(e, 0, 1);
    consider_edge(e, 1, 0);
  }

  if (!found)
  {
    step.kind = RouteStepKind::Unsupported;
  }
  return step;
}

struct NavigationEngine::Impl
{
  enum class CrossingStage
  {
    None,
    TunnelEntry,
    TunnelSetFollow,
    TunnelFold,
    TunnelTraverse,
    TunnelUnfold,
    TunnelSetRotor,
    RoughEntry,
    RoughSetFollow,
    RoughExit,
    RoughSetRotor,
  };

  enum class ActiveGoalKind
  {
    None,
    Operator,
    Decision,
  };

  Profile profile;
  bool enable_tunnel = false;

  // 运行事实（全部保存在 Impl，BT 节点无状态）
  int current_region_idx = -1;
  bool region_frozen = false;

  // 操作手任务与去重坐标分开保存
  bool has_last_operator_xy = false;
  Vec2 last_operator_xy;
  bool has_op_task = false;
  Vec2 op_target_official;
  int op_target_region_idx = -1;
  bool op_arrived = false;
  bool op_ooc_timing = false;
  double op_ooc_start_sec = 0.0;

  // 决策 Goal 队列（只保留最新一条）
  bool has_dec_goal = false;
  uint64_t next_dec_goal_id = 1;
  uint64_t current_dec_goal_id = 0;
  uint64_t pending_canceled_dec_goal_id = 0;
  int32_t dec_final_id = -1;
  std::vector<int32_t> dec_waypoints;
  size_t dec_cursor = 0;  // 0..dec_waypoints.size()-1 为途经点，== dec_waypoints.size() 为最终点
  bool dec_cancel_pending = false;

  // 当前选定的本段业务目标
  ActiveGoalKind active_goal_kind = ActiveGoalKind::None;
  Vec2 active_target_official;
  int active_target_region_idx = -1;
  int32_t active_decision_point_id = -1;  // 仅 Decision 时有效

  // 通道事务（洞或起伏）
  CrossingStage crossing_stage = CrossingStage::None;
  RouteStep active_crossing;

  // 当前持有的 Nav2 goal handle 代数（0 表示无活动 Nav2 goal）
  uint64_t next_nav2_goal_id = 1;
  uint64_t active_nav2_goal_id = 0;
  bool active_nav2_is_through = false;
  Vec2 active_nav2_target_map;
  int32_t active_nav2_for_decision_pt = -1;
  bool active_nav2_for_operator = false;

  // 每拍临时工作区
  NavigationInput input;
  NavigationOutput output;
  Vec2 current_pose_official;
  RouteStep planned_step;
  bool route_replan_needed = true;
  int last_routed_from_region = -1;
  int last_routed_to_region = -1;
  ActiveGoalKind last_routed_goal_kind = ActiveGoalKind::None;

  BT::BehaviorTreeFactory factory;
  BT::Tree tree;

  Impl(Profile prof, bool tunnel, const std::string& tree_xml_path)
      : profile(std::move(prof)), enable_tunnel(tunnel)
  {
    register_nodes();
    const std::string xml_path =
        tree_xml_path.empty() ? std::string(BBT_NAVIGATION_TREE_PATH) : tree_xml_path;
    tree = factory.createTreeFromFile(xml_path);
  }

  bool is_tunnel_stage() const
  {
    return crossing_stage == CrossingStage::TunnelEntry ||
           crossing_stage == CrossingStage::TunnelSetFollow ||
           crossing_stage == CrossingStage::TunnelFold ||
           crossing_stage == CrossingStage::TunnelTraverse ||
           crossing_stage == CrossingStage::TunnelUnfold ||
           crossing_stage == CrossingStage::TunnelSetRotor;
  }

  bool is_rough_stage() const
  {
    return crossing_stage == CrossingStage::RoughEntry ||
           crossing_stage == CrossingStage::RoughSetFollow ||
           crossing_stage == CrossingStage::RoughExit ||
           crossing_stage == CrossingStage::RoughSetRotor;
  }

  // 一旦进入通道内部（入口段成功之后），不可被新目标/新人工坐标打断，直到出侧恢复 ROTOR。
  bool is_committed_crossing() const
  {
    return crossing_stage == CrossingStage::TunnelSetFollow ||
           crossing_stage == CrossingStage::TunnelFold ||
           crossing_stage == CrossingStage::TunnelTraverse ||
           crossing_stage == CrossingStage::TunnelUnfold ||
           crossing_stage == CrossingStage::TunnelSetRotor ||
           crossing_stage == CrossingStage::RoughSetFollow ||
           crossing_stage == CrossingStage::RoughExit ||
           crossing_stage == CrossingStage::RoughSetRotor;
  }

  void cancel_active_nav2_if_any()
  {
    if (active_nav2_goal_id != 0)
    {
      output.cancel_nav2_goal = true;
      active_nav2_goal_id = 0;
      active_nav2_is_through = false;
      active_nav2_for_decision_pt = -1;
      active_nav2_for_operator = false;
    }
  }

  Vec2 to_map(Vec2 official) const
  {
    return profile.enable_official_to_map_calibration ? profile.transform.to_map(official) : official;
  }

  Vec2 to_official(Vec2 map) const
  {
    return profile.enable_official_to_map_calibration ? profile.transform.to_official(map) : map;
  }

  void issue_to_pose(Vec2 target_official, bool for_operator, int32_t for_decision_pt)
  {
    cancel_active_nav2_if_any();
    const uint64_t gid = next_nav2_goal_id++;
    const Vec2 map_pt = to_map(target_official);
    active_nav2_goal_id = gid;
    active_nav2_is_through = false;
    active_nav2_target_map = map_pt;
    active_nav2_for_operator = for_operator;
    active_nav2_for_decision_pt = for_decision_pt;
    output.start_nav2_to_pose = Nav2ToPoseRequest{gid, map_pt};
  }

  void issue_through_poses(Vec2 center_official, Vec2 exit_official)
  {
    cancel_active_nav2_if_any();
    const uint64_t gid = next_nav2_goal_id++;
    active_nav2_goal_id = gid;
    active_nav2_is_through = true;
    active_nav2_for_operator = false;
    active_nav2_for_decision_pt = -1;
    output.start_nav2_through_poses =
        Nav2ThroughPosesRequest{gid, to_map(center_official), to_map(exit_official)};
  }

  bool to_pose_succeeded_for_active() const
  {
    return active_nav2_goal_id != 0 && !active_nav2_is_through &&
           input.nav2_to_pose_succeeded_goal_id.has_value() &&
           *input.nav2_to_pose_succeeded_goal_id == active_nav2_goal_id;
  }

  bool through_poses_succeeded_for_active() const
  {
    return active_nav2_goal_id != 0 && active_nav2_is_through &&
           input.nav2_through_poses_succeeded_goal_id.has_value() &&
           *input.nav2_through_poses_succeeded_goal_id == active_nav2_goal_id;
  }

  int32_t current_decision_point_id() const
  {
    if (!has_dec_goal) return -1;
    if (dec_cursor < dec_waypoints.size()) return dec_waypoints[dec_cursor];
    return dec_final_id;
  }

  // ---- BT 节点回调 ----

  BT::NodeStatus read_inputs()
  {
    output = NavigationOutput{};
    planned_step = RouteStep{};

    if (dec_cancel_pending)
    {
      output.decision_goal_status = DecisionGoalStatus::Canceled;
      output.canceled_decision_goal_id = pending_canceled_dec_goal_id;
      pending_canceled_dec_goal_id = 0;
      dec_cancel_pending = false;
    }
    else if (has_dec_goal)
    {
      output.decision_goal_status = DecisionGoalStatus::Running;
    }

    const bool has_valid_pose = input.has_odom && is_finite_vec(input.odom_map);
    if (has_valid_pose)
    {
      current_pose_official = to_official(input.odom_map);
      output.has_sentry_pose = true;
      output.sentry_pose_official = current_pose_official;

      if (!region_frozen)
      {
        const int r = classify(profile, current_pose_official);
        if (r >= 0) current_region_idx = r;
      }
    }
    else
    {
      current_pose_official = Vec2{std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::quiet_NaN()};
      if (!region_frozen)
      {
        current_region_idx = -1;
      }
    }

    // 检查是否收到新操作手坐标（3 条同时成立才建/换人工任务）
    if (input.game_progress == kGameProgressInMatch && input.referee_alive &&
        input.has_operator_target && is_finite_vec(input.operator_target_official))
    {
      const bool is_new =
          !has_last_operator_xy || !same_coord(input.operator_target_official, last_operator_xy);
      if (is_new)
      {
        has_last_operator_xy = true;
        last_operator_xy = input.operator_target_official;
        has_op_task = true;
        op_target_official = input.operator_target_official;
        op_target_region_idx = classify(profile, op_target_official);
        op_arrived = false;
        op_ooc_timing = false;
        op_ooc_start_sec = 0.0;

        // 通道外直接打断旧普通导航；已提交穿越期间先暂存，出洞/出起伏后再切换
        if (!is_committed_crossing())
        {
          route_replan_needed = true;
        }
      }
    }

    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus match_running() const
  {
    return (input.game_progress == kGameProgressInMatch) ? BT::NodeStatus::SUCCESS
                                                         : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus observe_operator()
  {
    if (!has_op_task) return BT::NodeStatus::SUCCESS;

    if (op_arrived)
    {
      if (input.referee_alive && input.out_of_combat)
      {
        if (!op_ooc_timing)
        {
          op_ooc_timing = true;
          op_ooc_start_sec = input.now_sec;
        }
      }
      else
      {
        op_ooc_timing = false;
        op_ooc_start_sec = 0.0;
      }
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus operator_clear_10s() const
  {
    if (!has_op_task || !op_arrived || !op_ooc_timing ||
        !input.referee_alive || !input.out_of_combat)
    {
      return BT::NodeStatus::FAILURE;
    }
    return ((input.now_sec - op_ooc_start_sec) >= kOperatorReleaseSec) ? BT::NodeStatus::SUCCESS
                                                                       : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus consume_operator()
  {
    // 只清当前人工任务，不清 last_operator_xy（防止裁判重发同一坐标被误判为新点击）
    has_op_task = false;
    op_arrived = false;
    op_ooc_timing = false;
    op_ooc_start_sec = 0.0;
    if (!is_committed_crossing())
    {
      cancel_active_nav2_if_any();
      if (crossing_stage == CrossingStage::TunnelEntry ||
          crossing_stage == CrossingStage::RoughEntry)
      {
        crossing_stage = CrossingStage::None;
      }
      route_replan_needed = true;
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus select_operator_target()
  {
    if (!has_op_task) return BT::NodeStatus::FAILURE;
    active_goal_kind = ActiveGoalKind::Operator;
    active_target_official = op_target_official;
    active_target_region_idx = op_target_region_idx;
    active_decision_point_id = -1;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus select_decision_target()
  {
    if (!has_dec_goal)
    {
      active_goal_kind = ActiveGoalKind::None;
      active_decision_point_id = -1;
      return BT::NodeStatus::SUCCESS;
    }

    const int32_t pt_id = current_decision_point_id();
    const Point* pt = find_point(table(profile, enable_tunnel), pt_id);
    if (!pt)
    {
      active_goal_kind = ActiveGoalKind::None;
      active_decision_point_id = -1;
      return BT::NodeStatus::SUCCESS;
    }

    active_goal_kind = ActiveGoalKind::Decision;
    active_target_official = pt->xy;
    active_target_region_idx = region_index(profile, pt->region);
    active_decision_point_id = pt_id;
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus select_configured_region_route()
  {
    // 已提交穿越期间冻结路线，不再重选或打断当前通道
    if (is_committed_crossing())
    {
      planned_step = active_crossing;
      return BT::NodeStatus::SUCCESS;
    }

    if (active_goal_kind == ActiveGoalKind::None)
    {
      cancel_active_nav2_if_any();
      crossing_stage = CrossingStage::None;
      planned_step.kind = RouteStepKind::None;
      route_replan_needed = true;
      return BT::NodeStatus::SUCCESS;
    }

    // 若人工任务已到达点位且正在等 10s 脱战释放，不再重复发普通导航目标
    if (active_goal_kind == ActiveGoalKind::Operator && op_arrived)
    {
      planned_step.kind = RouteStepKind::None;
      route_replan_needed = true;
      return BT::NodeStatus::SUCCESS;
    }

    // 入口段（TunnelEntry / RoughEntry）且目标未变化时锁定当前通道，避免同段内每拍重选震荡
    if ((crossing_stage == CrossingStage::TunnelEntry ||
         crossing_stage == CrossingStage::RoughEntry) &&
        !route_replan_needed &&
        current_region_idx == last_routed_from_region &&
        active_target_region_idx == last_routed_to_region &&
        active_goal_kind == last_routed_goal_kind)
    {
      planned_step = active_crossing;
      return BT::NodeStatus::SUCCESS;
    }

    planned_step = plan_route_step(profile, enable_tunnel, current_region_idx,
                                   current_pose_official, active_target_region_idx);
    last_routed_from_region = current_region_idx;
    last_routed_to_region = active_target_region_idx;
    last_routed_goal_kind = active_goal_kind;
    route_replan_needed = false;

    if (planned_step.kind == RouteStepKind::Tunnel)
    {
      if (!is_tunnel_stage() || active_crossing.crossing_id != planned_step.crossing_id ||
          active_crossing.entry_region_idx != planned_step.entry_region_idx)
      {
        cancel_active_nav2_if_any();
        active_crossing = planned_step;
        crossing_stage = is_tunnel_stage() ? CrossingStage::TunnelEntry : CrossingStage::None;
      }
    }
    else if (planned_step.kind == RouteStepKind::Rough)
    {
      if (!is_rough_stage() || active_crossing.crossing_id != planned_step.crossing_id ||
          active_crossing.entry_region_idx != planned_step.entry_region_idx)
      {
        cancel_active_nav2_if_any();
        active_crossing = planned_step;
        crossing_stage = is_rough_stage() ? CrossingStage::RoughEntry : CrossingStage::None;
      }
    }
    else
    {
      if (crossing_stage != CrossingStage::None)
      {
        cancel_active_nav2_if_any();
        crossing_stage = CrossingStage::None;
      }
    }

    return BT::NodeStatus::SUCCESS;
  }

  // ---- 过洞事务节点 ----

  BT::NodeStatus needs_tunnel() const
  {
    return (is_tunnel_stage() || planned_step.kind == RouteStepKind::Tunnel)
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus prepare_tunnel()
  {
    if (crossing_stage == CrossingStage::None)
    {
      active_crossing = planned_step;
      crossing_stage = CrossingStage::TunnelEntry;
    }
    output.phase = (crossing_stage == CrossingStage::TunnelEntry)
                       ? static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal)
                       : static_cast<uint8_t>(NavPhase::Tunnel);
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus navigate_tunnel_entry()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    if (crossing_stage != CrossingStage::TunnelEntry)
    {
      output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
      return BT::NodeStatus::SUCCESS;  // 有记忆 Sequence 语义：已过阶段不重跑
    }
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (to_pose_succeeded_for_active())
    {
      active_nav2_goal_id = 0;
      region_frozen = true;
      crossing_stage = CrossingStage::TunnelSetFollow;
      output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
      return BT::NodeStatus::SUCCESS;
    }
    if (active_nav2_goal_id == 0)
    {
      issue_to_pose(active_crossing.entry_official, false, -1);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus tunnel_set_follow()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
    if (crossing_stage != CrossingStage::TunnelSetFollow) return BT::NodeStatus::SUCCESS;
    if (input.chassis_mode == ChassisMode::Follow)
    {
      crossing_stage = CrossingStage::TunnelFold;
      return BT::NodeStatus::SUCCESS;
    }
    output.chassis_mode_cmd = ChassisMode::Follow;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus request_fold()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
    if (crossing_stage != CrossingStage::TunnelFold) return BT::NodeStatus::SUCCESS;
    if (input.fold_state == FoldState::Folded)
    {
      crossing_stage = CrossingStage::TunnelTraverse;
      return BT::NodeStatus::SUCCESS;
    }
    output.fold_cmd = FoldCmd::Fold;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus traverse_tunnel()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
    if (crossing_stage != CrossingStage::TunnelTraverse) return BT::NodeStatus::SUCCESS;
    if (through_poses_succeeded_for_active())
    {
      active_nav2_goal_id = 0;
      crossing_stage = CrossingStage::TunnelUnfold;
      return BT::NodeStatus::SUCCESS;
    }
    if (active_nav2_goal_id == 0)
    {
      issue_through_poses(active_crossing.center_official, active_crossing.exit_official);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus request_unfold()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
    if (crossing_stage != CrossingStage::TunnelUnfold) return BT::NodeStatus::SUCCESS;
    if (input.fold_state == FoldState::Unfolded)
    {
      crossing_stage = CrossingStage::TunnelSetRotor;
      return BT::NodeStatus::SUCCESS;
    }
    output.fold_cmd = FoldCmd::Unfold;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus tunnel_set_rotor()
  {
    if (!is_tunnel_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(NavPhase::Tunnel);
    if (crossing_stage != CrossingStage::TunnelSetRotor) return BT::NodeStatus::SUCCESS;
    if (input.chassis_mode == ChassisMode::Rotor)
    {
      return BT::NodeStatus::SUCCESS;
    }
    output.chassis_mode_cmd = ChassisMode::Rotor;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus complete_tunnel()
  {
    if (crossing_stage != CrossingStage::TunnelSetRotor) return BT::NodeStatus::FAILURE;
    current_region_idx = active_crossing.exit_region_idx;
    region_frozen = false;
    crossing_stage = CrossingStage::None;
    route_replan_needed = true;
    return BT::NodeStatus::SUCCESS;
  }

  // ---- 起伏事务节点 ----

  BT::NodeStatus needs_rough() const
  {
    return (is_rough_stage() || planned_step.kind == RouteStepKind::Rough)
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus prepare_rough()
  {
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (crossing_stage == CrossingStage::None)
    {
      active_crossing = planned_step;
      crossing_stage = CrossingStage::RoughEntry;
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus navigate_rough_entry()
  {
    if (!is_rough_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (crossing_stage != CrossingStage::RoughEntry) return BT::NodeStatus::SUCCESS;
    if (to_pose_succeeded_for_active())
    {
      active_nav2_goal_id = 0;
      region_frozen = true;
      crossing_stage = CrossingStage::RoughSetFollow;
      return BT::NodeStatus::SUCCESS;
    }
    if (active_nav2_goal_id == 0)
    {
      issue_to_pose(active_crossing.entry_official, false, -1);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus rough_set_follow()
  {
    if (!is_rough_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (crossing_stage != CrossingStage::RoughSetFollow) return BT::NodeStatus::SUCCESS;
    if (input.chassis_mode == ChassisMode::Follow)
    {
      crossing_stage = CrossingStage::RoughExit;
      return BT::NodeStatus::SUCCESS;
    }
    output.chassis_mode_cmd = ChassisMode::Follow;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus navigate_rough_exit()
  {
    if (!is_rough_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (crossing_stage != CrossingStage::RoughExit) return BT::NodeStatus::SUCCESS;
    if (to_pose_succeeded_for_active())
    {
      active_nav2_goal_id = 0;
      crossing_stage = CrossingStage::RoughSetRotor;
      return BT::NodeStatus::SUCCESS;
    }
    if (active_nav2_goal_id == 0)
    {
      issue_to_pose(active_crossing.exit_official, false, -1);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus rough_set_rotor()
  {
    if (!is_rough_stage()) return BT::NodeStatus::FAILURE;
    output.phase = static_cast<uint8_t>(has_op_task ? NavPhase::Operator : NavPhase::Normal);
    if (crossing_stage != CrossingStage::RoughSetRotor) return BT::NodeStatus::SUCCESS;
    if (input.chassis_mode == ChassisMode::Rotor)
    {
      return BT::NodeStatus::SUCCESS;
    }
    output.chassis_mode_cmd = ChassisMode::Rotor;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus complete_rough()
  {
    if (crossing_stage != CrossingStage::RoughSetRotor) return BT::NodeStatus::FAILURE;
    current_region_idx = active_crossing.exit_region_idx;
    region_frozen = false;
    crossing_stage = CrossingStage::None;
    route_replan_needed = true;
    return BT::NodeStatus::SUCCESS;
  }

  // ---- 普通导航与不可达保持 ----

  BT::NodeStatus needs_direct_nav() const
  {
    return (planned_step.kind == RouteStepKind::Direct) ? BT::NodeStatus::SUCCESS
                                                        : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus navigate_direct()
  {
    if (planned_step.kind != RouteStepKind::Direct)
    {
      return BT::NodeStatus::FAILURE;
    }
    if (active_goal_kind == ActiveGoalKind::Operator)
    {
      output.phase = static_cast<uint8_t>(NavPhase::Operator);
      if (to_pose_succeeded_for_active() && active_nav2_for_operator)
      {
        active_nav2_goal_id = 0;
        op_arrived = true;
        if (input.referee_alive && input.out_of_combat)
        {
          op_ooc_timing = true;
          op_ooc_start_sec = input.now_sec;
        }
        return BT::NodeStatus::SUCCESS;
      }
      const Vec2 desired_map = to_map(active_target_official);
      if (active_nav2_goal_id == 0 || !active_nav2_for_operator ||
          !same_coord(active_nav2_target_map, desired_map))
      {
        issue_to_pose(active_target_official, true, -1);
      }
      return BT::NodeStatus::RUNNING;
    }

    // Decision 普通导航
    output.phase = static_cast<uint8_t>(NavPhase::Normal);
    if (to_pose_succeeded_for_active() && !active_nav2_for_operator &&
        active_nav2_for_decision_pt == active_decision_point_id)
    {
      active_nav2_goal_id = 0;
      if (dec_cursor < dec_waypoints.size())
      {
        ++dec_cursor;  // 途经点到达：推进到下一途经点或最终点
        route_replan_needed = true;
        return BT::NodeStatus::SUCCESS;
      }
      // 最终点到达：Action SUCCEEDED
      output.decision_goal_status = DecisionGoalStatus::Succeeded;
      output.succeeded_decision_goal_id = current_dec_goal_id;
      output.finished_decision_target_id = dec_final_id;
      has_dec_goal = false;
      current_dec_goal_id = 0;
      dec_final_id = -1;
      dec_waypoints.clear();
      dec_cursor = 0;
      route_replan_needed = true;
      return BT::NodeStatus::SUCCESS;
    }

    const Vec2 desired_map = to_map(active_target_official);
    if (active_nav2_goal_id == 0 || active_nav2_for_operator ||
        active_nav2_for_decision_pt != active_decision_point_id ||
        !same_coord(active_nav2_target_map, desired_map))
    {
      issue_to_pose(active_target_official, false, active_decision_point_id);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus hold_unsupported()
  {
    // 洞外切到不可达目标或边界点时，立即取消旧的普通 Nav2 目标
    cancel_active_nav2_if_any();
    // 人工占用且已到点等待 10s 或点不可达期间：phase 保持 3，不发 Nav2
    if (active_goal_kind == ActiveGoalKind::Operator)
    {
      output.phase = static_cast<uint8_t>(NavPhase::Operator);
      return BT::NodeStatus::RUNNING;
    }
    // 无目标或不可达跨区：不提交 Nav2 目标，phase 保持 0，决策 Action 保持 RUNNING
    output.phase = static_cast<uint8_t>(NavPhase::Idle);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus standby()
  {
    cancel_active_nav2_if_any();
    region_frozen = false;
    crossing_stage = CrossingStage::None;
    route_replan_needed = true;
    last_routed_from_region = -1;
    last_routed_to_region = -1;
    last_routed_goal_kind = ActiveGoalKind::None;

    // 比赛不进行时清除人工任务与坐标去重记录
    has_last_operator_xy = false;
    has_op_task = false;
    op_arrived = false;
    op_ooc_timing = false;
    op_ooc_start_sec = 0.0;

    // 比赛结束按约定取消活动决策 Goal
    if (has_dec_goal)
    {
      has_dec_goal = false;
      dec_final_id = -1;
      dec_waypoints.clear();
      dec_cursor = 0;
      output.decision_goal_status = DecisionGoalStatus::Canceled;
      output.canceled_decision_goal_id = current_dec_goal_id;
      current_dec_goal_id = 0;
    }

    output.phase = static_cast<uint8_t>(NavPhase::Idle);
    return BT::NodeStatus::SUCCESS;
  }

  void register_stateful(const std::string& name, CallbackStatefulAction::Callback cb)
  {
    factory.registerBuilder<CallbackStatefulAction>(
        name, [cb = std::move(cb)](const std::string& n, const BT::NodeConfig& cfg) {
          return std::make_unique<CallbackStatefulAction>(n, cfg, cb);
        });
  }

  void register_nodes()
  {
    factory.registerSimpleAction("ReadInputs", [this](BT::TreeNode&) { return read_inputs(); });
    factory.registerSimpleCondition("MatchRunning", [this](BT::TreeNode&) { return match_running(); });
    factory.registerSimpleAction("ObserveOperator", [this](BT::TreeNode&) { return observe_operator(); });
    factory.registerSimpleCondition("HasOperatorTask", [this](BT::TreeNode&) {
      return has_op_task ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    factory.registerSimpleCondition("OperatorClear10s",
                                    [this](BT::TreeNode&) { return operator_clear_10s(); });
    factory.registerSimpleAction("ConsumeOperator", [this](BT::TreeNode&) { return consume_operator(); });
    factory.registerSimpleAction("SelectOperatorTarget",
                                 [this](BT::TreeNode&) { return select_operator_target(); });
    factory.registerSimpleAction("SelectDecisionTarget",
                                 [this](BT::TreeNode&) { return select_decision_target(); });
    factory.registerSimpleAction("SelectConfiguredRegionRoute",
                                 [this](BT::TreeNode&) { return select_configured_region_route(); });

    factory.registerSimpleCondition("NeedsTunnel", [this](BT::TreeNode&) { return needs_tunnel(); });
    factory.registerSimpleAction("PrepareTunnel", [this](BT::TreeNode&) { return prepare_tunnel(); });
    register_stateful("NavigateEntry", [this]() { return navigate_tunnel_entry(); });
    register_stateful("SetFollow", [this]() {
      return is_tunnel_stage() ? tunnel_set_follow() : rough_set_follow();
    });
    register_stateful("RequestFold", [this]() { return request_fold(); });
    register_stateful("TraverseTunnel", [this]() { return traverse_tunnel(); });
    register_stateful("RequestUnfold", [this]() { return request_unfold(); });
    register_stateful("SetRotor", [this]() {
      return is_tunnel_stage() ? tunnel_set_rotor() : rough_set_rotor();
    });
    factory.registerSimpleAction("CompleteTunnel", [this](BT::TreeNode&) { return complete_tunnel(); });

    factory.registerSimpleCondition("NeedsRough", [this](BT::TreeNode&) { return needs_rough(); });
    factory.registerSimpleAction("PrepareRough", [this](BT::TreeNode&) { return prepare_rough(); });
    register_stateful("NavigateRoughEntry", [this]() { return navigate_rough_entry(); });
    register_stateful("NavigateRoughExit", [this]() { return navigate_rough_exit(); });
    factory.registerSimpleAction("CompleteRough", [this](BT::TreeNode&) { return complete_rough(); });

    factory.registerSimpleCondition("NeedsDirectNav", [this](BT::TreeNode&) { return needs_direct_nav(); });
    register_stateful("NavigateDirect", [this]() { return navigate_direct(); });
    register_stateful("HoldUnsupported", [this]() { return hold_unsupported(); });
    factory.registerSimpleAction("Standby", [this](BT::TreeNode&) { return standby(); });
  }
};

NavigationEngine::NavigationEngine(Profile profile, bool enable_tunnel,
                                   const std::string& tree_xml_path)
    : impl_(std::make_unique<Impl>(std::move(profile), enable_tunnel, tree_xml_path))
{
}

NavigationEngine::~NavigationEngine() = default;

bool NavigationEngine::is_valid_goal(int32_t target_point_id,
                                     const std::vector<int32_t>& route_point_ids) const
{
  const PointTable& tbl = table(impl_->profile, impl_->enable_tunnel);
  if (!find_point(tbl, target_point_id)) return false;
  for (int32_t wp : route_point_ids)
  {
    if (!find_point(tbl, wp)) return false;
  }
  return true;
}

bool NavigationEngine::submit_decision_goal(int32_t target_point_id,
                                            const std::vector<int32_t>& route_point_ids,
                                            std::string& reject_reason)
{
  const PointTable& tbl = table(impl_->profile, impl_->enable_tunnel);
  if (!find_point(tbl, target_point_id))
  {
    reject_reason = "非法 target_point_id: " + std::to_string(target_point_id);
    return false;
  }
  for (int32_t wp : route_point_ids)
  {
    if (!find_point(tbl, wp))
    {
      reject_reason = "非法 route_point_id: " + std::to_string(wp);
      return false;
    }
  }

  if (impl_->has_dec_goal)
  {
    impl_->pending_canceled_dec_goal_id = impl_->current_dec_goal_id;
    impl_->dec_cancel_pending = true;
  }
  impl_->has_dec_goal = true;
  impl_->current_dec_goal_id = impl_->next_dec_goal_id++;
  impl_->dec_final_id = target_point_id;
  impl_->dec_waypoints = route_point_ids;
  impl_->dec_cursor = 0;
  impl_->route_replan_needed = true;
  reject_reason.clear();
  return true;
}

void NavigationEngine::cancel_decision_goal()
{
  if (impl_->has_dec_goal)
  {
    impl_->has_dec_goal = false;
    impl_->pending_canceled_dec_goal_id = impl_->current_dec_goal_id;
    impl_->current_dec_goal_id = 0;
    impl_->dec_final_id = -1;
    impl_->dec_waypoints.clear();
    impl_->dec_cursor = 0;
    impl_->dec_cancel_pending = true;
    impl_->route_replan_needed = true;
  }
}

NavigationOutput NavigationEngine::tick(const NavigationInput& input)
{
  impl_->input = input;
  impl_->tree.tickOnce();
  return impl_->output;
}

int NavigationEngine::current_region_idx() const { return impl_->current_region_idx; }
bool NavigationEngine::has_operator_task() const { return impl_->has_op_task; }
bool NavigationEngine::in_committed_crossing() const { return impl_->is_committed_crossing(); }
uint64_t NavigationEngine::active_nav2_goal_id() const { return impl_->active_nav2_goal_id; }
uint64_t NavigationEngine::active_decision_goal_id() const { return impl_->current_dec_goal_id; }

}  // namespace bbt_decide
