// BBT 导航执行器 B（纯 C++ 核心 + BehaviorTree.CPP，不依赖 ROS）。
// 设计依据：docs/decision-logic.md 第 5–11 节、docs/navigation-executor.md、docs/refactor-plan.md 第 3.3 节。
// 负责查点表、坐标变换、区域分类、跨区路由、过洞/起伏事务、操作手接管与 10s 脱战释放。
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "bbt_decide/map_config.hpp"

namespace bbt_decide
{

enum class NavPhase : uint8_t
{
  Idle = 0,
  Normal = 1,
  Tunnel = 2,
  Operator = 3,
};

enum class ChassisMode : uint8_t
{
  Relax = 0,
  Independent = 1,
  Rotor = 2,
  Follow = 3,
  Unknown = 255,
};

enum class FoldState : uint8_t
{
  Unknown = 0,
  Folding = 1,
  Folded = 2,
  Unfolding = 3,
  Unfolded = 4,
};

enum class FoldCmd : uint8_t
{
  Hold = 0,
  Fold = 1,
  Unfold = 2,
};

enum class DecisionGoalStatus : uint8_t
{
  None = 0,
  Running = 1,
  Succeeded = 2,
  Canceled = 3,
};

// 路由一步规划结果（供单测与执行器共用）。
enum class RouteStepKind : uint8_t
{
  None = 0,
  Direct = 1,
  Tunnel = 2,
  Rough = 3,
  Unsupported = 4,
};

struct RouteStep
{
  RouteStepKind kind = RouteStepKind::None;
  std::string crossing_id;
  Vec2 entry_official;
  Vec2 center_official;
  Vec2 exit_official;
  int entry_region_idx = -1;
  int exit_region_idx = -1;
};

// 从 current_region_idx 到 target_region_idx 规划下一步（少段优先，洞看中心距，起伏看入口距，等距按 id 字典序）。
RouteStep plan_route_step(const Profile& profile, bool enable_tunnel,
                          int current_region_idx, Vec2 current_pose_official,
                          int target_region_idx);

struct Nav2ToPoseRequest
{
  uint64_t goal_id = 0;
  Vec2 target_map;
};

struct Nav2ThroughPosesRequest
{
  uint64_t goal_id = 0;
  Vec2 center_map;
  Vec2 exit_map;
};

struct NavigationInput
{
  double now_sec = 0.0;

  // 来自 A 的 /referee/state
  uint8_t game_progress = 0;  // 4 表示比赛进行中
  bool referee_alive = false;
  bool out_of_combat = false;
  bool has_operator_target = false;
  Vec2 operator_target_official;  // A 已按 own_team 转成己方 decision 坐标

  // 来自定位 /odom（Nav2 map 系）
  bool has_odom = false;
  Vec2 odom_map;

  // 来自电控反馈
  ChassisMode chassis_mode = ChassisMode::Unknown;
  FoldState fold_state = FoldState::Unknown;

  // 来自 Nav2 Action 客户端的完成回执（用 goal_id 做代数隔离）
  std::optional<uint64_t> nav2_to_pose_succeeded_goal_id;
  std::optional<uint64_t> nav2_through_poses_succeeded_goal_id;
};

struct NavigationOutput
{
  uint8_t phase = 0;  // NavPhase

  bool has_sentry_pose = false;
  Vec2 sentry_pose_official;

  std::optional<ChassisMode> chassis_mode_cmd;
  std::optional<FoldCmd> fold_cmd;

  bool cancel_nav2_goal = false;
  std::optional<Nav2ToPoseRequest> start_nav2_to_pose;
  std::optional<Nav2ThroughPosesRequest> start_nav2_through_poses;

  DecisionGoalStatus decision_goal_status = DecisionGoalStatus::None;
  int32_t finished_decision_target_id = -1;
  uint64_t succeeded_decision_goal_id = 0;
  uint64_t canceled_decision_goal_id = 0;
};

class NavigationEngine
{
public:
  NavigationEngine(Profile profile, bool enable_tunnel,
                   const std::string& tree_xml_path = "");
  ~NavigationEngine();

  NavigationEngine(const NavigationEngine&) = delete;
  NavigationEngine& operator=(const NavigationEngine&) = delete;

  // 只校验点 ID 是否在当前点表中存在（供 ROS Action handle_goal 阶段 REJECT 非法 ID）。
  bool is_valid_goal(int32_t target_point_id,
                     const std::vector<int32_t>& route_point_ids) const;

  // 接收 D 的导航 Goal；若 target_point_id 或 route_point_ids 非法则返回 false（REJECT）。
  // 合法则取消旧 Goal（若有），接受新 Goal 并排队等待执行。
  bool submit_decision_goal(int32_t target_point_id,
                            const std::vector<int32_t>& route_point_ids,
                            std::string& reject_reason);

  // D 显式取消当前活动导航 Goal。
  void cancel_decision_goal();

  // 20 Hz 驱动一次 B 的行为树。
  NavigationOutput tick(const NavigationInput& input);

  // 只读状态查询（供测试与调试）
  bool calibration_enabled() const;
  double calibration_rotation_deg() const;
  std::optional<Vec2> map_to_official(Vec2 map) const;
  int current_region_idx() const;
  bool has_operator_task() const;
  bool in_committed_crossing() const;
  uint64_t active_nav2_goal_id() const;
  uint64_t active_decision_goal_id() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bbt_decide
