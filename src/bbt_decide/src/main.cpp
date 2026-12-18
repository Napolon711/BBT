// BBT 决策 D ROS 2 节点：加载 maps.yaml 与 decision_params.yaml，
// 以 20 Hz 驱动 DecisionEngine，并通过 RefereeClient / AimClient / Nav2-style Action 与 A、B、C 交接。
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rm2027_interfaces/action/navigation_target.hpp>
#include <rm2027_interfaces/msg/aim_cue.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "bbt_decide/aim_client.hpp"
#include "bbt_decide/decision_engine.hpp"
#include "bbt_decide/map_config.hpp"
#include "bbt_decide/referee_client.hpp"

namespace bbt_decide
{
namespace
{

bool require_bool_param(rclcpp::Node& node, const std::string& name)
{
  try
  {
    return node.declare_parameter<bool>(name);
  }
  catch (const std::exception&)
  {
    throw std::invalid_argument(name + " 必填：true 或 false");
  }
}

class DecisionNode final : public rclcpp::Node
{
public:
  using NavAction = rm2027_interfaces::action::NavigationTarget;
  using NavGoalHandle = rclcpp_action::ClientGoalHandle<NavAction>;
  using Clock = std::chrono::steady_clock;

  DecisionNode() : Node("bbt_decide")
  {
    const double hz = declare_parameter<double>("tick_hz", 20.0);
    if (!std::isfinite(hz) || hz < 1.0 || hz > 200.0)
    {
      throw std::invalid_argument("tick_hz 必须在 [1, 200] 范围内");
    }

    const std::string map_type = declare_parameter<std::string>("map_type", "");
    if (map_type.empty())
    {
      throw std::invalid_argument("map_type 必填：UC | UL | unofficial_mystery");
    }
    const bool enable_tunnel = require_bool_param(*this, "enable_tunnel");

    const std::string share = ament_index_cpp::get_package_share_directory("bbt_decide");
    std::string maps_file = declare_parameter<std::string>("maps_file", "");
    if (maps_file.empty()) maps_file = share + "/config/maps.yaml";
    std::string params_file = declare_parameter<std::string>("params_file", "");
    if (params_file.empty()) params_file = share + "/config/decision_params.yaml";
    std::string tree_file = declare_parameter<std::string>("tree_file", "");
    if (tree_file.empty()) tree_file = share + "/trees/decision.xml";

    Profile profile;
    std::string err;
    if (!load_maps(maps_file, map_type, enable_tunnel, profile, err))
    {
      throw std::runtime_error("地图加载失败: " + err);
    }
    DecisionParams params;
    if (!load_decision_params(params_file, params, err))
    {
      throw std::runtime_error("决策参数加载失败: " + err);
    }

    engine_ = std::make_unique<DecisionEngine>(std::move(profile), enable_tunnel, params, tree_file);
    start_tp_ = Clock::now();

    // ---- 长期执行器客户端 ----
    ref_client_ = std::make_unique<RefereeClient>(*this);
    aim_client_ = std::make_unique<AimClient>(*this);
    cue_pub_ = create_publisher<rm2027_interfaces::msg::AimCue>(
        "/aim_executor/cue",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
    nav_client_ = rclcpp_action::create_client<NavAction>(this, "/navigation_executor/navigate");

    // ---- 订阅 B 的位姿与执行阶段 ----
    pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/sentry_pose", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          const double x = msg->pose.pose.position.x;
          const double y = msg->pose.pose.position.y;
          if (std::isfinite(x) && std::isfinite(y))
          {
            has_pose_ = true;
            pose_xy_ = Vec2{x, y};
          }
        });
    phase_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/navigation_executor/phase", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          nav_phase_ = msg->data;
        });

    const auto period = std::chrono::duration<double>(1.0 / hz);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               [this] { on_tick(); });

    RCLCPP_INFO(get_logger(), "D 决策节点就绪: map=%s enable_tunnel=%s",
                map_type.c_str(), enable_tunnel ? "true" : "false");
  }

private:
  void on_tick()
  {
    const auto now = Clock::now();
    const double now_sec = std::chrono::duration<double>(now - start_tp_).count();

    const auto ref_state = ref_client_->state();

    DecisionInput in;
    in.now_sec = now_sec;
    in.has_referee_data = ref_state.has_value();
    if (ref_state.has_value())
    {
      in.referee_alive = ref_state->referee_alive;
      in.game_progress = ref_state->game_progress;
      in.hp = ref_state->remain_hp;
      in.max_hp = ref_state->max_hp;
      in.ammo_known = (ref_state->bullet_17_remain != 65535);
      in.ammo = ref_state->bullet_17_remain;
      in.gold = ref_state->remaining_gold_coin;
      in.can_remote_ammo = ref_state->can_remote_ammo;
      in.team_allowance_known = (ref_state->team_allowance_left != 65535);
      in.team_allowance_left = ref_state->team_allowance_left;
      in.out_of_combat = ref_state->out_of_combat;
      in.injury_total_damage = static_cast<int64_t>(ref_state->injury_total_damage);

      in.own_outpost_known =
          (ref_state->outpost_own_control <= 2 && ref_state->outpost_own_hp != 65535);
      in.own_outpost_hp = ref_state->outpost_own_hp;
      in.own_outpost_ctrl = ref_state->outpost_own_control;

      in.enemy_outpost_known =
          (ref_state->outpost_enemy_control <= 2 && ref_state->outpost_enemy_hp != 65535);
      in.enemy_outpost_ctrl = ref_state->outpost_enemy_control;
    }
    in.has_pose = has_pose_;
    in.pose_xy = pose_xy_;
    in.nav_phase = nav_phase_;
    in.nav_succeeded_target_id = nav_succeeded_target_id_;
    nav_succeeded_target_id_.reset();
    in.referee_request_in_flight = ref_client_->busy();

    const DecisionOutput out = engine_->tick(in);

    // 1. 下发导航意图给 B
    sync_navigation_goal(out);

    // 2. 下发裁判采购意图给 A
    if (out.referee_intent.operation != RefereeOperation::None)
    {
      RefereeClient::Intent intent;
      if (out.referee_intent.operation == RefereeOperation::RemoteAmmo)
      {
        intent.operation = RefereeClient::Intent::REMOTE_AMMO;
        intent.ammo_amount = 0;
      }
      else
      {
        intent.operation = RefereeClient::Intent::LOCAL_AMMO;
        intent.ammo_amount = out.referee_intent.ammo_amount;
      }
      ref_client_->enqueue(intent);
    }
    ref_client_->submit_pending();

    // 3. 四字段去重下发自瞄意图给 C
    aim_client_->submit(out.aim_intent.target_type, out.aim_intent.target_id,
                        out.aim_intent.fire, out.aim_intent.free_fire);

    // 4. 高频水平预瞄流：每个 tick 都发一帧（无效时 valid=false），作为自瞄的决策存活心跳
    rm2027_interfaces::msg::AimCue cue;
    cue.request_id = aim_client_->current_request_id();
    cue.valid = out.cue_intent.valid;
    cue.target_yaw = out.cue_intent.valid ? out.cue_intent.target_yaw : 0.0;
    cue_pub_->publish(cue);
  }

  void sync_navigation_goal(const DecisionOutput& out)
  {
    if (!out.has_nav_goal)
    {
      ++nav_goal_gen_;
      if (active_nav_goal_handle_ && !nav_cancel_sent_)
      {
        nav_cancel_sent_ = true;
        nav_client_->async_cancel_goal(active_nav_goal_handle_);
      }
      active_nav_goal_handle_.reset();
      nav_goal_in_flight_ = false;
      nav_cancel_sent_ = false;
      desired_nav_target_id_.reset();
      desired_route_point_ids_.clear();
      return;
    }

    // 之前目标已 SUCCEEDED 后又进入操作手接管（phase==3）或过洞（phase==2）：清去重，让 B 重新暂存，释放/出洞后自动归位
    if ((nav_phase_ == 3 || nav_phase_ == 2) && !nav_goal_in_flight_ &&
        desired_nav_target_id_.has_value())
    {
      desired_nav_target_id_.reset();
      desired_route_point_ids_.clear();
    }

    if (desired_nav_target_id_.has_value() && *desired_nav_target_id_ == out.target_point_id &&
        desired_route_point_ids_ == out.route_point_ids)
    {
      return;
    }

    if (!nav_client_->action_server_is_ready())
    {
      return;
    }

    if (active_nav_goal_handle_ && !nav_cancel_sent_)
    {
      nav_cancel_sent_ = true;
      nav_client_->async_cancel_goal(active_nav_goal_handle_);
    }
    active_nav_goal_handle_.reset();

    desired_nav_target_id_ = out.target_point_id;
    desired_route_point_ids_ = out.route_point_ids;
    nav_cancel_sent_ = false;
    nav_goal_in_flight_ = true;

    NavAction::Goal goal;
    goal.target_point_id = out.target_point_id;
    goal.route_point_ids = out.route_point_ids;

    const uint64_t gen = ++nav_goal_gen_;
    rclcpp_action::Client<NavAction>::SendGoalOptions opts;
    opts.goal_response_callback = [this, gen](const NavGoalHandle::SharedPtr& handle) {
      if (gen != nav_goal_gen_)
      {
        if (handle) nav_client_->async_cancel_goal(handle);
        return;
      }
      if (!handle)
      {
        nav_goal_in_flight_ = false;
        RCLCPP_ERROR(get_logger(), "B 拒绝非法导航目标 ID");
        return;
      }
      active_nav_goal_handle_ = handle;
    };
    opts.result_callback = [this, gen, target_id = out.target_point_id](
                               const NavGoalHandle::WrappedResult& result) {
      if (gen != nav_goal_gen_) return;
      active_nav_goal_handle_.reset();
      nav_goal_in_flight_ = false;
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
      {
        nav_succeeded_target_id_ = target_id;
      }
      else
      {
        // 意外被取消/中止时清除去重，允许后续按需重发
        desired_nav_target_id_.reset();
        desired_route_point_ids_.clear();
      }
    };
    nav_client_->async_send_goal(goal, opts);
  }

  std::unique_ptr<DecisionEngine> engine_;
  Clock::time_point start_tp_;

  std::unique_ptr<RefereeClient> ref_client_;
  std::unique_ptr<AimClient> aim_client_;
  rclcpp::Publisher<rm2027_interfaces::msg::AimCue>::SharedPtr cue_pub_;

  bool has_pose_ = false;
  Vec2 pose_xy_;
  uint8_t nav_phase_ = 0;

  std::optional<int32_t> desired_nav_target_id_;
  std::vector<int32_t> desired_route_point_ids_;
  std::optional<int32_t> nav_succeeded_target_id_;
  NavGoalHandle::SharedPtr active_nav_goal_handle_;
  bool nav_goal_in_flight_ = false;
  bool nav_cancel_sent_ = false;
  uint64_t nav_goal_gen_ = 0;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr phase_sub_;
  rclcpp_action::Client<NavAction>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace bbt_decide

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<bbt_decide::DecisionNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("bbt_decide"), "启动/运行失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
