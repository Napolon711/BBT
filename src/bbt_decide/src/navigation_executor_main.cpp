// BBT 导航执行器 B ROS 2 常驻节点：加载 maps.yaml，
// 以 20 Hz 驱动 NavigationEngine，独立管理 Nav2 Action、底盘模式、折叠与操作手接管。
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rm2027_interfaces/action/navigation_target.hpp>
#include <rm2027_interfaces/msg/referee_state.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "bbt_decide/map_config.hpp"
#include "bbt_decide/navigation_engine.hpp"

namespace bbt_decide
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

volatile std::sig_atomic_t g_shutdown_requested = 0;

void handle_sigterm(int)
{
  g_shutdown_requested = 1;
}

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

class NavigationExecutorNode final : public rclcpp::Node
{
public:
  using NavTargetAction = rm2027_interfaces::action::NavigationTarget;
  using NavTargetGoalHandle = rclcpp_action::ServerGoalHandle<NavTargetAction>;
  using ToPoseAction = nav2_msgs::action::NavigateToPose;
  using ToPoseGoalHandle = rclcpp_action::ClientGoalHandle<ToPoseAction>;
  using ThroughPosesAction = nav2_msgs::action::NavigateThroughPoses;
  using ThroughPosesGoalHandle = rclcpp_action::ClientGoalHandle<ThroughPosesAction>;
  using Clock = std::chrono::steady_clock;

  NavigationExecutorNode() : Node("bbt_navigation_executor")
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
    std::string tree_file = declare_parameter<std::string>("tree_file", "");
    if (tree_file.empty()) tree_file = share + "/trees/navigation.xml";

    Profile profile;
    std::string err;
    if (!load_maps(maps_file, map_type, enable_tunnel, profile, err))
    {
      throw std::runtime_error("地图加载失败: " + err);
    }
    enable_cal_ = profile.enable_official_to_map_calibration;
    cal_transform_ = profile.transform;
    cal_rot_deg_ = profile.transform.rotation_deg;

    engine_ = std::make_unique<NavigationEngine>(std::move(profile), enable_tunnel, tree_file);
    start_tp_ = Clock::now();

    // ---- 发布（先于订阅创建，避免回调早于发布器初始化）----
    phase_pub_ = create_publisher<std_msgs::msg::UInt8>("/navigation_executor/phase", 10);
    sentry_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>("/sentry_pose", 10);
    chassis_mode_cmd_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis_mode_cmd", 10);
    fold_cmd_pub_ = create_publisher<std_msgs::msg::UInt8>("/fold_cmd", 10);

    // ---- 订阅 ----
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          if (!msg->header.frame_id.empty() && msg->header.frame_id != "map")
          {
            return;
          }
          const double x = msg->pose.pose.position.x;
          const double y = msg->pose.pose.position.y;
          if (!std::isfinite(x) || !std::isfinite(y))
          {
            has_odom_ = false;
            return;
          }
          has_odom_ = true;
          odom_map_ = Vec2{x, y};
          const Vec2 official = enable_cal_ ? cal_transform_.to_official(odom_map_) : odom_map_;
          nav_msgs::msg::Odometry pose_msg;
          pose_msg.header.stamp = msg->header.stamp;
          pose_msg.header.frame_id = "decision";
          pose_msg.pose.pose.position.x = official.x;
          pose_msg.pose.pose.position.y = official.y;
          if (enable_cal_)
          {
            const double half = (-cal_rot_deg_ * kPi / 180.0) / 2.0;
            const double c = std::cos(half);
            const double s = std::sin(half);
            const auto& q = msg->pose.pose.orientation;
            auto& q_out = pose_msg.pose.pose.orientation;
            q_out.x = c * q.x - s * q.y;
            q_out.y = c * q.y + s * q.x;
            q_out.z = c * q.z + s * q.w;
            q_out.w = c * q.w - s * q.z;
          }
          else
          {
            pose_msg.pose.pose.orientation = msg->pose.pose.orientation;
          }
          sentry_pose_pub_->publish(pose_msg);
        });
    ref_state_sub_ = create_subscription<rm2027_interfaces::msg::RefereeState>(
        "/referee/state", 10,
        [this](const rm2027_interfaces::msg::RefereeState::SharedPtr msg) {
          game_progress_ = msg->game_progress;
          referee_alive_ = msg->referee_alive;
          out_of_combat_ = msg->out_of_combat;
          has_operator_target_ = msg->has_operator_target;
          operator_target_official_ = Vec2{msg->operator_target_x, msg->operator_target_y};
        });
    chassis_mode_fb_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/chassis_mode", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data <= 3) chassis_mode_ = static_cast<ChassisMode>(msg->data);
        });
    fold_state_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/fold_state", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data <= 4) fold_state_ = static_cast<FoldState>(msg->data);
        });

    // ---- Nav2 Action 客户端 ----
    const std::string to_pose_name =
        declare_parameter<std::string>("nav_to_pose_action", "/navigate_to_pose");
    const std::string through_poses_name =
        declare_parameter<std::string>("nav_through_poses_action", "/navigate_through_poses");
    to_pose_client_ = rclcpp_action::create_client<ToPoseAction>(this, to_pose_name);
    through_poses_client_ =
        rclcpp_action::create_client<ThroughPosesAction>(this, through_poses_name);

    // ---- D -> B Action 服务端 ----
    const std::string action_name =
        declare_parameter<std::string>("navigation_target_action", "/navigation_executor/navigate");
    server_ = rclcpp_action::create_server<NavTargetAction>(
        this, action_name,
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const NavTargetAction::Goal> goal) {
          if (!engine_->is_valid_goal(goal->target_point_id, goal->route_point_ids))
          {
            RCLCPP_ERROR(get_logger(), "拒绝非法目标点 ID: %d", goal->target_point_id);
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<NavTargetGoalHandle>&) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<NavTargetGoalHandle>& goal) { accept_goal(goal); });

    const auto period = std::chrono::duration<double>(1.0 / hz);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               [this] { on_tick(); });

    RCLCPP_INFO(get_logger(), "B 导航执行器就绪: map=%s enable_tunnel=%s",
                map_type.c_str(), enable_tunnel ? "true" : "false");
  }

  void shutdown()
  {
    if (shutdown_started_) return;
    shutdown_started_ = true;
    if (timer_) timer_->cancel();

    if (rclcpp::ok())
    {
      cancel_nav2_handles();
      auto finish_goal = [&](const std::shared_ptr<NavTargetGoalHandle>& g) {
        if (g && g->is_active())
        {
          auto result = std::make_shared<NavTargetAction::Result>();
          if (g->is_canceling()) g->canceled(result);
          else g->abort(result);
        }
      };
      try
      {
        finish_goal(active_goal_);
        for (const auto& g : pending_cancel_goals_) finish_goal(g);
        if (active_goal_ || !pending_cancel_goals_.empty())
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN(get_logger(), "关闭时结束 Action goal 失败: %s", e.what());
      }
    }
    active_goal_.reset();
    active_goal_engine_id_ = 0;
    pending_cancel_goals_.clear();
  }

private:
  void accept_goal(const std::shared_ptr<NavTargetGoalHandle>& goal)
  {
    if (active_goal_ && active_goal_->is_active())
    {
      if (active_goal_->is_canceling())
      {
        active_goal_->canceled(std::make_shared<NavTargetAction::Result>());
      }
      else
      {
        pending_cancel_goals_.push_back(active_goal_);
      }
    }
    active_goal_.reset();
    active_goal_engine_id_ = 0;

    std::string reject_reason;
    if (!engine_->submit_decision_goal(goal->get_goal()->target_point_id,
                                       goal->get_goal()->route_point_ids, reject_reason))
    {
      RCLCPP_ERROR(get_logger(), "拒绝非法决策 Goal: %s", reject_reason.c_str());
      goal->abort(std::make_shared<NavTargetAction::Result>());
      return;
    }
    active_goal_ = goal;
    active_goal_engine_id_ = engine_->active_decision_goal_id();
  }

  void cancel_nav2_handles()
  {
    if (active_to_pose_handle_)
    {
      to_pose_client_->async_cancel_goal(active_to_pose_handle_);
      active_to_pose_handle_.reset();
    }
    if (active_through_handle_)
    {
      through_poses_client_->async_cancel_goal(active_through_handle_);
      active_through_handle_.reset();
    }
  }

  void on_tick()
  {
    for (auto it = pending_cancel_goals_.begin(); it != pending_cancel_goals_.end();)
    {
      const auto& g = *it;
      if (!g || !g->is_active())
      {
        it = pending_cancel_goals_.erase(it);
      }
      else if (g->is_canceling())
      {
        g->canceled(std::make_shared<NavTargetAction::Result>());
        it = pending_cancel_goals_.erase(it);
      }
      else
      {
        ++it;
      }
    }

    if (active_goal_ && active_goal_->is_canceling())
    {
      engine_->cancel_decision_goal();
      active_goal_->canceled(std::make_shared<NavTargetAction::Result>());
      active_goal_.reset();
      active_goal_engine_id_ = 0;
    }

    const auto now = Clock::now();
    const double now_sec = std::chrono::duration<double>(now - start_tp_).count();

    NavigationInput in;
    in.now_sec = now_sec;
    in.game_progress = game_progress_;
    in.referee_alive = referee_alive_;
    in.out_of_combat = out_of_combat_;
    in.has_operator_target = has_operator_target_;
    in.operator_target_official = operator_target_official_;
    in.has_odom = has_odom_;
    in.odom_map = odom_map_;
    in.chassis_mode = chassis_mode_;
    in.fold_state = fold_state_;
    in.nav2_to_pose_succeeded_goal_id = nav2_to_pose_succeeded_id_;
    nav2_to_pose_succeeded_id_.reset();
    in.nav2_through_poses_succeeded_goal_id = nav2_through_poses_succeeded_id_;
    nav2_through_poses_succeeded_id_.reset();

    const NavigationOutput out = engine_->tick(in);

    // 1. 持续发布 phase
    std_msgs::msg::UInt8 phase_msg;
    phase_msg.data = out.phase;
    phase_pub_->publish(phase_msg);

    // 2. 底盘模式与折叠命令（由电控 /chassis_mode 与 /fold_state 真实回读推进）
    if (out.chassis_mode_cmd.has_value())
    {
      std_msgs::msg::UInt8 mode_msg;
      mode_msg.data = static_cast<uint8_t>(*out.chassis_mode_cmd);
      chassis_mode_cmd_pub_->publish(mode_msg);
    }
    if (out.fold_cmd.has_value())
    {
      std_msgs::msg::UInt8 fold_msg;
      fold_msg.data = static_cast<uint8_t>(*out.fold_cmd);
      fold_cmd_pub_->publish(fold_msg);
    }

    // 4. Nav2 Action 取消与下发（只取消 B 自己持有的 goal handle；若 Nav2 尚未发现就绪则暂存待发）
    if (out.cancel_nav2_goal)
    {
      pending_to_pose_.reset();
      pending_through_poses_.reset();
      cancel_nav2_handles();
    }
    if (out.start_nav2_to_pose.has_value())
    {
      pending_to_pose_ = out.start_nav2_to_pose;
    }
    if (pending_to_pose_.has_value() && to_pose_client_->action_server_is_ready())
    {
      send_to_pose(*pending_to_pose_);
      pending_to_pose_.reset();
    }
    if (out.start_nav2_through_poses.has_value())
    {
      pending_through_poses_ = out.start_nav2_through_poses;
    }
    if (pending_through_poses_.has_value() && through_poses_client_->action_server_is_ready())
    {
      send_through_poses(*pending_through_poses_);
      pending_through_poses_.reset();
    }

    // 5. 更新 D -> B Action Feedback / Result（严格按 engine goal id 匹配，防止旧 Goal 取消误杀新 Goal）
    if (active_goal_ && active_goal_->is_active())
    {
      if (out.decision_goal_status == DecisionGoalStatus::Succeeded &&
          out.succeeded_decision_goal_id == active_goal_engine_id_)
      {
        active_goal_->succeed(std::make_shared<NavTargetAction::Result>());
        active_goal_.reset();
        active_goal_engine_id_ = 0;
      }
      else if (out.decision_goal_status == DecisionGoalStatus::Canceled &&
               out.canceled_decision_goal_id == active_goal_engine_id_)
      {
        if (active_goal_->is_canceling())
        {
          active_goal_->canceled(std::make_shared<NavTargetAction::Result>());
        }
        else
        {
          pending_cancel_goals_.push_back(active_goal_);
        }
        active_goal_.reset();
        active_goal_engine_id_ = 0;
      }
      else
      {
        auto fb = std::make_shared<NavTargetAction::Feedback>();
        fb->phase = out.phase;
        active_goal_->publish_feedback(fb);
      }
    }
  }

  geometry_msgs::msg::PoseStamped make_map_pose(Vec2 p)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = this->now();
    pose.header.frame_id = "map";
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.orientation.w = 1.0;
    return pose;
  }

  void send_to_pose(const Nav2ToPoseRequest& req)
  {
    ToPoseAction::Goal goal;
    goal.pose = make_map_pose(req.target_map);
    rclcpp_action::Client<ToPoseAction>::SendGoalOptions opts;
    opts.goal_response_callback = [this, gid = req.goal_id](const ToPoseGoalHandle::SharedPtr& h) {
      if (gid != engine_->active_nav2_goal_id())
      {
        if (h) to_pose_client_->async_cancel_goal(h);
        return;
      }
      if (h) active_to_pose_handle_ = h;
    };
    opts.result_callback = [this, gid = req.goal_id](const ToPoseGoalHandle::WrappedResult& res) {
      if (gid == engine_->active_nav2_goal_id())
      {
        active_to_pose_handle_.reset();
        if (res.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
          nav2_to_pose_succeeded_id_ = gid;
        }
      }
    };
    to_pose_client_->async_send_goal(goal, opts);
  }

  void send_through_poses(const Nav2ThroughPosesRequest& req)
  {
    ThroughPosesAction::Goal goal;
    goal.poses.push_back(make_map_pose(req.center_map));
    goal.poses.push_back(make_map_pose(req.exit_map));
    rclcpp_action::Client<ThroughPosesAction>::SendGoalOptions opts;
    opts.goal_response_callback =
        [this, gid = req.goal_id](const ThroughPosesGoalHandle::SharedPtr& h) {
          if (gid != engine_->active_nav2_goal_id())
          {
            if (h) through_poses_client_->async_cancel_goal(h);
            return;
          }
          if (h) active_through_handle_ = h;
        };
    opts.result_callback =
        [this, gid = req.goal_id](const ThroughPosesGoalHandle::WrappedResult& res) {
          if (gid == engine_->active_nav2_goal_id())
          {
            active_through_handle_.reset();
            if (res.code == rclcpp_action::ResultCode::SUCCEEDED)
            {
              nav2_through_poses_succeeded_id_ = gid;
            }
          }
        };
    through_poses_client_->async_send_goal(goal, opts);
  }

  std::unique_ptr<NavigationEngine> engine_;
  Clock::time_point start_tp_;
  bool enable_cal_ = false;
  Similarity cal_transform_;
  double cal_rot_deg_ = 0.0;
  bool shutdown_started_ = false;

  bool has_odom_ = false;
  Vec2 odom_map_;
  uint8_t game_progress_ = 0;
  bool referee_alive_ = false;
  bool out_of_combat_ = false;
  bool has_operator_target_ = false;
  Vec2 operator_target_official_;
  ChassisMode chassis_mode_ = ChassisMode::Rotor;
  FoldState fold_state_ = FoldState::Unknown;

  std::optional<uint64_t> nav2_to_pose_succeeded_id_;
  std::optional<uint64_t> nav2_through_poses_succeeded_id_;
  std::optional<Nav2ToPoseRequest> pending_to_pose_;
  std::optional<Nav2ThroughPosesRequest> pending_through_poses_;

  std::shared_ptr<NavTargetGoalHandle> active_goal_;
  uint64_t active_goal_engine_id_ = 0;
  std::vector<std::shared_ptr<NavTargetGoalHandle>> pending_cancel_goals_;
  ToPoseGoalHandle::SharedPtr active_to_pose_handle_;
  ThroughPosesGoalHandle::SharedPtr active_through_handle_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<rm2027_interfaces::msg::RefereeState>::SharedPtr ref_state_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr chassis_mode_fb_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_state_sub_;

  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr phase_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr sentry_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr chassis_mode_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_cmd_pub_;

  rclcpp_action::Client<ToPoseAction>::SharedPtr to_pose_client_;
  rclcpp_action::Client<ThroughPosesAction>::SharedPtr through_poses_client_;
  rclcpp_action::Server<NavTargetAction>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace bbt_decide

int main(int argc, char** argv)
{
  std::signal(SIGTERM, bbt_decide::handle_sigterm);
  std::signal(SIGINT, bbt_decide::handle_sigterm);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

  std::shared_ptr<bbt_decide::NavigationExecutorNode> node;
  try
  {
    node = std::make_shared<bbt_decide::NavigationExecutorNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !bbt_decide::g_shutdown_requested)
    {
      executor.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    node->shutdown();
    const auto flush_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < flush_until)
    {
      executor.spin_some(std::chrono::milliseconds(10));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    executor.remove_node(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("bbt_navigation_executor"), "启动/运行失败: %s", e.what());
    if (node) node->shutdown();
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
