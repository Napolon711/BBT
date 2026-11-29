#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rm2027_interfaces/action/navigation_target.hpp>
#include <rm2027_interfaces/msg/navigation_status.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <csignal>
#include <memory>
#include <string>
#include <utility>

#include "bbt_decide/bt.hpp"
#include "bbt_decide/geometry.hpp"
#include "bbt_decide/ros_ports.hpp"

namespace bbt_decide
{
namespace
{

volatile std::sig_atomic_t shutdown_requested = 0;

void request_shutdown(int)
{
  shutdown_requested = 1;
}

class NavigationExecutorNode final : public rclcpp::Node
{
public:
  using Action = rm2027_interfaces::action::NavigationTarget;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  NavigationExecutorNode() : Node("bbt_navigation_executor")
  {
    const auto hz = declare_parameter<double>("tick_hz", 20.0);
    const auto config_file = declare_parameter<std::string>("config_file", "");
    const auto own_team = declare_parameter<std::string>("own_team", "");
    const auto data_source = declare_parameter<std::string>("data_source", "real");
    const auto protocol = declare_parameter<std::string>("referee_protocol", "2027");
    data_source_ = data_source;
    const auto action_name = declare_parameter<std::string>(
        "navigation_target_action", "/navigation_executor/navigate");
    if (hz < 1.0 || hz > 200.0 || config_file.empty() ||
        (own_team != "red" && own_team != "blue") ||
        (data_source != "sim" && data_source != "real") ||
        (protocol != "2027" && protocol != "legacy"))
      throw std::invalid_argument("invalid navigation executor parameters");

    Config loaded;
    std::string error;
    std::vector<std::string> warnings;
    if (!load_config(config_file, loaded, error, warnings))
      throw std::runtime_error("配置加载失败: " + error);
    configure_own_team(loaded, own_team);
    for (const auto& warning : warnings) RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    config_ = std::make_shared<const Config>(std::move(loaded));

    const auto& topics = data_source == "sim" ? config_->topics_sim : config_->topics_real;
    RosPortsConfig io;
    io.own_faction = own_team == "red" ? 1 : 2;
    io.referee_2027 = protocol == "2027";
    io.fold_stale_ms = config_->fold_stale_ms;
    io.nav_goal_topic = topics.nav_goal;
    io.nav_through_poses_action = declare_parameter<std::string>(
        "nav_through_poses_action", "/navigate_through_poses");
    io.nav_status_topic = topics.nav_status;
    io.nav_cancel_topic = topics.nav_cancel;
    io.odom_topic = topics.odom;
    io.cmd_vel_topic = topics.cmd_vel;
    io.chassis_mode_topic = topics.chassis_mode;
    io.spin_topic = topics.spin;
    io.fold_cmd_topic = topics.fold_cmd;
    io.fold_state_topic = topics.fold_state;
    io.referee_topic = topics.referee;
    io.op_cmd_topic = topics.op_cmd;
    io.op_cmd_xy_topic = topics.op_cmd_xy;
    io.data_source_topic = topics.data_source;
    io.mode_independent = config_->mode_independent;
    io.navigation_target_client = false;
    ports_ = std::make_shared<RosPorts>(this, io);
    if (data_source == "real") ports_->enable_data_source_guard();

    PlanState plan;
    plan.current_region = config_->start_region;
    blackboard_ = make_blackboard(config_, ports_, std::move(plan));
    register_nodes(factory_);
    const auto share = ament_index_cpp::get_package_share_directory("bbt_decide");
    factory_.registerBehaviorTreeFromFile(share + "/trees/navigation_executor.xml");
    tree_ = factory_.createTree("NavigationExecutor", blackboard_);

    status_pub_ = create_publisher<rm2027_interfaces::msg::NavigationStatus>(
        "/navigation_executor/status", 10);
    server_ = rclcpp_action::create_server<Action>(
        this, action_name,
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Action::Goal> goal) {
          if (!find_point(*config_, goal->target_point_id))
          {
            RCLCPP_ERROR(get_logger(), "拒绝不存在的决策点 %d", goal->target_point_id);
            return rclcpp_action::GoalResponse::REJECT;
          }
          for (const int id : goal->route_point_ids)
            if (!find_point(*config_, id)) return rclcpp_action::GoalResponse::REJECT;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandle>&) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<GoalHandle>& goal) { accept_goal(goal); });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "B NavigationExecutor 就绪: %zu 点 / %zu 洞",
                config_->points.size(), config_->tunnels.size());
  }

  void shutdown()
  {
    if (shutdown_started_) return;
    shutdown_started_ = true;
    if (timer_) timer_->cancel();

    if (rclcpp::ok())
    {
      tree_.haltTree();
      ports_->nav_cancel();
      ports_->base_stop();
      ports_->base_spin(0.0);
      ports_->set_navigation_target(Decision{});

      if (active_goal_ && active_goal_->is_active())
      {
        try
        {
          auto result = std::make_shared<Action::Result>();
          if (active_goal_->is_canceling()) active_goal_->canceled(result);
          else active_goal_->abort(result);
        }
        catch (const std::exception& error)
        {
          RCLCPP_WARN(get_logger(), "关闭时结束 Action goal 失败: %s", error.what());
        }
      }
    }
    // Do not publish an Action result if another shutdown path already invalidated ROS.
    active_goal_.reset();
  }

private:
  void accept_goal(const std::shared_ptr<GoalHandle>& goal)
  {
    if (active_goal_ && active_goal_->is_active())
      active_goal_->abort(std::make_shared<Action::Result>());
    active_goal_ = goal;
    const auto* point = find_point(*config_, goal->get_goal()->target_point_id);
    Decision target;
    target.target = *point;
    target.target_point = point->id;
    target.target_valid = true;
    target.generation = ++generation_;
    ports_->set_navigation_target(target);
    plan_routes_ = goal->get_goal()->route_point_ids;
    if (!plan_routes_.empty())
      RCLCPP_WARN(get_logger(), "route_point_ids 暂不用于 BBT 区域路由；目标点 ID 仍有效");
  }

  void tick()
  {
    if (shutdown_requested != 0)
    {
      shutdown_requested = 0;
      shutdown();
      rclcpp::shutdown();
      return;
    }
    if (data_source_ == "real" && config_->require_map_alignment &&
        !config_->active_field_to_map.enabled)
      return;
    try
    {
      tree_.tickOnce();
    }
    catch (const std::exception& error)
    {
      timer_->cancel();
      tree_.haltTree();
      ports_->nav_cancel();
      ports_->base_stop();
      ports_->base_spin(0.0);
      RCLCPP_ERROR(get_logger(), "navigation tree stopped: %s", error.what());
      return;
    }

    const auto sensed = blackboard_->get<Sense>("sense");
    const auto plan = blackboard_->get<PlanState>("plan");
    const auto execution = blackboard_->get<ExecState>("execution");
    const auto target = blackboard_->get<Decision>("target");
    if (active_goal_ && active_goal_->is_canceling())
    {
      ports_->set_navigation_target(Decision{});
      active_goal_->canceled(std::make_shared<Action::Result>());
      active_goal_.reset();
    }
    else if (active_goal_ && target.target_valid && !target.operator_target &&
        execution.navigation.purpose == NavigationPurpose::ordinary &&
        execution.navigation.target_point == target.target_point &&
        sensed.nav_state == kGoalSuccess)
    {
      active_goal_->succeed(std::make_shared<Action::Result>());
      active_goal_.reset();
    }
    publish_status(sensed, plan, execution, target);
  }

  void publish_status(const Sense& sensed, const PlanState& plan,
                      const ExecState& execution, const Decision& target)
  {
    rm2027_interfaces::msg::NavigationStatus msg;
    msg.header.stamp = now();
    msg.sequence = ++status_sequence_;
    msg.phase = execution.tunnel.active() ? 2 :
        (plan.op_active ? 3 : (execution.navigation.active() ? 1 : 0));
    msg.nav_state = static_cast<uint8_t>(sensed.nav_state);
    msg.target_point_id = target.target_point;
    msg.generation = target.generation;
    msg.current_region = plan.current_region;
    msg.tunnel_id = execution.tunnel.active() ? execution.tunnel.tunnel : -1;
    msg.operator_target = target.operator_target;
    msg.crossing_started = execution.tunnel.crossing_started;
    msg.center_reached = execution.tunnel.center_reached;
    msg.exit_reached = execution.tunnel.exit_reached;
    ports_->set_navigation_feedback(NavigationFeedback{
        true, static_cast<GoalState>(msg.nav_state), msg.target_point_id, msg.generation,
        msg.current_region, msg.tunnel_id, msg.phase, msg.operator_target,
        msg.crossing_started, msg.center_reached, msg.exit_reached});
    status_pub_->publish(msg);
  }

  std::shared_ptr<const Config> config_;
  std::shared_ptr<RosPorts> ports_;
  BT::Blackboard::Ptr blackboard_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::shared_ptr<GoalHandle> active_goal_;
  rclcpp::Publisher<rm2027_interfaces::msg::NavigationStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<int> plan_routes_;
  uint64_t generation_ = 0;
  uint64_t status_sequence_ = 0;
  std::string data_source_;
  bool shutdown_started_ = false;
};

}  // namespace
}  // namespace bbt_decide

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, bbt_decide::request_shutdown);
  std::signal(SIGTERM, bbt_decide::request_shutdown);
  int ret = 0;
  std::shared_ptr<bbt_decide::NavigationExecutorNode> node;
  try
  {
    node = std::make_shared<bbt_decide::NavigationExecutorNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("bbt_navigation_executor"), "%s", error.what());
    ret = 1;
  }
  if (node) node->shutdown();
  if (rclcpp::ok()) rclcpp::shutdown();
  return ret;
}
