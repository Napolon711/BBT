#pragma once

#include <memory>
#include <mutex>
#include <optional>

#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/aim_command.hpp>
#include <rm2027_interfaces/msg/aim_receipt.hpp>

namespace bbt_decide
{
inline rclcpp::QoS aim_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
}

// C 持有当前命令和回执；决策树的 halt/重建不影响这里的状态及 20 ms 重传。
class AimExecutor final : public rclcpp::Node
{
 public:
  using Command = rm2027_interfaces::msg::AimCommand;
  using Receipt = rm2027_interfaces::msg::AimReceipt;

  explicit AimExecutor(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  std::optional<Command> intent() const;
  bool forward_until_received(const Command& command);
  bool report_receipt(const Command& command);

 private:
  void send_locked();
  mutable std::mutex mutex_;
  std::optional<Command> command_;
  bool received_ = false;
  bool reported_ = false;
  std::optional<rclcpp::Time> last_send_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Publisher<Receipt>::SharedPtr result_pub_;
  rclcpp::Subscription<Command>::SharedPtr intent_sub_;
  rclcpp::Subscription<Receipt>::SharedPtr receipt_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// nullptr 只用于编辑器节点模型导出，不允许推进执行树。
void register_aim_executor_nodes(BT::BehaviorTreeFactory& factory,
                                 std::shared_ptr<AimExecutor> executor);
}  // namespace bbt_decide
