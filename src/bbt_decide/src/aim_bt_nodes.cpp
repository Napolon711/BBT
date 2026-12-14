#include "bbt_decide/aim_executor.hpp"

#include <stdexcept>

namespace bbt_decide
{
namespace
{
class ReadAimIntent : public BT::StatefulActionNode
{
 public:
  ReadAimIntent(const std::string& name, const BT::NodeConfig& config,
                std::shared_ptr<AimExecutor> executor)
      : BT::StatefulActionNode(name, config), executor_(std::move(executor)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<AimExecutor::Command>("command", "最新C意图")};
  }
 private:
  BT::NodeStatus onStart() override { return step(); }
  BT::NodeStatus onRunning() override { return step(); }
  void onHalted() override {}
  BT::NodeStatus step()
  {
    if (!executor_) throw std::logic_error("C executor missing");
    const auto command = executor_->intent();
    if (!command) return BT::NodeStatus::RUNNING;
    setOutput("command", *command);
    return BT::NodeStatus::SUCCESS;
  }
  std::shared_ptr<AimExecutor> executor_;
};

class ForwardAimCommandUntilReceived : public BT::StatefulActionNode
{
 public:
  ForwardAimCommandUntilReceived(const std::string& name, const BT::NodeConfig& config,
                                 std::shared_ptr<AimExecutor> executor)
      : BT::StatefulActionNode(name, config), executor_(std::move(executor)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<AimExecutor::Command>("command", "当前C命令")};
  }
 private:
  BT::NodeStatus onStart() override { return step(); }
  BT::NodeStatus onRunning() override { return step(); }
  void onHalted() override {}  // 重传状态属于 C，不随 BT halt 清空。
  BT::NodeStatus step()
  {
    if (!executor_) throw std::logic_error("C executor missing");
    const auto command = getInput<AimExecutor::Command>("command");
    if (!command) throw BT::RuntimeError(command.error());
    return executor_->forward_until_received(command.value()) ?
        BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  std::shared_ptr<AimExecutor> executor_;
};

class ReportAimReceipt : public BT::StatefulActionNode
{
 public:
  ReportAimReceipt(const std::string& name, const BT::NodeConfig& config,
                   std::shared_ptr<AimExecutor> executor)
      : BT::StatefulActionNode(name, config), executor_(std::move(executor)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<AimExecutor::Command>("command", "已收到回执的C命令")};
  }
 private:
  BT::NodeStatus onStart() override { return step(); }
  BT::NodeStatus onRunning() override { return step(); }
  void onHalted() override {}
  BT::NodeStatus step()
  {
    if (!executor_) throw std::logic_error("C executor missing");
    const auto command = getInput<AimExecutor::Command>("command");
    if (!command) throw BT::RuntimeError(command.error());
    return executor_->report_receipt(command.value()) ?
        BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  std::shared_ptr<AimExecutor> executor_;
};
}  // namespace

void register_aim_executor_nodes(BT::BehaviorTreeFactory& factory,
                                 std::shared_ptr<AimExecutor> executor)
{
  factory.registerNodeType<ReadAimIntent>("ReadAimIntent", executor);
  factory.registerNodeType<ForwardAimCommandUntilReceived>("ForwardAimCommandUntilReceived", executor);
  factory.registerNodeType<ReportAimReceipt>("ReportAimReceipt", executor);
}
}  // namespace bbt_decide
