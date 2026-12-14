#include "bbt_decide/aim_client.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>

namespace bbt_decide
{
namespace
{
std::atomic<std::uint64_t> next_request_id{static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count())};
}  // namespace

AimClient::AimClient(rclcpp::Node& node)
{
  intent_pub_ = node.create_publisher<Command>("/aim_executor/intent", aim_qos());
}

void AimClient::submit(int target_type, int target_id, bool fire, bool free_fire)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!command_ || command_->target_type != target_type || command_->target_id != target_id ||
      command_->fire != fire || command_->free_fire != free_fire)
  {
    Command command;
    command.request_id = next_request_id.fetch_add(1);
    command.target_type = target_type;
    command.target_id = target_id;
    command.fire = fire;
    command.free_fire = free_fire;
    command_ = command;
  }
  // 每拍重发当前意图：订阅者计数只能证明有任意订阅者匹配，不能证明 C 已收到。
  // C 按 request_id 幂等，同一请求的重复投递不会重新打开它已完成的 20 ms 重传流程。
  if (intent_pub_->get_subscription_count() == 0) return;
  intent_pub_->publish(*command_);
}
}  // namespace bbt_decide
