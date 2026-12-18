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
  result_sub_ = node.create_subscription<Receipt>("/aim_executor/result", aim_qos(),
      [this](Receipt::ConstSharedPtr receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (command_ && submitted_ && command_->request_id == receipt->request_id) result_ = *receipt;
      });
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
    result_.reset();
    submitted_ = false;
  }
  // 订阅者计数只能证明有任意订阅者匹配，不能证明 C 已收到；未收到回执前按 100 ms 节流补发，
  // 收到回执后停止重发，避免重复投递触发 C 连续补发回执。
  if (result_.has_value() || intent_pub_->get_subscription_count() == 0) return;
  const auto now = std::chrono::steady_clock::now();
  if (submitted_ && (now - last_sent_) < std::chrono::milliseconds(100)) return;
  intent_pub_->publish(*command_);
  submitted_ = true;
  last_sent_ = now;
}

std::optional<AimClient::Command> AimClient::current_command() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return command_;
}

uint64_t AimClient::current_request_id() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return command_ ? command_->request_id : 0ULL;
}
}  // namespace bbt_decide
