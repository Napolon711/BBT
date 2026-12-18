#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

#include "bbt_decide/aim_executor.hpp"

namespace bbt_decide
{
// 长期持有的决策侧 C 接口。内容去重和 request_id 不依赖 Decision 树实例。
class AimClient
{
 public:
  using Command = AimExecutor::Command;
  using Receipt = AimExecutor::Receipt;

  explicit AimClient(rclcpp::Node& node);
  // 内容变化才生成编号；未发现 C 或未收到回执前按 100 ms 节流补发，收到回执后停止重发。
  void submit(int target_type, int target_id, bool fire, bool free_fire);
  std::optional<Command> current_command() const;
  uint64_t current_request_id() const;

 private:
  mutable std::mutex mutex_;
  std::optional<Command> command_;
  std::optional<Receipt> result_;
  bool submitted_ = false;
  std::chrono::steady_clock::time_point last_sent_{};
  rclcpp::Publisher<Command>::SharedPtr intent_pub_;
  rclcpp::Subscription<Receipt>::SharedPtr result_sub_;
};
}  // namespace bbt_decide
