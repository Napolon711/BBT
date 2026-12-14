#pragma once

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

  explicit AimClient(rclcpp::Node& node);
  // 内容变化才生成编号；未发现 C 订阅者时保留新意图，后续提交再尝试发布。
  void submit(int target_type, int target_id, bool fire, bool free_fire);

 private:
  mutable std::mutex mutex_;
  std::optional<Command> command_;
  rclcpp::Publisher<Command>::SharedPtr intent_pub_;
};
}  // namespace bbt_decide
