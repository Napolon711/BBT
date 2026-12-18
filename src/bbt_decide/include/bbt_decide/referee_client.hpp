#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/referee_intent.hpp>
#include <rm2027_interfaces/msg/referee_result.hpp>
#include <rm2027_interfaces/msg/referee_state.hpp>

namespace bbt_decide
{
// 应用长期持有的A话题客户端；不持有A的队列、固定目标或计时器。
//
// 意图按 request_id 重发，直到 A 给出该编号的终态结果：发布端的订阅者计数只能证明
// 有任意订阅者匹配（测试桩、录制器都算），不能证明 A 已收到。A 的订阅者晚于首次发布
// 建立时，volatile 话题会永久丢掉这条意图，而 A 对同 request_id 同载荷幂等，
// 重复发布不会建立第二笔交易。
class RefereeClient
{
 public:
  using Intent = rm2027_interfaces::msg::RefereeIntent;
  using Result = rm2027_interfaces::msg::RefereeResult;
  using State = rm2027_interfaces::msg::RefereeState;

  explicit RefereeClient(rclcpp::Node& node);
  void enqueue(Intent intent);
  void submit_pending();
  bool busy() const;
  std::optional<State> state() const;

 private:
  struct Entry
  {
    Intent intent;
    bool submitted = false;
    std::chrono::steady_clock::time_point last_sent{};
  };
  static std::size_t slot(std::uint8_t operation);
  mutable std::mutex mutex_;
  std::optional<State> state_;
  std::map<std::uint64_t, Entry> entries_;
  std::array<std::optional<std::uint64_t>, 3> active_{};
  rclcpp::Publisher<Intent>::SharedPtr intent_pub_;
  rclcpp::Subscription<State>::SharedPtr state_sub_;
  rclcpp::Subscription<Result>::SharedPtr result_sub_;
};
}  // namespace bbt_decide
