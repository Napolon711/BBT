#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/referee_intent.hpp>
#include <rm2027_interfaces/msg/referee_result.hpp>
#include <rm2027_interfaces/msg/referee_state.hpp>
#include <rm2027_interfaces/msg/referee_summary.hpp>
#include <rm2027_interfaces/msg/sentry_command.hpp>

namespace bbt_decide
{

// 裁判业务执行器 A。只通过话题接收意图/观测及发布命令/结果。
// 可由统一程序持有该 Node，也可使用独立入口；不依赖决策树或导航。
class RefereeExecutor : public rclcpp::Node
{
 public:
  explicit RefereeExecutor(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  using Intent = rm2027_interfaces::msg::RefereeIntent;
  using Result = rm2027_interfaces::msg::RefereeResult;
  using Summary = rm2027_interfaces::msg::RefereeSummary;
  using State = rm2027_interfaces::msg::RefereeState;
  using Command = rm2027_interfaces::msg::SentryCommand;
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  struct Request
  {
    Intent intent;
    std::uint16_t target_value = 0;
    std::optional<TimePoint> first_sent_at;
    std::optional<Result> result;
  };

  struct Slot
  {
    std::deque<std::uint64_t> queued;
    std::optional<std::uint64_t> active;
  };

  static constexpr std::size_t kAmmoSlot = 0;
  static constexpr std::size_t kHpSlot = 1;
  static constexpr std::size_t kPostureSlot = 2;
  static constexpr auto kSendPeriod = std::chrono::microseconds(33300);
  static constexpr auto kResultWindow = std::chrono::milliseconds(1100);

  static bool valid_intent(const Intent& intent);
  static bool same_intent(const Intent& first, const Intent& second);
  static std::size_t slot_index(std::uint8_t operation);
  static std::uint8_t encode_posture(std::uint8_t posture, bool strengthened);
  State project_state(const Summary& summary) const;

  bool own_blue_ = false;
  bool enable_red_blue_cal_ = true;

  void on_summary(const Summary& summary);
  void on_intent(const Intent& intent);
  void on_send_timer();
  void start_queued_requests();
  bool freeze_target(Request& request);
  bool target_reached(const Request& request) const;
  std::uint16_t observed_value(std::uint8_t operation) const;
  void check_observed_targets();
  void expire_requests(TimePoint now);
  void complete(Request& request, std::uint8_t status);
  Command compose_command() const;

  // 全部回调使用同一 mutually-exclusive callback group，允许以后由多线程程序托管。
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<Summary>::SharedPtr summary_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  rclcpp::Publisher<Result>::SharedPtr result_pub_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::TimerBase::SharedPtr send_timer_;

  std::optional<Summary> latest_summary_;
  std::unordered_map<std::uint64_t, Request> requests_;
  std::array<Slot, 3> slots_;
};

}  // namespace bbt_decide
