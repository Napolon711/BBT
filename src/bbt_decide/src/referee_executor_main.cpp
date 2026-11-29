// A RefereeExecutor: validates rule intents, emits SentryCommand and owns retry.
#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/referee_intent.hpp>
#include <rm2027_interfaces/msg/referee_result.hpp>
#include <rm2027_interfaces/msg/sentry_command.hpp>
#include <rm2027_interfaces/msg/sentry_info.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace bbt_decide
{
namespace
{

class RefereeExecutorNode final : public rclcpp::Node
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using Intent = rm2027_interfaces::msg::RefereeIntent;
  using Result = rm2027_interfaces::msg::RefereeResult;
  using Command = rm2027_interfaces::msg::SentryCommand;

  RefereeExecutorNode() : Node("bbt_referee_executor")
  {
    const auto own_team = declare_parameter<std::string>("own_team", "");
    if (own_team != "red" && own_team != "blue")
      throw std::invalid_argument("own_team must be red or blue");

    const auto data_source = declare_parameter<std::string>("data_source", "real");
    if (data_source != "sim" && data_source != "real")
      throw std::invalid_argument("data_source must be sim or real");
    const auto summary_topic = declare_parameter<std::string>(
        "summary_topic", "/referee/summary");
    const auto info_topic = declare_parameter<std::string>(
        "sentry_info_topic", "/referee/sentry_info");
    const auto intent_topic = declare_parameter<std::string>(
        "intent_topic", "/referee/intent");
    const auto result_topic = declare_parameter<std::string>(
        "result_topic", "/referee/result");
    const auto command_topic = declare_parameter<std::string>(
        "command_topic", "/referee/sentry_command");
    const auto data_source_topic = declare_parameter<std::string>(
        "data_source_topic", "/sentry/data_source");

    command_pub_ = create_publisher<Command>(command_topic, 10);
    result_pub_ = create_publisher<Result>(result_topic, 10);
    summary_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        summary_topic, 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          const auto& value = msg->data;
          if (value.size() < 9 || (value.size() > 14 && value.size() != 19) ||
              !std::all_of(value.begin(), value.end(),
                           [](double x) { return std::isfinite(x); }))
            return;
          summary_game_ = static_cast<int>(value[0]);
          summary_hp_ = static_cast<int>(value[1]);
          summary_coins_ = static_cast<int>(value[4]);
          summary_stage_s_ = value[8];
          summary_at_ = Clock::now();
        });
    info_sub_ = create_subscription<rm2027_interfaces::msg::SentryInfo>(
        info_topic, 10, [this](const rm2027_interfaces::msg::SentryInfo::SharedPtr msg) {
          info_ = *msg;
          info_at_ = Clock::now();
        });
    intent_sub_ = create_subscription<Intent>(
        intent_topic, 10, [this](const Intent::SharedPtr intent) { accept(*intent); });

    if (data_source == "real")
    {
      source_sub_ = create_subscription<std_msgs::msg::String>(
          data_source_topic, 10, [this](const std_msgs::msg::String::SharedPtr msg) {
            if (msg->data != "sim" || !source_safe_) return;
            source_safe_ = false;
            RCLCPP_ERROR(get_logger(), "real RefereeExecutor heard sim source; purchase path disabled");
            fail_all();
          });
    }

    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { service(); });
    RCLCPP_INFO(get_logger(), "RefereeExecutor ready: team=%s source=%s",
                own_team.c_str(), data_source.c_str());
  }

private:
  static bool fresh(TimePoint at)
  {
    return at.time_since_epoch().count() != 0 &&
           Clock::now() - at <= std::chrono::milliseconds(2000);
  }

  bool valid(const Intent& intent) const
  {
    if (intent.request_id == 0 || intent.operation < Intent::AMMO ||
        intent.operation > Intent::REVIVE || !fresh(summary_at_) || !fresh(info_at_) ||
        summary_game_ != 4)
      return false;
    if (intent.operation == Intent::AMMO || intent.operation == Intent::HP)
    {
      if (summary_hp_ <= 0 || !info_.out_of_combat) return false;
      if (intent.operation == Intent::AMMO && intent.amount != 100) return false;
      if (intent.operation == Intent::HP && (intent.amount != 1 || summary_stage_s_ < 0.0))
        return false;
      const int cost = intent.operation == Intent::AMMO
          ? 150
          : 50 + static_cast<int>(std::ceil(
                std::clamp(420.0 - summary_stage_s_, 0.0, 420.0) / 3.0));
      const int count = intent.operation == Intent::AMMO
          ? info_.remote_allowance_exchange_times
          : info_.remote_hp_exchange_times;
      return count < 15 && summary_coins_ >= cost &&
             (intent.operation != Intent::AMMO ||
              info_.team_allowance_exchangeable >= 100);
    }
    return summary_hp_ == 0 &&
           (info_.can_free_respawn ||
            (info_.can_buy_respawn && summary_coins_ >= info_.respawn_cost_coin));
  }

  static bool same_intent(const Intent& first, const Intent& second)
  {
    return first.operation == second.operation && first.amount == second.amount;
  }

  void publish_result(const Intent& intent, uint8_t status, uint16_t observed = 0)
  {
    Result message;
    message.request_id = intent.request_id;
    message.status = status;
    message.observed_value = observed;
    result_pub_->publish(message);
    if (intent.request_id != 0)
    {
      results_[intent.request_id] = message;
      if (request_order_.size() >= 128)
      {
        const auto oldest = request_order_.front();
        request_order_.pop_front();
        if (!active_ || active_->request_id != oldest) results_.erase(oldest);
      }
      request_order_.push_back(intent.request_id);
    }
  }

  void accept(const Intent& intent)
  {
    const auto known = intents_.find(intent.request_id);
    if (known != intents_.end())
    {
      if (!same_intent(known->second, intent))
        RCLCPP_WARN(get_logger(), "request_id reused with a different intent");
      else if (intent.request_id != 0 && results_.count(intent.request_id) != 0)
        result_pub_->publish(results_.at(intent.request_id));
      return;
    }

    if (intent.request_id != 0) intents_[intent.request_id] = intent;
    if (!source_safe_ || !valid(intent))
    {
      publish_result(intent, Result::REJECTED);
      return;
    }

    publish_result(intent, Result::ACCEPTED);
    if (active_) pending_.push_back(intent);
    else start(intent);
  }

  void start(const Intent& intent)
  {
    active_ = intent;
    started_ = Clock::now();
    sent_at_ = TimePoint{};
    command_ = Command{};
    command_.exchange_allowance_total = info_.exchanged_projectile_allowance;
    command_.remote_allowance_times =
        info_.remote_allowance_exchange_times + (intent.operation == Intent::AMMO ? 1 : 0);
    command_.remote_hp_times =
        info_.remote_hp_exchange_times + (intent.operation == Intent::HP ? 1 : 0);
    command_.confirm_respawn = intent.operation == Intent::REVIVE;
    command_.confirm_buy_respawn =
        intent.operation == Intent::REVIVE && !info_.can_free_respawn;
  }

  void complete(uint8_t status, uint16_t observed = 0)
  {
    if (!active_) return;
    publish_result(*active_, status, observed);
    active_.reset();
  }

  void fail_all()
  {
    if (active_)
    {
      if (active_->operation == Intent::REVIVE)
      {
        command_.confirm_respawn = false;
        command_.confirm_buy_respawn = false;
        command_pub_->publish(command_);
      }
      publish_result(*active_, Result::FAILED);
      active_.reset();
    }
    while (!pending_.empty())
    {
      publish_result(pending_.front(), Result::FAILED);
      pending_.pop_front();
    }
  }

  void service()
  {
    if (!active_)
    {
      if (!pending_.empty())
      {
        const auto next = pending_.front();
        pending_.pop_front();
        if (source_safe_ && valid(next)) start(next);
        else publish_result(next, Result::FAILED);
      }
      return;
    }

    const auto now = Clock::now();
    if (!source_safe_ || !fresh(summary_at_) || !fresh(info_at_) || summary_game_ != 4 ||
        ((active_->operation == Intent::AMMO || active_->operation == Intent::HP) &&
         summary_hp_ <= 0) ||
        (active_->operation == Intent::REVIVE && summary_hp_ > 0))
    {
      if (active_->operation == Intent::REVIVE)
      {
        command_.confirm_respawn = false;
        command_.confirm_buy_respawn = false;
        command_pub_->publish(command_);
      }
      complete(Result::FAILED);
      return;
    }

    const bool reached = active_->operation == Intent::AMMO
        ? info_.remote_allowance_exchange_times >= command_.remote_allowance_times
        : active_->operation == Intent::HP
            ? info_.remote_hp_exchange_times >= command_.remote_hp_times
            : summary_hp_ > 0;
    if (reached)
    {
      const uint16_t observed = active_->operation == Intent::AMMO
          ? info_.remote_allowance_exchange_times
          : active_->operation == Intent::HP
              ? info_.remote_hp_exchange_times
              : static_cast<uint16_t>(summary_hp_);
      complete(Result::COMPLETED, observed);
      return;
    }
    if (now - started_ > std::chrono::seconds(12))
    {
      complete(Result::FAILED);
      return;
    }
    if (sent_at_.time_since_epoch().count() == 0 ||
        now - sent_at_ >= std::chrono::milliseconds(200))
    {
      command_pub_->publish(command_);
      sent_at_ = now;
    }
  }

  int summary_game_ = 0;
  int summary_hp_ = 0;
  int summary_coins_ = -1;
  double summary_stage_s_ = -1.0;
  TimePoint summary_at_{};
  TimePoint info_at_{};
  TimePoint started_{};
  TimePoint sent_at_{};
  rm2027_interfaces::msg::SentryInfo info_;
  std::optional<Intent> active_;
  std::deque<Intent> pending_;
  Command command_;
  std::unordered_map<uint64_t, Intent> intents_;
  std::unordered_map<uint64_t, Result> results_;
  std::deque<uint64_t> request_order_;
  bool source_safe_ = true;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Publisher<Result>::SharedPtr result_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr summary_sub_;
  rclcpp::Subscription<rm2027_interfaces::msg::SentryInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr source_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace bbt_decide

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try
  {
    rclcpp::spin(std::make_shared<bbt_decide::RefereeExecutorNode>());
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("bbt_referee_executor"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
