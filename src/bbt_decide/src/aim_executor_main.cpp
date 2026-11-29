// C AimExecutor: continuously authorizes autonomous aiming/fire while the
// match and selected data source are safe. B intents are acknowledged for
// compatibility but do not gate the periodic autonomous-fire stream.
#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/aim_command.hpp>
#include <rm2027_interfaces/msg/aim_receipt.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <stdexcept>

namespace bbt_decide
{
namespace
{

class AimExecutorNode final : public rclcpp::Node
{
public:
  using Command = rm2027_interfaces::msg::AimCommand;
  using Receipt = rm2027_interfaces::msg::AimReceipt;

  AimExecutorNode() : Node("bbt_aim_executor")
  {
    const auto data_source = declare_parameter<std::string>("data_source", "real");
    const auto attack_cmd_topic = declare_parameter<std::string>(
        "attack_cmd_topic", "/sentry/attack_cmd");
    const auto intent_topic = declare_parameter<std::string>(
        "intent_topic", "/aim_executor/intent");
    const auto result_topic = declare_parameter<std::string>(
        "result_topic", "/aim_executor/result");
    const auto data_source_topic = declare_parameter<std::string>(
        "data_source_topic", "/sentry/data_source");
    const auto summary_topic = declare_parameter<std::string>(
        "summary_topic", "/referee/summary");
    attack_cmd_hz_ = declare_parameter<double>("attack_cmd_hz", 20.0);
    summary_stale_ms_ = declare_parameter<double>("summary_stale_ms", 2000.0);
    require_match_ = declare_parameter<bool>("require_match", true);
    if (data_source != "sim" && data_source != "real")
      throw std::invalid_argument("data_source must be sim or real");
    if (!std::isfinite(attack_cmd_hz_) || attack_cmd_hz_ < 1.0 || attack_cmd_hz_ > 100.0)
      throw std::invalid_argument("attack_cmd_hz must be finite and in [1,100]");
    if (!std::isfinite(summary_stale_ms_) || summary_stale_ms_ < 100.0 ||
        summary_stale_ms_ > 10000.0)
      throw std::invalid_argument("summary_stale_ms must be finite and in [100,10000]");

    command_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>(attack_cmd_topic, 10);
    receipt_pub_ = create_publisher<Receipt>(result_topic, 10);
    intent_sub_ = create_subscription<Command>(intent_topic, 10,
        [this](Command::ConstSharedPtr command) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!source_safe_) return;
          if (command_ && command_->request_id == command->request_id) return;
          command_ = *command;
          receipt_sent_ = false;
        });
    summary_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        summary_topic, 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          const auto& value = msg->data;
          if (value.empty() || !std::isfinite(value[0])) return;
          std::lock_guard<std::mutex> lock(mutex_);
          match_running_ = static_cast<int>(value[0]) == 4;
          summary_at_ = std::chrono::steady_clock::now();
        });

    if (data_source == "real")
    {
      source_sub_ = create_subscription<std_msgs::msg::String>(
          data_source_topic, 10, [this](const std_msgs::msg::String::SharedPtr msg) {
            if (msg->data != "sim") return;
            std::lock_guard<std::mutex> lock(mutex_);
            source_safe_ = false;
            command_.reset();
            receipt_sent_ = false;
          });
    }

    const auto period = std::chrono::duration<double>(1.0 / attack_cmd_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this] { publish_periodic(); });
    RCLCPP_INFO(get_logger(),
        "AimExecutor continuous autonomous fire: %.1f Hz source=%s require_match=%s",
        attack_cmd_hz_, data_source.c_str(), require_match_ ? "true" : "false");
  }

private:
  static std_msgs::msg::Int32MultiArray fire_command()
  {
    std_msgs::msg::Int32MultiArray message;
    // [target_type, target_id, fire, free_fire]. Target selection and aiming
    // stay in the external auto-aim system; C only grants continuing fire.
    message.data = {0, 0, 1, 1};
    return message;
  }

  static std_msgs::msg::Int32MultiArray stop_command()
  {
    std_msgs::msg::Int32MultiArray message;
    message.data = {0, 0, 0, 0};
    return message;
  }

  void publish_periodic()
  {
    std::optional<Command> acknowledge;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = std::chrono::steady_clock::now();
      const bool summary_fresh = summary_at_ &&
          now - *summary_at_ <= std::chrono::duration<double, std::milli>(summary_stale_ms_);
      const bool fire_allowed = source_safe_ &&
          (!require_match_ || (match_running_ && summary_fresh));
      if (fire_allowed)
      {
        command_pub_->publish(fire_command());
        fire_active_ = true;
      }
      else if (fire_active_)
      {
        command_pub_->publish(stop_command());
        fire_active_ = false;
      }
      if (command_ && !receipt_sent_)
      {
        acknowledge = command_;
        receipt_sent_ = true;
      }
    }
    if (acknowledge)
    {
      Receipt receipt;
      receipt.request_id = acknowledge->request_id;
      receipt_pub_->publish(receipt);
    }
  }

  std::mutex mutex_;
  std::optional<Command> command_;
  bool receipt_sent_ = false;
  bool source_safe_ = true;
  bool match_running_ = false;
  bool fire_active_ = false;
  bool require_match_ = true;
  double attack_cmd_hz_ = 20.0;
  double summary_stale_ms_ = 2000.0;
  std::optional<std::chrono::steady_clock::time_point> summary_at_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr command_pub_;
  rclcpp::Publisher<Receipt>::SharedPtr receipt_pub_;
  rclcpp::Subscription<Command>::SharedPtr intent_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr summary_sub_;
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
    rclcpp::spin(std::make_shared<bbt_decide::AimExecutorNode>());
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("bbt_aim_executor"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
