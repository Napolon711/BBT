#include "bbt_decide/aim_executor.hpp"

#include <chrono>
#include <rclcpp/create_timer.hpp>

namespace bbt_decide
{
namespace
{
constexpr auto retry_period = std::chrono::milliseconds(20);
}

AimExecutor::AimExecutor(const rclcpp::NodeOptions& options) : Node("aim_executor", options)
{
  command_pub_ = create_publisher<Command>("/aim_executor/command", aim_qos());
  result_pub_ = create_publisher<Receipt>("/aim_executor/result", aim_qos());
  intent_sub_ = create_subscription<Command>("/aim_executor/intent", aim_qos(),
      [this](Command::ConstSharedPtr command) {
        std::lock_guard<std::mutex> lock(mutex_);
        // 同一请求的重复投递不能重新打开已完成的重传流程；若已上报终态则补发一次回执（对齐 A 与 27BT_UC）。
        if (command_ && command_->request_id == command->request_id)
        {
          if (received_ && reported_)
          {
            Receipt receipt;
            receipt.request_id = command_->request_id;
            result_pub_->publish(receipt);
          }
          return;
        }
        command_ = *command;
        received_ = false;
        reported_ = false;
        last_send_.reset();
      });
  receipt_sub_ = create_subscription<Receipt>("/aim_executor/receipt", aim_qos(),
      [this](Receipt::ConstSharedPtr receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (command_ && command_->request_id == receipt->request_id) received_ = true;
      });
  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(retry_period), [this] {
    std::lock_guard<std::mutex> lock(mutex_);
    send_locked();
  });
}

std::optional<AimExecutor::Command> AimExecutor::intent() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return command_;
}

void AimExecutor::send_locked()
{
  if (!command_ || received_) return;
  const auto time = now();
  // 主树的 tick 和 C 定时器共用同一发送门，避免叠加成两条重传流。
  if (last_send_ && time >= *last_send_ &&
      (time - *last_send_) < rclcpp::Duration(retry_period)) return;
  command_pub_->publish(*command_);
  last_send_ = time;
  // 首次由 BT 发送后，把下一次 timer 对齐到本次发送后的 20 ms。
  if (timer_) timer_->reset();
}

bool AimExecutor::forward_until_received(const Command& command)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!command_ || command_->request_id != command.request_id) return false;
  send_locked();
  return received_;
}

bool AimExecutor::report_receipt(const Command& command)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!command_ || command_->request_id != command.request_id || !received_) return false;
  if (!reported_)
  {
    Receipt receipt;
    receipt.request_id = command.request_id;
    result_pub_->publish(receipt);
    reported_ = true;
  }
  return true;
}
}  // namespace bbt_decide
