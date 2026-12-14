#include "bbt_decide/referee_client.hpp"

#include <atomic>
#include <chrono>

namespace bbt_decide
{
namespace
{
// 跨树/模式不重置；时间种子避免应用重启立刻重用上一进程的小编号。
std::atomic<std::uint64_t> next_request_id{static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count())};
}  // namespace

RefereeClient::RefereeClient(rclcpp::Node& node)
{
  intent_pub_ = node.create_publisher<Intent>("/referee/intent", 10);
  state_sub_ = node.create_subscription<State>("/referee/state", 1,
      [this](State::ConstSharedPtr value) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = *value;
        if (value->game_progress != 4)
        {
          entries_.clear();
          active_ = {};
        }
      });
  result_sub_ = node.create_subscription<Result>("/referee/result", 10,
      [this](Result::ConstSharedPtr value) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto found = entries_.find(value->request_id);
        if (found == entries_.end() || !found->second.submitted ||
            found->second.intent.operation != value->operation) return;
        auto& active = active_[slot(value->operation)];
        if (active == value->request_id) active.reset();
        entries_.erase(found);
      });
}

std::size_t RefereeClient::slot(std::uint8_t operation)
{
  return operation == Intent::POSTURE ? 2 : operation == Intent::REMOTE_HP ? 1 : 0;
}

void RefereeClient::enqueue(Intent intent)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ && state_->game_progress != 4) return;
  if (intent.operation < Intent::REMOTE_AMMO || intent.operation > Intent::POSTURE) return;
  auto& active = active_[slot(intent.operation)];
  if (active) return;
  intent.request_id = next_request_id.fetch_add(1);
  active = intent.request_id;
  entries_.emplace(intent.request_id, Entry{intent});
}

void RefereeClient::submit_pending()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ && state_->game_progress != 4) return;
  // DDS尚未匹配A时保留本地新意图，不把没有接收者的发布当作已提交。
  if (intent_pub_->get_subscription_count() == 0) return;
  // A 给出终态前按 100 ms 间隔幂等补发：结果到达时 entries_ 里的条目被删除，重发随之停止。
  const auto now = std::chrono::steady_clock::now();
  for (auto& item : entries_)
  {
    auto& entry = item.second;
    if (!entry.submitted || (now - entry.last_sent) >= std::chrono::milliseconds(100))
    {
      intent_pub_->publish(entry.intent);
      entry.submitted = true;
      entry.last_sent = now;
    }
  }
}

bool RefereeClient::busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& active : active_) if (active) return true;
  return false;
}

std::optional<RefereeClient::State> RefereeClient::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}
}  // namespace bbt_decide
