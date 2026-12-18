#include "bbt_decide/referee_executor.hpp"

#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

namespace bbt_decide
{

RefereeExecutor::RefereeExecutor(const rclcpp::NodeOptions& options)
    : rclcpp::Node("referee_executor", options)
{
  const auto team = declare_parameter<std::string>("own_team", "");
  if (team != "red" && team != "blue")
    throw std::invalid_argument("A requires own_team:=red or own_team:=blue");
  own_blue_ = team == "blue";
  enable_red_blue_cal_ = declare_parameter<bool>("enable_red_blue_calibration", true);
  callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = callback_group_;

  state_pub_ = create_publisher<State>("/referee/state", rclcpp::QoS(1));
  result_pub_ = create_publisher<Result>("/referee/result", rclcpp::QoS(10));
  command_pub_ = create_publisher<Command>("/ref_tx", rclcpp::QoS(10));
  summary_sub_ = create_subscription<Summary>(
      "/referee/summary", rclcpp::QoS(1), [this](const Summary::ConstSharedPtr summary)
      { on_summary(*summary); }, subscription_options);
  intent_sub_ = create_subscription<Intent>(
      "/referee/intent", rclcpp::QoS(10), [this](const Intent::ConstSharedPtr intent)
      { on_intent(*intent); }, subscription_options);
  send_timer_ =
      create_wall_timer(kSendPeriod, [this]() { on_send_timer(); }, callback_group_);
}

bool RefereeExecutor::valid_intent(const Intent& intent)
{
  switch (intent.operation)
  {
    case Intent::REMOTE_AMMO:
    case Intent::REMOTE_HP:
      return true;
    case Intent::LOCAL_AMMO:
      return intent.ammo_amount > 0 && intent.ammo_amount % 10 == 0;
    case Intent::POSTURE:
      return intent.posture >= Intent::ATTACK && intent.posture <= Intent::MOVE;
    default:
      return false;
  }
}

bool RefereeExecutor::same_intent(const Intent& first, const Intent& second)
{
  if (first.operation != second.operation) return false;
  if (first.operation == Intent::LOCAL_AMMO)
    return first.ammo_amount == second.ammo_amount;
  if (first.operation == Intent::POSTURE)
    return first.posture == second.posture && first.strengthened == second.strengthened;
  return true;  // 不参与本动作的载荷字段不影响幂等身份。
}

std::size_t RefereeExecutor::slot_index(std::uint8_t operation)
{
  if (operation == Intent::REMOTE_HP) return kHpSlot;
  if (operation == Intent::POSTURE) return kPostureSlot;
  return kAmmoSlot;
}

std::uint8_t RefereeExecutor::encode_posture(std::uint8_t posture, bool strengthened)
{
  return static_cast<std::uint8_t>(posture + (strengthened ? 3 : 0));
}

void RefereeExecutor::on_intent(const Intent& intent)
{
  const auto found = requests_.find(intent.request_id);
  if (found != requests_.end())
  {
    // 编号不可改作另一条请求；不发布一个会覆盖原请求身份的冲突终态。
    if (!same_intent(found->second.intent, intent))
    {
      RCLCPP_WARN(get_logger(), "request_id reused with different referee intent");
      return;
    }
    if (found->second.result) result_pub_->publish(*found->second.result);
    return;
  }

  Request request;
  request.intent = intent;
  auto& inserted = requests_.emplace(intent.request_id, std::move(request)).first->second;
  if (!valid_intent(intent) || (latest_summary_ && latest_summary_->game_progress != 4))
  {
    complete(inserted, Result::FAILED);
    return;
  }
  slots_[slot_index(intent.operation)].queued.push_back(intent.request_id);
  start_queued_requests();
}

void RefereeExecutor::on_summary(const Summary& summary)
{
  if (summary.game_progress != 4)
  {
    latest_summary_ = summary;
    // 结束任务，不清裁判回读或请求身份；旧编号不能重新执行。
    for (auto& item : requests_)
      if (!item.second.result) complete(item.second, Result::FAILED);
    slots_ = {};
    state_pub_->publish(project_state(summary));
    return;
  }
  // 先用旧快照结束已超时请求，再保存本次观测；迟到观测不能补成窗口内成功。
  expire_requests(Clock::now());
  latest_summary_ = summary;
  state_pub_->publish(project_state(summary));
  check_observed_targets();
  // 先确认上一笔，再以最新回读为下一条队首生成目标，不能提前共用旧基准。
  start_queued_requests();
}

void RefereeExecutor::start_queued_requests()
{
  // 等待第一份观测是为了取得累计基准；不增加数据年龄或链路有效性判断。
  if (!latest_summary_ || latest_summary_->game_progress != 4) return;
  for (auto& slot : slots_)
  {
    while (!slot.active && !slot.queued.empty())
    {
      const auto request_id = slot.queued.front();
      slot.queued.pop_front();
      auto& request = requests_.at(request_id);
      if (!freeze_target(request))
      {
        complete(request, Result::FAILED);
        continue;
      }
      slot.active = request_id;
      if (request.intent.operation == Intent::POSTURE && target_reached(request))
      {
        complete(request, Result::SUCCEEDED);
        slot.active.reset();
      }
    }
  }
}

bool RefereeExecutor::freeze_target(Request& request)
{
  const auto& intent = request.intent;
  if (intent.operation == Intent::POSTURE)
  {
    request.target_value = intent.posture;
    return true;
  }

  if (intent.operation == Intent::LOCAL_AMMO)
  {
    const std::uint32_t target =
        static_cast<std::uint32_t>(observed_value(intent.operation)) + intent.ammo_amount;
    // 只检查桥接口 uint16 的可表达性；裁判原始帧编码由下位机负责。
    if (target > std::numeric_limits<std::uint16_t>::max()) return false;
    request.target_value = static_cast<std::uint16_t>(target);
    return true;
  }

  const std::uint32_t target =
      static_cast<std::uint32_t>(observed_value(intent.operation)) + 1U;
  // 按桥的具名次数字段加一，不推导电控内部编码限制或回绕规则。
  if (target > std::numeric_limits<std::uint16_t>::max()) return false;
  request.target_value = static_cast<std::uint16_t>(target);
  return true;
}

std::uint16_t RefereeExecutor::observed_value(std::uint8_t operation) const
{
  if (!latest_summary_) return 0;
  const auto& summary = *latest_summary_;
  switch (operation)
  {
    case Intent::LOCAL_AMMO:
      return summary.exchanged_bullet_num;
    case Intent::REMOTE_AMMO:
      return summary.exchanged_bullet_times;
    case Intent::REMOTE_HP:
      return summary.exchanged_blood_times;
    case Intent::POSTURE:
      return summary.current_state;
    default:
      return 0;
  }
}

bool RefereeExecutor::target_reached(const Request& request) const
{
  if (!latest_summary_) return false;
  if (request.intent.operation == Intent::POSTURE)
    return latest_summary_->current_state == request.target_value &&
           latest_summary_->posture_strengthened == request.intent.strengthened;
  return observed_value(request.intent.operation) >= request.target_value;
}

void RefereeExecutor::check_observed_targets()
{
  for (auto& slot : slots_)
  {
    if (!slot.active) continue;
    auto& request = requests_.at(*slot.active);
    // 购买须先发送；姿态只要求实际状态匹配，发送前已匹配也应幂等成功。
    const bool can_complete =
        request.first_sent_at.has_value() || request.intent.operation == Intent::POSTURE;
    if (can_complete && target_reached(request))
    {
      complete(request, Result::SUCCEEDED);
      slot.active.reset();
    }
  }
}

void RefereeExecutor::expire_requests(TimePoint now)
{
  for (auto& slot : slots_)
  {
    if (!slot.active) continue;
    auto& request = requests_.at(*slot.active);
    if (request.first_sent_at && now - *request.first_sent_at > kResultWindow)
    {
      complete(request, Result::FAILED);
      slot.active.reset();
    }
  }
}

void RefereeExecutor::complete(Request& request, std::uint8_t status)
{
  Result result;
  result.request_id = request.intent.request_id;
  result.operation = request.intent.operation;
  result.status = status;
  result.target_value = request.target_value;
  result.observed_value = observed_value(request.intent.operation);
  if (request.intent.operation == Intent::POSTURE)
  {
    result.target_strengthened = request.intent.strengthened;
    result.observed_strengthened =
        latest_summary_ && latest_summary_->posture_strengthened;
  }
  request.result = result;
  result_pub_->publish(result);
}

RefereeExecutor::Command RefereeExecutor::compose_command() const
{
  const auto& summary = *latest_summary_;
  Command command;
  command.buy_bullet_num = summary.exchanged_bullet_num;
  command.remote_buy_bullet_times = summary.exchanged_bullet_times;
  command.remote_buy_hp_times = summary.exchanged_blood_times;
  // 基线姿态保持当前姿态；current_state 不在 ATTACK..MOVE（如尚未建立=0）时发 0（不下姿态命令），
  // 对齐 27BT_UC，避免由未知/越界姿态算出虚假姿态码。
  command.state =
      (summary.current_state >= Intent::ATTACK && summary.current_state <= Intent::MOVE)
          ? encode_posture(summary.current_state, summary.posture_strengthened)
          : 0;
  for (const auto& slot : slots_)
  {
    if (!slot.active) continue;
    const auto& request = requests_.at(*slot.active);
    switch (request.intent.operation)
    {
      case Intent::LOCAL_AMMO:
        command.buy_bullet_num = request.target_value;
        break;
      case Intent::REMOTE_AMMO:
        command.remote_buy_bullet_times = request.target_value;
        break;
      case Intent::REMOTE_HP:
        command.remote_buy_hp_times = request.target_value;
        break;
      case Intent::POSTURE:
        command.state =
            encode_posture(request.intent.posture, request.intent.strengthened);
        break;
    }
  }
  return command;
}

void RefereeExecutor::on_send_timer()
{
  if (!latest_summary_ || latest_summary_->game_progress != 4) return;
  expire_requests(Clock::now());
  start_queued_requests();
  const Command command = compose_command();
  const auto sent_at = Clock::now();
  command_pub_->publish(command);
  for (auto& slot : slots_)
  {
    if (!slot.active) continue;
    auto& request = requests_.at(*slot.active);
    if (!request.first_sent_at) request.first_sent_at = sent_at;
  }
}

}  // namespace bbt_decide
