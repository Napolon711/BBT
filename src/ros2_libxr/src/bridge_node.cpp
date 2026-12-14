// ros2_libxr 转接桥：libxr 串口话题 ↔ ROS2 话题的纯字段映射。
// 裁判字段事实源：rm2027_interfaces/msg/RefereeSummary.msg；线布局见 docs/communication-design.md。
//   下行: sentry_ref → /referee/summary ； fold_state → /fold_state
//   上行: /ref_tx   → sentry_buy_bullet_num / sentry_remote_buy_bullet_times /
//                     sentry_remote_buy_hp_times / sentry_state
//         /fold_cmd → fold_cmd；/chassis_mode_cmd → chassis_mode
//   电控模式反馈: chassis_mode → /chassis_mode
// 桥不做协议解析、不做裁判编码、不做策略、不管时间；收什么转发什么。

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "rm2027_interfaces/msg/referee_summary.hpp"
#include "rm2027_interfaces/msg/sentry_command.hpp"
#include "ros2_libxr/referee_pack.hpp"
#include "ros2_libxr/shared_topic.hpp"

namespace
{
std::uint64_t now_us()
{
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

int open_serial(const std::string & port, int baud)
{
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0)
  {
    return -1;
  }
  struct termios tio{};
  if (::tcgetattr(fd, &tio) != 0)
  {
    ::close(fd);
    return -1;
  }
  ::cfmakeraw(&tio);
  speed_t sp = B115200;
  switch (baud)
  {
    case 921600: sp = B921600; break;
    case 460800: sp = B460800; break;
    case 230400: sp = B230400; break;
    default: sp = B115200; break;
  }
  ::cfsetispeed(&tio, sp);
  ::cfsetospeed(&tio, sp);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CRTSCTS;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (::tcsetattr(fd, TCSANOW, &tio) != 0)
  {
    ::close(fd);
    return -1;
  }
  ::tcflush(fd, TCIOFLUSH);
  return fd;
}
}  // namespace

namespace ros2_libxr
{

using RefereeSummary = rm2027_interfaces::msg::RefereeSummary;
using SentryCommand = rm2027_interfaces::msg::SentryCommand;

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode() : rclcpp::Node("ros2_libxr_bridge")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);

    summary_pub_ = create_publisher<RefereeSummary>("/referee/summary", rclcpp::QoS(1));
    fold_state_pub_ = create_publisher<std_msgs::msg::UInt8>("/fold_state", rclcpp::QoS(1));
    chassis_mode_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis_mode", rclcpp::QoS(1));

    // 收到一条 /ref_tx，把 4 个字段各自打包成一帧串口话题，无缓存无重发
    ref_tx_sub_ = create_subscription<SentryCommand>(
        "/ref_tx", 10, [this](const SentryCommand::SharedPtr msg) {
          const SentryBulletNumWire bullet = msg->buy_bullet_num;
          send_topic("sentry_buy_bullet_num", &bullet, sizeof(bullet));
          const SentryBulletTimesWire bullet_times = msg->remote_buy_bullet_times;
          send_topic("sentry_remote_buy_bullet_times", &bullet_times, sizeof(bullet_times));
          const SentryHpTimesWire hp_times = msg->remote_buy_hp_times;
          send_topic("sentry_remote_buy_hp_times", &hp_times, sizeof(hp_times));
          if (msg->state >= 1 && msg->state <= 6)
          {
            const SentryStateWire state = msg->state;
            send_topic("sentry_state", &state, sizeof(state));
          }
          else if (msg->state > 6)
          {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                 "忽略越界 sentry_state=%u（有效范围 1..6）",
                                 static_cast<unsigned>(msg->state));
          }
        });

    fold_cmd_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/fold_cmd", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data > 2) return;  // 0 保持 / 1 折叠 / 2 展开
          const FoldCmdWire v = msg->data;
          send_topic("fold_cmd", &v, sizeof(v));
        });

    chassis_mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/chassis_mode_cmd", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data > 3) return;
          const std::uint8_t mode = msg->data;
          send_topic("chassis_mode", &mode, sizeof(mode));
        });

    serial_thread_ = std::thread([this]() { serial_loop(); });
  }

  ~BridgeNode() override
  {
    running_.store(false);
    if (serial_thread_.joinable())
    {
      serial_thread_.join();
    }
    close_serial();
  }

private:
  void close_serial()
  {
    std::lock_guard<std::mutex> lock(write_mtx_);
    if (fd_ >= 0)
    {
      ::close(fd_);
      fd_ = -1;
    }
  }

  // ------------------------------------------------------------------ 串口接收
  void serial_loop()
  {
    SharedTopicParser parser(8192);
    parser.set_handler([this](const SharedTopicParser::Frame & f) { on_frame(f); });

    std::vector<std::uint8_t> buffer(4096);
    std::uint64_t bad_reported = 0;
    int eof_count = 0;
    while (running_.load() && rclcpp::ok())
    {
      if (reconnect_requested_.exchange(false))
      {
        close_serial();
        parser.reset();
        eof_count = 0;
      }
      if (fd_ < 0)
      {
        const int fd = open_serial(port_, baud_);
        if (fd < 0)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                               "等待下位机串口 %s（%d）…", port_.c_str(), baud_);
          std::this_thread::sleep_for(std::chrono::milliseconds(300));
          continue;
        }
        parser.reset();
        eof_count = 0;
        {
          std::lock_guard<std::mutex> lock(write_mtx_);
          fd_ = fd;
        }
        RCLCPP_INFO(get_logger(), "下位机串口已连接：%s @ %d", port_.c_str(), baud_);
      }

      struct pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLIN;
      const int pr = ::poll(&pfd, 1, 50);
      if (pr < 0)
      {
        if (errno == EINTR)
        {
          continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if (pr == 0)
      {
        continue;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
      {
        RCLCPP_WARN(get_logger(), "下位机串口断开，重连中");
        close_serial();
        parser.reset();
        eof_count = 0;
        continue;
      }
      const ssize_t n = ::read(fd_, buffer.data(), buffer.size());
      if (n > 0)
      {
        eof_count = 0;
        parser.push(buffer.data(), static_cast<std::size_t>(n));
        if (parser.frames_bad() > bad_reported + 100)
        {
          bad_reported = parser.frames_bad();
          RCLCPP_WARN(get_logger(), "SharedTopic 坏帧累计 %lu（丢字节 %lu）",
                      static_cast<unsigned long>(parser.frames_bad()),
                      static_cast<unsigned long>(parser.bytes_dropped()));
        }
      }
      else if (n == 0)
      {
        if (++eof_count >= 5)
        {
          RCLCPP_WARN(get_logger(), "下位机串口持续 EOF，重连中");
          close_serial();
          parser.reset();
          eof_count = 0;
        }
        else
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
      }
      else
      {
        const int err = errno;
        if (err == EAGAIN || err == EWOULDBLOCK || err == EINTR)
        {
          continue;
        }
        RCLCPP_WARN(get_logger(), "下位机串口读取错误（errno=%d），重连中", err);
        close_serial();
        parser.reset();
        eof_count = 0;
        continue;
      }
    }
  }

  void on_frame(const SharedTopicParser::Frame & f)
  {
    if (!rclcpp::ok()) return;
    if (f.topic_crc32 == sentry_ref_crc_)
    {
      if (f.payload_len != sizeof(RefereePackWire)) return;
      RefereePackWire wire{};
      std::memcpy(&wire, f.payload, sizeof(wire));
      publish_summary(wire);
    }
    else if (f.topic_crc32 == chassis_mode_crc_)
    {
      if (f.payload_len != sizeof(std::uint8_t)) return;
      std_msgs::msg::UInt8 msg;
      msg.data = f.payload[0];
      if (msg.data > 3) return;
      try
      {
        chassis_mode_pub_->publish(msg);
      }
      catch (const rclcpp::exceptions::RCLError &)
      {
      }
    }
    else if (f.topic_crc32 == fold_state_crc_)
    {
      if (f.payload_len != sizeof(FoldStateWire)) return;
      FoldStateWire v{};
      std::memcpy(&v, f.payload, sizeof(v));
      if (v > 4) return;
      std_msgs::msg::UInt8 msg;
      msg.data = v;
      try
      {
        fold_state_pub_->publish(msg);
      }
      catch (const rclcpp::exceptions::RCLError &)
      {
      }
    }
    // 其余话题不在接口内，整帧丢弃
  }

  // ------------------------------------------------------------------ 字段搬运
  void publish_summary(const RefereePackWire & w)
  {
    RefereeSummary m;
    m.referee_alive = w.referee_alive != 0;
    m.game_progress = w.game_progress;
    m.stage_remain_time = w.stage_remain_time;
    m.robot_level = w.robot_level;
    m.remain_hp = w.remain_hp;
    m.max_hp = w.max_hp;
    m.exchanged_bullet_num = w.exchanged_bullet_num;
    m.exchanged_bullet_times = w.exchanged_bullet_times;
    m.exchanged_blood_times = w.exchanged_blood_times;
    m.current_state = w.current_state;
    m.own_mech_state = w.own_mech_state != 0;
    m.out_of_combat = w.out_of_combat != 0;
    m.team_allowance_left = w.team_allowance_left;
    m.posture_strengthened = w.posture_strengthened != 0;
    m.attack_pose_remain_s = w.attack_pose_remain_s;
    m.defence_pose_remain_s = w.defence_pose_remain_s;
    m.move_pose_remain_s = w.move_pose_remain_s;
    m.strengthened_attack_remain_s = w.strengthened_attack_remain_s;
    m.strengthened_defence_remain_s = w.strengthened_defence_remain_s;
    m.strengthened_move_remain_s = w.strengthened_move_remain_s;
    m.bullet_17_remain = w.bullet_17_remain;
    m.ally_base_hp = w.ally_base_hp;
    m.ally_1_hp = w.ally_1_hp;
    m.ally_3_hp = w.ally_3_hp;
    m.ally_4_hp = w.ally_4_hp;
    m.ally_7_hp = w.ally_7_hp;
    m.enemy_base_hp = w.enemy_base_hp;
    m.outpost_r_hp = w.outpost_r_hp;
    m.outpost_b_hp = w.outpost_b_hp;
    m.damage_difference = w.damage_difference;
    m.remaining_gold_coin = w.remaining_gold_coin;
    m.ally_control_degree = w.ally_control_degree;
    m.enemy_control_degree = w.enemy_control_degree;
    m.supply_zone_active = w.supply_zone_active;
    m.small_energy_state = w.small_energy_state;
    m.big_energy_state = w.big_energy_state;
    m.fortress_r_state = w.fortress_r_state;
    m.fortress_b_state = w.fortress_b_state;
    m.base_gain_r_state = w.base_gain_r_state;
    m.base_gain_b_state = w.base_gain_b_state;
    m.own_highland_gain = w.own_highland_gain != 0;
    m.central_highland_r_state = w.central_highland_r_state;
    m.central_highland_b_state = w.central_highland_b_state;
    m.outpost_gain_r_state = w.outpost_gain_r_state;
    m.outpost_gain_b_state = w.outpost_gain_b_state;
    m.outpost_r_control = w.outpost_r_control;
    m.outpost_b_control = w.outpost_b_control;
    m.base_r_control = w.base_r_control;
    m.base_b_control = w.base_b_control;
    m.heavy_x = w.heavy_x;
    m.heavy_y = w.heavy_y;
    m.standard_3_x = w.standard_3_x;
    m.standard_3_y = w.standard_3_y;
    m.standard_4_x = w.standard_4_x;
    m.standard_4_y = w.standard_4_y;
    m.map_target_x = w.map_target_x;
    m.map_target_y = w.map_target_y;
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_x[i] = w.enemy_x[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_y[i] = w.enemy_y[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_hp[i] = w.enemy_hp[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_bullet_17_remain[i] = w.enemy_bullet_17_remain[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_healing_buff[i] = w.enemy_healing_buff[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_cooling_buff[i] = w.enemy_cooling_buff[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_defence_buff[i] = w.enemy_defence_buff[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_neg_defence[i] = w.enemy_neg_defence[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_attack_buff[i] = w.enemy_attack_buff[i];
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.enemy_major_status[i] = w.enemy_major_status[i];
    }
    m.enemy_sentry_posture = w.enemy_sentry_posture;
    m.enemy_coins_remaining = w.enemy_coins_remaining;
    m.enemy_coins_cumulative = w.enemy_coins_cumulative;
    m.total_damage_ally = w.total_damage_ally;
    m.total_damage_enemy = w.total_damage_enemy;
    m.ally_1_bullet_remaining = w.ally_1_bullet_remaining;
    m.ally_3_bullet_remaining = w.ally_3_bullet_remaining;
    m.ally_4_bullet_remaining = w.ally_4_bullet_remaining;
    m.ally_base_status = w.ally_base_status;
    m.ally_base_shield = w.ally_base_shield;
    m.enemy_base_status = w.enemy_base_status;
    m.enemy_base_shield = w.enemy_base_shield;
    m.ally_fortress_mechanism_active = w.ally_fortress_mechanism_active != 0;
    m.ally_fortress_mechanism_time = w.ally_fortress_mechanism_time;
    m.enemy_fortress_mechanism_active = w.enemy_fortress_mechanism_active != 0;
    m.enemy_fortress_mechanism_time = w.enemy_fortress_mechanism_time;
    m.outpost_r_mechanism_active = w.outpost_r_mechanism_active != 0;
    m.outpost_r_mechanism_time = w.outpost_r_mechanism_time;
    m.outpost_b_mechanism_active = w.outpost_b_mechanism_active != 0;
    m.outpost_b_mechanism_time = w.outpost_b_mechanism_time;
    m.r_mechanism_active = w.r_mechanism_active != 0;
    m.r_mechanism_time = w.r_mechanism_time;
    m.b_mechanism_active = w.b_mechanism_active != 0;
    m.b_mechanism_time = w.b_mechanism_time;
    m.injury_total_damage = w.injury_total_damage;
    m.injury_killer_robot_id = w.injury_killer_robot_id;
    m.out_of_combat_countdown = w.out_of_combat_countdown;
    m.can_remote_heal = w.can_remote_heal != 0;
    m.can_remote_ammo = w.can_remote_ammo != 0;
    m.buff_robot_id = w.buff_robot_id;
    m.buff_type = w.buff_type;
    m.buff_level = w.buff_level;
    m.buff_max_time = w.buff_max_time;
    m.buff_left_time = w.buff_left_time;
    m.tech_core_max_difficulty = w.tech_core_max_difficulty;
    m.tech_core_basic_state = w.tech_core_basic_state;
    m.tech_core_putin_state = w.tech_core_putin_state;
    m.tech_core_move_state = w.tech_core_move_state;
    m.tech_core_rotate_state = w.tech_core_rotate_state;
    m.enemy_tech_core_status = w.enemy_tech_core_status;
    m.tech_core_remain_time_all = w.tech_core_remain_time_all;
    m.tech_core_remain_time_step = w.tech_core_remain_time_step;
    m.latest_event_id = w.latest_event_id;
    m.latest_event_param_1 = w.latest_event_param_1;
    m.latest_event_param_2 = w.latest_event_param_2;
    m.self_17mm_barrel_heat = w.self_17mm_barrel_heat;
    m.self_shooter_barrel_heat_limit = w.self_shooter_barrel_heat_limit;
    m.self_shooter_barrel_cooling_value = w.self_shooter_barrel_cooling_value;
    m.self_cooling_buff = w.self_cooling_buff;

    if (rclcpp::ok())
    {
      try
      {
        summary_pub_->publish(m);
      }
      catch (const rclcpp::exceptions::RCLError &)
      {
      }
    }
  }

  // ------------------------------------------------------------------ 串口发送
  void send_topic(const std::string & name, const void * payload, std::size_t len)
  {
    const auto it = tx_crc_.find(name);
    if (it == tx_crc_.end())
    {
      return;
    }
    std::uint8_t packet[512];
    const std::size_t total =
        EncodeSharedTopic(it->second, payload, len, now_us(), packet, sizeof(packet));
    if (total == 0)
    {
      return;
    }
    std::lock_guard<std::mutex> lock(write_mtx_);
    if (fd_ < 0)
    {
      return;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
    std::size_t offset = 0;
    while (offset < total)
    {
      const ssize_t w = ::write(fd_, packet + offset, total - offset);
      if (w > 0)
      {
        offset += static_cast<std::size_t>(w);
        continue;
      }
      const int err = errno;
      if (w < 0 && err == EINTR)
      {
        continue;
      }
      if ((w < 0 && (err == EAGAIN || err == EWOULDBLOCK)) || w == 0)
      {
        if (w == 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const auto now = std::chrono::steady_clock::now();
        const auto rem_us = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
        if (rem_us <= 0)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                               "串口发送 %s 超时（已写 %zu/%zu 字节）",
                               name.c_str(), offset, total);
          break;
        }
        const int poll_ms = std::max(1, static_cast<int>((rem_us + 999) / 1000));
        struct pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLOUT;
        const int pr = ::poll(&pfd, 1, poll_ms);
        if (pr < 0)
        {
          const int perr = errno;
          if (perr == EINTR)
          {
            continue;
          }
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                               "串口发送 %s poll 失败（errno=%d，已写 %zu/%zu 字节）",
                               name.c_str(), perr, offset, total);
          reconnect_requested_.store(true);
          break;
        }
        if (pr == 0)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                               "串口发送 %s 等待可写超时（已写 %zu/%zu 字节）",
                               name.c_str(), offset, total);
          break;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                               "串口发送 %s 异常断开（revents=0x%x，已写 %zu/%zu 字节）",
                               name.c_str(), static_cast<unsigned>(pfd.revents), offset, total);
          reconnect_requested_.store(true);
          break;
        }
        continue;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "串口发送 %s 失败（errno=%d，已写 %zu/%zu 字节）",
                           name.c_str(), err, offset, total);
      reconnect_requested_.store(true);
      break;
    }
  }

  // ------------------------------------------------------------------ 状态
  std::string port_;
  int baud_{115200};
  std::atomic<bool> running_{true};
  std::atomic<bool> reconnect_requested_{false};
  std::atomic<int> fd_{-1};
  std::mutex write_mtx_;
  std::thread serial_thread_;

  rclcpp::Publisher<RefereeSummary>::SharedPtr summary_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr chassis_mode_pub_;
  rclcpp::Subscription<SentryCommand>::SharedPtr ref_tx_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr chassis_mode_sub_;

  std::unordered_map<std::string, std::uint32_t> tx_crc_ = {
      {"sentry_buy_bullet_num", TopicNameCrc32("sentry_buy_bullet_num")},
      {"sentry_remote_buy_bullet_times", TopicNameCrc32("sentry_remote_buy_bullet_times")},
      {"sentry_remote_buy_hp_times", TopicNameCrc32("sentry_remote_buy_hp_times")},
      {"sentry_state", TopicNameCrc32("sentry_state")},
      {"fold_cmd", TopicNameCrc32("fold_cmd")},
      {"chassis_mode", TopicNameCrc32("chassis_mode")},
  };
  std::uint32_t sentry_ref_crc_{TopicNameCrc32("sentry_ref")};
  std::uint32_t fold_state_crc_{TopicNameCrc32("fold_state")};
  std::uint32_t chassis_mode_crc_{TopicNameCrc32("chassis_mode")};
};

}  // namespace ros2_libxr

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ros2_libxr::BridgeNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
