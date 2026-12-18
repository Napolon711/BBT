// 独立本机 127.0.0.1 UDP 自瞄桥接节点（方案 A：不修改串口桥 bridge_node.cpp）
//
// 桥接 4 条本地自瞄通道（全部走 LibXR SharedTopic v1 帧格式，仅限本机回环 UDP）：
//   ROS -> UDP:
//     - /aim_executor/command (rm2027_interfaces/msg/AimCommand) -> "aim_command" (18 B)
//     - /aim_executor/cue     (rm2027_interfaces/msg/AimCue)     -> "aim_cue"     (17 B，仅 target_yaw)
//   UDP -> ROS:
//     - "aim_receipt" (8 B)   -> /aim_executor/receipt (rm2027_interfaces/msg/AimReceipt)
//     - "aim_targets" (108 B) -> /sentry/aim_targets   (std_msgs/msg/Float64MultiArray，含 gimbal_yaw)

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/aim_command.hpp>
#include <rm2027_interfaces/msg/aim_cue.hpp>
#include <rm2027_interfaces/msg/aim_receipt.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "ros2_libxr/autoaim_wire.hpp"
#include "ros2_libxr/shared_topic.hpp"

namespace
{


// 把决策语义的目标编号映射为自瞄内部的 ArmorNumber：地面车取角色号减一，前哨固定 5。
// Maps the decision-side target id to the auto-aim ArmorNumber: role - 1 for ground robots,
// 5 for the outpost. Returns -1 for unknown ids.
std::int32_t MapTargetId(std::int32_t target_type, std::int32_t target_id)
{
  if (target_type == 0) return 0;
  if (target_type == 2) return 5;
  if (target_type == 1)
  {
    const std::int32_t role = target_id % 100;
    if (role >= 1 && role <= 8) return role - 1;
    return -1;
  }
  return -1;
}

std::uint64_t now_us()
{
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

class AutoAimBridgeNode final : public rclcpp::Node
{
public:
  AutoAimBridgeNode() : Node("autoaim_bridge")
  {
    bind_host_ = declare_parameter<std::string>("bind_host", "127.0.0.1");
    const int bind_port = declare_parameter<int>("bind_port", 15101);
    peer_host_ = declare_parameter<std::string>("peer_host", "127.0.0.1");
    const int peer_port = declare_parameter<int>("peer_port", 15102);

    const std::string command_topic =
        declare_parameter<std::string>("command_topic", "/aim_executor/command");
    const std::string cue_topic =
        declare_parameter<std::string>("cue_topic", "/aim_executor/cue");
    const std::string receipt_topic =
        declare_parameter<std::string>("receipt_topic", "/aim_executor/receipt");
    const std::string targets_topic =
        declare_parameter<std::string>("targets_topic", "/sentry/aim_targets");

    if (bind_port < 1 || bind_port > 65535 || peer_port < 1 || peer_port > 65535)
    {
      throw std::invalid_argument("UDP port must be in [1, 65535]");
    }

    crc_aim_command_ = ros2_libxr::TopicNameCrc32(ros2_libxr::kTopicAimCommand);
    crc_aim_cue_ = ros2_libxr::TopicNameCrc32(ros2_libxr::kTopicAimCue);
    crc_aim_receipt_ = ros2_libxr::TopicNameCrc32(ros2_libxr::kTopicAimReceipt);
    crc_aim_targets_ = ros2_libxr::TopicNameCrc32(ros2_libxr::kTopicAimTargets);

    std::memset(&peer_addr_, 0, sizeof(peer_addr_));
    peer_addr_.sin_family = AF_INET;
    peer_addr_.sin_port = htons(static_cast<std::uint16_t>(peer_port));
    if (::inet_pton(AF_INET, peer_host_.c_str(), &peer_addr_.sin_addr) != 1)
    {
      throw std::invalid_argument("Invalid IPv4 peer_host: " + peer_host_);
    }

    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(static_cast<std::uint16_t>(bind_port));
    if (::inet_pton(AF_INET, bind_host_.c_str(), &bind_addr.sin_addr) != 1)
    {
      throw std::invalid_argument("Invalid IPv4 bind_host: " + bind_host_);
    }

    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0)
    {
      throw std::runtime_error(std::string("socket() failed: ") + std::strerror(errno));
    }

    const int reuse = 1;
    (void)::setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = ::fcntl(sock_fd_, F_GETFL, 0);
    if (flags < 0 || ::fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK) < 0)
    {
      const std::string err = std::strerror(errno);
      ::close(sock_fd_);
      sock_fd_ = -1;
      throw std::runtime_error("fcntl(O_NONBLOCK) failed: " + err);
    }

    if (::bind(sock_fd_, reinterpret_cast<const sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0)
    {
      const std::string err = std::strerror(errno);
      ::close(sock_fd_);
      sock_fd_ = -1;
      throw std::runtime_error("bind() failed: " + err);
    }

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    const auto cue_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    receipt_pub_ = create_publisher<rm2027_interfaces::msg::AimReceipt>(receipt_topic, cmd_qos);
    targets_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(targets_topic, cmd_qos);

    command_sub_ = create_subscription<rm2027_interfaces::msg::AimCommand>(
        command_topic, cmd_qos,
        [this](rm2027_interfaces::msg::AimCommand::ConstSharedPtr msg) {
          ros2_libxr::AimCommandWire wire{};
          wire.request_id = msg->request_id;
          wire.target_type = msg->target_type;
          wire.target_id = MapTargetId(msg->target_type, msg->target_id);
          if (wire.target_id < 0 && (msg->target_type == 1 || msg->target_type == 2))
          {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Unknown aim target_type=%d target_id=%d",
                                 static_cast<int>(msg->target_type),
                                 static_cast<int>(msg->target_id));
          }
          wire.fire = msg->fire ? 1U : 0U;
          wire.free_fire = msg->free_fire ? 1U : 0U;
          send_udp_topic(crc_aim_command_, &wire, sizeof(wire));
        });

    cue_sub_ = create_subscription<rm2027_interfaces::msg::AimCue>(
        cue_topic, cue_qos,
        [this](rm2027_interfaces::msg::AimCue::ConstSharedPtr msg) {
          ros2_libxr::AimCueWire wire{};
          wire.request_id = msg->request_id;
          const bool yaw_finite = std::isfinite(msg->target_yaw);
          wire.valid = (msg->valid && yaw_finite) ? 1U : 0U;
          wire.target_yaw = yaw_finite ? msg->target_yaw : 0.0;
          send_udp_topic(crc_aim_cue_, &wire, sizeof(wire));
        });

    rx_thread_ = std::thread([this]() { rx_loop(); });

    RCLCPP_INFO(get_logger(), "autoaim_bridge started: bind=%s:%d peer=%s:%d",
                bind_host_.c_str(), bind_port, peer_host_.c_str(), peer_port);
  }

  ~AutoAimBridgeNode() override
  {
    stop_.store(true);
    if (rx_thread_.joinable()) rx_thread_.join();
    std::lock_guard<std::mutex> lock(tx_mtx_);
    if (sock_fd_ >= 0)
    {
      ::close(sock_fd_);
      sock_fd_ = -1;
    }
  }

private:
  void send_udp_topic(std::uint32_t topic_crc, const void * payload, std::size_t len)
  {
    std::uint8_t buf[256];
    const std::size_t frame_len =
        ros2_libxr::EncodeSharedTopic(topic_crc, payload, len, now_us(), buf, sizeof(buf));
    if (frame_len == 0) return;

    std::lock_guard<std::mutex> lock(tx_mtx_);
    if (sock_fd_ < 0) return;
    const ssize_t sent = ::sendto(
        sock_fd_, buf, frame_len, 0,
        reinterpret_cast<const sockaddr *>(&peer_addr_), sizeof(peer_addr_));
    if (sent < 0)
    {
      const int err = errno;
      if (err != EAGAIN && err != EWOULDBLOCK)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "UDP sendto(%s:%u) failed: %s",
                             peer_host_.c_str(), ntohs(peer_addr_.sin_port), std::strerror(err));
      }
    }
  }

  void handle_frame(const ros2_libxr::SharedTopicParser::Frame & f)
  {
    if (!rclcpp::ok()) return;
    if (f.topic_crc32 == crc_aim_receipt_)
    {
      if (f.payload_len != sizeof(ros2_libxr::AimReceiptWire))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Invalid aim_receipt payload_len=%zu (expected %zu)",
                             f.payload_len, sizeof(ros2_libxr::AimReceiptWire));
        return;
      }
      ros2_libxr::AimReceiptWire wire{};
      std::memcpy(&wire, f.payload, sizeof(wire));
      rm2027_interfaces::msg::AimReceipt msg;
      msg.request_id = wire.request_id;
      try
      {
        receipt_pub_->publish(msg);
      }
      catch (const rclcpp::exceptions::RCLError &)
      {
      }
      return;
    }

    if (f.topic_crc32 == crc_aim_targets_)
    {
      if (f.payload_len != sizeof(ros2_libxr::AimTargetsWire))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Invalid aim_targets payload_len=%zu (expected %zu)",
                             f.payload_len, sizeof(ros2_libxr::AimTargetsWire));
        return;
      }
      ros2_libxr::AimTargetsWire wire{};
      std::memcpy(&wire, f.payload, sizeof(wire));
      if (wire.count > 5)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Invalid aim_targets count=%u (>5)", static_cast<unsigned>(wire.count));
        return;
      }

      std_msgs::msg::Float64MultiArray msg;
      const std::size_t n = wire.count;
      msg.data.reserve(2 + n * 5);
      msg.data.push_back(static_cast<double>(n));
      constexpr std::uint64_t kMaxExactDoubleInt = (1ULL << 53);
      for (std::size_t i = 0; i < n; ++i)
      {
        const auto & item = wire.targets[i];
        const bool ok = std::isfinite(item.distance_m) && item.distance_m >= 0.0f &&
                        std::isfinite(item.bearing_gimbal);
        const std::uint64_t stamp_clamped = std::min(item.stamp_us, kMaxExactDoubleInt);
        msg.data.push_back(static_cast<double>(item.id));
        msg.data.push_back((item.tracking != 0 && ok) ? 1.0 : 0.0);
        msg.data.push_back(ok ? static_cast<double>(item.distance_m) : 0.0);
        msg.data.push_back(ok ? static_cast<double>(item.bearing_gimbal) : 0.0);
        msg.data.push_back(static_cast<double>(stamp_clamped));
      }
      // 末尾附带当前云台绝对偏航角 gimbal_yaw（未知/非有限时统一为 NaN）
      msg.data.push_back(std::isfinite(wire.gimbal_yaw)
                             ? static_cast<double>(wire.gimbal_yaw)
                             : std::numeric_limits<double>::quiet_NaN());
      try
      {
        targets_pub_->publish(msg);
      }
      catch (const rclcpp::exceptions::RCLError &)
      {
      }
      return;
    }

    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Ignored unknown UDP SharedTopic crc=0x%08x len=%zu",
                         f.topic_crc32, f.payload_len);
  }

  void rx_loop()
  {
    ros2_libxr::SharedTopicParser parser(4096);
    parser.set_handler([this](const ros2_libxr::SharedTopicParser::Frame & f) {
      handle_frame(f);
    });

    std::uint8_t buf[2048];
    std::uint64_t last_bad_frames = 0;
    while (!stop_.load() && rclcpp::ok())
    {
      pollfd pfd{};
      pfd.fd = sock_fd_;
      pfd.events = POLLIN;
      const int rc = ::poll(&pfd, 1, 50);
      if (rc < 0)
      {
        const int err = errno;
        if (err == EINTR) continue;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "UDP poll() failed: %s", std::strerror(err));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if (rc == 0) continue;
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "UDP socket poll error revents=0x%x",
                             static_cast<unsigned>(pfd.revents));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if ((pfd.revents & POLLIN) == 0) continue;

      while (!stop_.load() && rclcpp::ok())
      {
        const ssize_t n = ::recv(sock_fd_, buf, sizeof(buf), 0);
        if (n < 0)
        {
          if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
          break;
        }
        if (n == 0) break;
        // 每个 UDP 数据报独立成帧，重置缓冲防止坏包污染下一报
        parser.reset();
        parser.push(buf, static_cast<std::size_t>(n));
        if (parser.frames_bad() > last_bad_frames)
        {
          last_bad_frames = parser.frames_bad();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "UDP SharedTopic malformed frames=%llu dropped_bytes=%llu",
                               static_cast<unsigned long long>(parser.frames_bad()),
                               static_cast<unsigned long long>(parser.bytes_dropped()));
        }
      }
    }
  }

  std::string bind_host_;
  std::string peer_host_;
  sockaddr_in peer_addr_{};
  int sock_fd_{-1};
  std::mutex tx_mtx_;
  std::atomic<bool> stop_{false};
  std::thread rx_thread_;

  std::uint32_t crc_aim_command_{0};
  std::uint32_t crc_aim_cue_{0};
  std::uint32_t crc_aim_receipt_{0};
  std::uint32_t crc_aim_targets_{0};

  rclcpp::Publisher<rm2027_interfaces::msg::AimReceipt>::SharedPtr receipt_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr targets_pub_;
  rclcpp::Subscription<rm2027_interfaces::msg::AimCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<rm2027_interfaces::msg::AimCue>::SharedPtr cue_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<AutoAimBridgeNode>();
    rclcpp::spin(node);
    node.reset();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("autoaim_bridge"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
