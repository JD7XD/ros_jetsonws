#include <arpa/inet.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <system_error>
#include <vector>

#include "ugv_net_bridge/bridge_service.hpp"
#include "ugv_net_bridge/udp_socket.hpp"

// Sonar message (array of obstacles)
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <ifaddrs.h>
#include "message_bridge/msg/sonar_obstacles.hpp"
#include "ugv_net_bridge/crypto_session.hpp"   // <-- NEW

static int get_mtu(const std::string& ifname) {
  int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) return -1;

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);

  if (ioctl(sock, SIOCGIFMTU, &ifr) < 0) {
    close(sock);
    return -1;
  }

  close(sock);
  return ifr.ifr_mtu;  // MTU includes headers (IP+UDP)
}

namespace ugv_net_bridge {

namespace be {
// Big-endian writers
inline void put_be16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[1] = static_cast<uint8_t>(v & 0xFF);
}
inline void put_be32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[3] = static_cast<uint8_t>(v & 0xFF);
}
inline void put_be_float(uint8_t* p, float f) {
  uint32_t u;
  std::memcpy(&u, &f, sizeof(u));
  put_be32(p, u);
}
}  // namespace be

class SonarTxServicePlugin final : public BridgeService {
 public:
  SonarTxServicePlugin() = default;
  ~SonarTxServicePlugin() override { stop(); }

  void configure(rclcpp::Node* node) override {
    node_ = node;

    // Parameters
    topic_ =
        node_->declare_parameter<std::string>("son.topic", "sonar/obstacles");
    local_ip_ = node_->declare_parameter<std::string>("son.local_ip", "");
    server_ip_ =
        node_->declare_parameter<std::string>("son.server_ip", "192.168.2.12");
    server_port_ = static_cast<uint16_t>(
        node_->declare_parameter<int>("son.server_port", 4510));

    min_publish_period_ms_ =
        node_->declare_parameter<int>("son.min_publish_period_ms", 0);

    son_enable_encryption_ =
        node_->declare_parameter<bool>("son.enable_encryption", false);  // <-- NEW

    // Determine interface MTU automatically
    int mtu = 1500;  // default

    // Try to detect interface name from local_ip_
    std::string iface;
    {
      struct ifaddrs* ifaddr = nullptr;
      if (getifaddrs(&ifaddr) == 0) {
        for (struct ifaddrs* ifa = ifaddr; ifa != nullptr;
             ifa = ifa->ifa_next) {
          if (ifa->ifa_addr && ifa->ifa_addr->sa_family == AF_INET) {
            auto* sin = reinterpret_cast<struct sockaddr_in*>(ifa->ifa_addr);
            if (local_ip_ == "" ||
                std::string(inet_ntoa(sin->sin_addr)) == local_ip_) {
              iface = ifa->ifa_name;
              break;
            }
          }
        }
        freeifaddrs(ifaddr);
      }
    }

    // If we found an interface, read MTU
    if (!iface.empty()) {
      int m = get_mtu(iface);
      if (m > 0) mtu = m;
    }

    max_payload_bytes_ =
        mtu - 28;  // IPv4: 20-byte IP header + 8-byte UDP header
    if (max_payload_bytes_ < 60) max_payload_bytes_ = 60;
    // Bind/connect socket
    if (!local_ip_.empty()) {
      (void)sock_.try_bind(local_ip_, 0);
    }
    if (!sock_.try_connect_remote(server_ip_, server_port_)) {
      RCLCPP_FATAL(node_->get_logger(), "SON: connect failed to %s:%u",
                   server_ip_.c_str(), server_port_);
      throw std::runtime_error("SON connect failed");
    }
    std::tie(src_ip_nbo_, src_port_) = sock_.local_address();
    std::tie(dst_ip_nbo_, dst_port_) = sock_.remote_address();

    RCLCPP_INFO(
        node_->get_logger(),
        "SON sender local %s:%u -> remote %s:%u; topic: %s; max_payload=%d",
        ipv4_to_string(src_ip_nbo_).c_str(), src_port_,
        ipv4_to_string(dst_ip_nbo_).c_str(), dst_port_, topic_.c_str(),
        max_payload_bytes_);

    // ---- CRYPTO: prepare client role, periodic handshake ----
    if (son_enable_encryption_) {
      crypto_session_ = std::make_unique<ugv_net_bridge::CryptoSession>(
          ugv_net_bridge::CryptoSession::Role::Client);
      son_handshake_done_ = false;

      handshake_timer_ = node_->create_wall_timer(
          std::chrono::seconds(1),
          std::bind(&SonarTxServicePlugin::try_handshake_once, this));

      RCLCPP_INFO(node_->get_logger(),
                  "SON: encryption enabled, starting periodic handshake attempts...");
    }

    last_pub_time_ = node_->now();

    // Subscription
    cb_group_ =
        node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = cb_group_;
    sub_ = node_->create_subscription<message_bridge::msg::SonarObstacles>(
        topic_, rclcpp::SensorDataQoS(),
        std::bind(&SonarTxServicePlugin::on_msg, this, std::placeholders::_1),
        opts);
  }

  void start() override {
    // No separate thread; callback-based
  }

  void stop() override {
    // Socket will close on destruction; nothing else to stop
  }

  std::string get_name() const override { return "SonarTxServicePlugin"; }

 private:
  static std::string ipv4_to_string(uint32_t ipv4_nbo) {
    in_addr a{.s_addr = ipv4_nbo};
    char buf[INET_ADDRSTRLEN] = {0};
    const char* s = ::inet_ntop(AF_INET, &a, buf, sizeof(buf));
    return s ? std::string(s) : std::string();
  }

  // ---- handshake helper (similar to NAV) ----
  void try_handshake_once() {
    if (!son_enable_encryption_ || son_handshake_done_ || !crypto_session_) {
      return;
    }

    // 1) Build client_hello
    std::vector<uint8_t> client_pub;
    if (!crypto_session_->build_client_hello(client_pub)) {
      RCLCPP_ERROR(node_->get_logger(),
                   "SON: build_client_hello failed; will retry");
      return;
    }

    // 2) Send client_hello
    try {
      sock_.send(client_pub);
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(),
                  "SON: sending client_hello failed (%s); will retry",
                  e.what());
      return;
    }

    // 3) Wait briefly for 32-byte server_hello
    uint8_t buf[64];
    uint32_t src_ip = 0;
    uint16_t src_port = 0;
    ssize_t n =
        sock_.recv_with_timeout(buf, sizeof(buf), 200, &src_ip, &src_port);

    if (n == 0) {
      // timeout: server not ready yet
      RCLCPP_DEBUG(node_->get_logger(),
                   "SON: no server_hello yet (timeout); will retry");
      return;
    }
    if (n != 32) {
      RCLCPP_WARN(node_->get_logger(),
                  "SON: expected 32-byte server_hello, got %zd bytes; ignoring",
                  n);
      return;
    }

    if (!crypto_session_->on_server_hello(buf, static_cast<size_t>(n))) {
      RCLCPP_WARN(node_->get_logger(),
                  "SON: crypto on_server_hello failed; will retry");
      return;
    }

    son_handshake_done_ = true;
    RCLCPP_INFO(node_->get_logger(),
                "SON: encryption handshake completed successfully.");
  }

  // Wire constants from ICD
  static constexpr uint8_t kVersion = 0x01;
  static constexpr uint8_t kMsgType = 0x10;        // SON
  static constexpr size_t kFixedHeaderBytes = 40;  // up to flags/ports
  static constexpr size_t kMetaBytes = 20;         // 40..59 meta block size
  static constexpr size_t kObstacleBytes = 44;     // per obstacle
  static constexpr size_t kBaseBytes = kFixedHeaderBytes + kMetaBytes;  // 60

  // Serialize and send all fragments for a single ROS message
  void on_msg(const message_bridge::msg::SonarObstacles::SharedPtr msg) {
    // Throttle if configured
    if (min_publish_period_ms_ > 0) {
      auto t = node_->now();
      if ((t - last_pub_time_).nanoseconds() <
          int64_t(min_publish_period_ms_) * 1000000LL) {
        return;
      }
      last_pub_time_ = t;
    }

    // If encryption is enabled but handshake not complete → drop
    if (son_enable_encryption_) {
      if (!crypto_session_ || !crypto_session_->is_ready() ||
          !son_handshake_done_) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "SON: encryption enabled but handshake not complete; "
            "dropping sonar message");
        return;
      }
    }

    const auto& obs = msg->obstacles;
    const uint32_t total_obstacles = static_cast<uint32_t>(obs.size());

    // Compute per-fragment obstacle capacity based on max_payload_bytes_
    const int capacity =
        std::max<int>(1, (max_payload_bytes_ - static_cast<int>(kBaseBytes)) /
                             static_cast<int>(kObstacleBytes));
    const uint32_t frag_count = std::max<uint32_t>(
        1u, static_cast<uint32_t>((total_obstacles + capacity - 1) / capacity));

    // Build common timestamp values once, re-use in all fragments for this ROS
    // message
    using namespace std::chrono;
    auto now_tp = system_clock::now();
    const auto ms_since_epoch =
        duration_cast<milliseconds>(now_tp.time_since_epoch()).count();
    const uint32_t epoch_seconds = static_cast<uint32_t>(ms_since_epoch / 1000);
    const uint32_t epoch_ms_residual =
        static_cast<uint32_t>(ms_since_epoch % 1000);

    // Sequence number: one per ROS message, shared across fragments
    const uint32_t seq = seq_++;
    RCLCPP_DEBUG(node_->get_logger(),
                 "SON: total obstacles=%u, capacity=%d, fragments=%u, seq=%u",
                 total_obstacles, capacity, frag_count, seq);

    // For each fragment: slice obstacles and send
    for (uint32_t frag_idx = 0; frag_idx < frag_count; ++frag_idx) {
      const uint32_t start = frag_idx * capacity;
      const uint32_t count =
          std::min<uint32_t>(capacity, total_obstacles - start);

      const uint16_t total_len = static_cast<uint16_t>(
          kFixedHeaderBytes + (kMetaBytes + kObstacleBytes * count));
      std::vector<uint8_t> b(total_len, 0);

      // 0..2 'S','O','N'
      b[0] = 'S';
      b[1] = 'O';
      b[2] = 'N';
      // 3 version
      b[3] = kVersion;
      // 4..5 total length
      be::put_be16(&b[4], total_len);
      // 6 message type
      b[6] = kMsgType;
      // 7 flags = 0
      b[7] = 0;

      // 8..11 sequence
      be::put_be32(&b[8], seq);
      // 12..15 epoch seconds
      be::put_be32(&b[12], epoch_seconds);
      // 16..19 epoch ms residual
      be::put_be32(&b[16], epoch_ms_residual);

      // 20..23 source IPv4 nbo, 24..25 source port (host->be16), 26..29 dest
      // IPv4, 30..31 dest port
      std::memcpy(&b[20], &src_ip_nbo_, 4);
      be::put_be16(&b[24], src_port_);
      std::memcpy(&b[26], &dst_ip_nbo_, 4);
      be::put_be16(&b[30], dst_port_);

      // 32..33 reserved = 0 (already zeroed)

      // 34 fragment index
      b[34] = static_cast<uint8_t>(frag_idx);
      // 35 fragment count
      b[35] = static_cast<uint8_t>(frag_count);

      // 36..39 obstacle_count (count in THIS fragment)
      be::put_be32(&b[36], count);

      // 40..43 range_max_m (float32 BE)
      be::put_be_float(&b[40], msg->range_max_m);
      // 44..47 fov_rad (float32 BE)
      be::put_be_float(&b[44], msg->fov_rad);
      // 48..51 beam_count (uint32)
      be::put_be32(&b[48], msg->beam_count);
      // 52..55 range_bins (uint32)
      be::put_be32(&b[52], msg->range_bins);
      // 56..59 data_points_mode (uint32)
      be::put_be32(&b[56], msg->data_points_mode);

      // Obstacles start at offset 60
      size_t p = 60;
      for (uint32_t i = 0; i < count; ++i) {
        const auto& o = obs[start + i];
        be::put_be32(&b[p + 0], o.id);
        be::put_be_float(&b[p + 4], o.velocity_mps);
        be::put_be_float(&b[p + 8], o.heading_rad);
        be::put_be_float(&b[p + 12], o.range_m);
        be::put_be_float(&b[p + 16], o.bearing_rad);
        be::put_be_float(&b[p + 20], o.x_m);
        be::put_be_float(&b[p + 24], o.y_m);
        be::put_be_float(&b[p + 28], o.range_extent_m);
        be::put_be_float(&b[p + 32], o.bearing_extent_rad);
        be::put_be_float(&b[p + 36], o.peak_intensity);
        be::put_be_float(&b[p + 40], o.confidence);
        p += kObstacleBytes;
      }

      try {
        if (son_enable_encryption_) {
          std::vector<uint8_t> encrypted_packet;
          if (!crypto_session_->encrypt_frame(b.data(), b.size(),
                                              encrypted_packet)) {
            RCLCPP_WARN(node_->get_logger(),
                        "SON: encrypt_frame failed; dropping fragment seq=%u frag=%u",
                        seq, frag_idx);
            continue;
          }
          sock_.send(encrypted_packet);
          RCLCPP_DEBUG(node_->get_logger(),
                       "SON (encrypted) sent: seq=%u frag=%u/%u count=%u bytes=%zu",
                       seq, frag_idx, frag_count, count,
                       encrypted_packet.size());
        } else {
          sock_.send(b);
          RCLCPP_DEBUG(node_->get_logger(),
                       "SON sent: seq=%u frag=%u/%u count=%u bytes=%u",
                       seq, frag_idx, frag_count, count, total_len);
        }
      } catch (const std::system_error& e) {
        if (e.code().value() == ECONNREFUSED) {
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 2000,
              "SON: remote not listening (ECONNREFUSED), retry...");
        } else {
          RCLCPP_WARN(node_->get_logger(), "SON send failed: %s", e.what());
        }
      } catch (const std::exception& e) {
        RCLCPP_WARN(node_->get_logger(), "SON send failed: %s", e.what());
      }
    }
  }

  // Params
  std::string topic_;
  std::string local_ip_;
  std::string server_ip_;
  uint16_t server_port_{4510};
  int max_payload_bytes_{9000};
  int min_publish_period_ms_{0};

  // Node and state
  rclcpp::Node* node_{nullptr};
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<message_bridge::msg::SonarObstacles>::SharedPtr sub_;

  gis::UdpSocket sock_;
  uint32_t src_ip_nbo_{0}, dst_ip_nbo_{0};
  uint16_t src_port_{0}, dst_port_{0};

  uint32_t seq_{1};
  rclcpp::Time last_pub_time_;
  // ---- Crypto state ----
  std::unique_ptr<ugv_net_bridge::CryptoSession> crypto_session_;
  bool son_enable_encryption_{false};
  bool son_handshake_done_{false};
  rclcpp::TimerBase::SharedPtr handshake_timer_;
};

}  // namespace ugv_net_bridge

PLUGINLIB_EXPORT_CLASS(ugv_net_bridge::SonarTxServicePlugin,
                       ugv_net_bridge::BridgeService)
