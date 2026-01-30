#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "rte_deserializer.hpp"
#include "rte_message.hpp"
#include "udp_socket.hpp"
#include "ugv_net_bridge/crypto_session.hpp"

namespace gis {

/**
 * @file rte_receiver.hpp
 * @brief Receives RTE fragments over UDP and reassembles full routes
 *
 * The RteReceiver binds a UDP socket, optionally filters by remote IP/port,
 * parses incoming RTE fragments, collects fragments belonging to the same
 * sequence number, and invokes a user-provided callback when the complete
 * route has been reconstructed. The reassembly deduplicates waypoints by a
 * simple lat/lon key to avoid duplicates across fragments.
 */

class RteReceiver {
 public:
  using RouteCallback =
      std::function<void(const Route&, uint32_t src_ip_nbo, uint16_t src_port)>;

  /**
   * @brief Construct a receiver
   * @param bind_ip IP to bind locally ("0.0.0.0" or empty for INADDR_ANY)
   * @param bind_port Local UDP port to listen on
   * @param accept_ip Optional remote IP filter (empty or "0.0.0.0" to disable)
   * @param accept_port Optional remote port filter (0 to disable)
   * @param cb Callback invoked with the fully reassembled Route
   */
  RteReceiver(std::string bind_ip, uint16_t bind_port, std::string accept_ip,
              uint16_t accept_port, RouteCallback cb,
              bool enable_encryption = false)
      : bind_ip_(std::move(bind_ip)),
        bind_port_(bind_port),
        accept_ip_(std::move(accept_ip)),
        accept_port_(accept_port),
        cb_(std::move(cb)),
        encryption_enabled_(enable_encryption) {}

  ~RteReceiver() { stop(); }

  /**
   * @brief Start the receiver background thread and bind socket
   * @return true on successful bind + thread start
   */
  bool start() {
    if (running_.load()) return true;
    if (!sock_.try_bind(bind_ip_, bind_port_)) return false;

    if (encryption_enabled_) {
      crypto_session_ = std::make_unique<ugv_net_bridge::CryptoSession>(
          ugv_net_bridge::CryptoSession::Role::Server);
      handshake_done_ = false;
    }

    filter_ip_enabled_ =
        !accept_ip_.empty() && accept_ip_ != "*" && accept_ip_ != "0.0.0.0";
    if (filter_ip_enabled_) {
      in_addr ip{};
      if (::inet_pton(AF_INET, accept_ip_.c_str(), &ip) != 1) return false;
      allowed_remote_ip_nbo_ = ip.s_addr;
    }

    filter_port_enabled_ = (accept_port_ != 0);
    running_.store(true);
    thread_ = std::thread(&RteReceiver::run_loop, this);
    return true;
  }

  /** @brief Stop the receiver and join the thread */
  void stop() {
    if (!running_.load()) return;
    running_.store(false);
    sock_.close();  // unblock recvfrom
    if (thread_.joinable()) thread_.join();
  }

 private:
  struct RouteFragment {
    std::map<uint8_t, std::vector<Waypoint>>
        fragments;  // fragment_index -> waypoints
    uint8_t frag_count = 0;
  };

  /**
   * @brief Main receive loop executed on background thread
   *
   * The loop receives datagrams, applies optional IP/port filters, uses the
   * RteDeserializer to parse fragments, stores fragments in an accumulation
   * map keyed by sequence number, and when all fragments are present the
   * route is reassembled and the user callback invoked.
   */
  void run_loop() {
    std::vector<uint8_t> buf(65536);
    RteDeserializer parser;

    while (running_.load()) {
      uint32_t src_ip_nbo = 0;
      uint16_t src_port = 0;

      ssize_t n = sock_.recv_with_timeout(buf.data(), buf.size(), 500,
                                          &src_ip_nbo, &src_port);

      if (n < 0) {
        std::perror("[RTE] recv_with_timeout error");
        continue;
      }
      if (n == 0) {
        // timeout
        continue;
      }

      // --- Debug: basic recv info ---
      char src_ip_str[INET_ADDRSTRLEN] = {0};
      in_addr src_addr{.s_addr = src_ip_nbo};
      if (::inet_ntop(AF_INET, &src_addr, src_ip_str, sizeof(src_ip_str)) ==
          nullptr) {
        std::strcpy(src_ip_str, "<inet_ntop_failed>");
      }

      std::cout << "[RTE] Received UDP datagram: len=" << n << " from "
                << src_ip_str << ":" << src_port
                << " (encryption_enabled=" << std::boolalpha
                << encryption_enabled_ << ", handshake_done=" << handshake_done_
                << ")" << std::endl;

      // --- Apply filters with debug ---
      if (filter_ip_enabled_ && src_ip_nbo != allowed_remote_ip_nbo_) {
        char allowed_ip_str[INET_ADDRSTRLEN] = {0};
        in_addr allowed_addr{.s_addr = allowed_remote_ip_nbo_};
        ::inet_ntop(AF_INET, &allowed_addr, allowed_ip_str,
                    sizeof(allowed_ip_str));
        std::cout << "[RTE] Dropping packet: src_ip=" << src_ip_str
                  << " does not match allowed_ip=" << allowed_ip_str << std::endl;
        continue;
      }
      if (filter_port_enabled_ && src_port != accept_port_) {
        std::cout << "[RTE] Dropping packet: src_port=" << src_port
                  << " does not match accept_port=" << accept_port_ << std::endl;
        continue;
      }

      const uint8_t* payload = buf.data();
      size_t payload_len = static_cast<size_t>(n);

      // Keep decrypted data alive for the rest of this loop iteration
      std::vector<uint8_t> decrypted;

      // --- Encryption / handshake handling ---
      if (encryption_enabled_) {
        if (!handshake_done_) {
          std::cout
              << "[RTE] Handshake phase: expecting 32-byte client hello, got "
              << payload_len << " bytes" << std::endl;

          if (payload_len == 32 && crypto_session_) {
            std::vector<uint8_t> server_pub;
            if (!crypto_session_->handle_client_hello(payload, payload_len,
                                                      server_pub)) {
              std::cerr << "[RTE] Crypto handshake failed: "
                           "handle_client_hello() returned false" << std::endl;
              continue;
            }

            try {
              sock_.send_to(server_pub, std::string(src_ip_str), src_port);
              std::cout << "[RTE] Sent server_pub (32 bytes) to " << src_ip_str
                        << ":" << src_port << std::endl;
            } catch (const std::exception& e) {
              std::cerr << "[RTE] Failed to send server_pub: " << e.what()
                        << std::endl;
              continue;
            }

            handshake_done_ = true;
            std::cout << "[RTE] Encryption handshake completed; ready to "
                         "decrypt data packets." << std::endl;
          } else {
            std::cerr << "[RTE] Unexpected packet during handshake: length="
                      << payload_len << " (expected 32 bytes)" << std::endl;
          }
          continue;
        }

        // Data phase: decrypt packet
        if (crypto_session_) {
          std::cout << "[RTE] Attempting to decrypt data packet of length "
                    << payload_len << " bytes" << std::endl;

          decrypted.clear();
          if (!crypto_session_->decrypt_frame(payload, payload_len, decrypted)) {
            std::cerr << "[RTE] decrypt_frame() failed; dropping packet" << std::endl;
            continue;
          }

          payload = decrypted.data();
          payload_len = decrypted.size();

          std::cout << "[RTE] Decryption OK; plaintext length=" << payload_len
                    << " bytes" << std::endl;
          // Optional: hex-dump first few bytes
          size_t dump_len = std::min<size_t>(payload_len, (size_t)16);
          std::cout << "[RTE] Plaintext first " << dump_len << " bytes:";
          for (size_t i = 0; i < dump_len; ++i) {
            std::cout << " " << std::hex << std::uppercase << std::setw(2)
                      << std::setfill('0') << static_cast<int>(payload[i]);
          }
          std::cout << std::dec << std::endl;
        }
      }

      // --- Parse RTE fragment from (possibly decrypted) payload ---
      Route temp_route{};
      std::string err;
      size_t parsed_count =
          parser.deserialize_fragment(payload, payload_len, temp_route, &err);

      if (parsed_count == 0) {
        if (!err.empty()) {
          std::cerr << "[RTE] deserialize_fragment() returned 0; err=" << err
                    << std::endl;
        } else {
          std::cerr << "[RTE] deserialize_fragment() returned 0 with no error "
                       "string" << std::endl;
        }

        // Optional: short hex-dump of payload to compare with tcpdump
        size_t dump_len = std::min<size_t>(payload_len, (size_t)32);
        std::cout << "[RTE] Payload (first " << dump_len << " bytes):";
        for (size_t i = 0; i < dump_len; ++i) {
          std::cout << " " << std::hex << std::uppercase << std::setw(2)
                    << std::setfill('0') << static_cast<int>(payload[i]);
        }
        std::cout << std::dec << std::endl;
        continue;
      }

      uint32_t seq = temp_route.sequence;
      uint8_t frag_idx = temp_route.fragment_index;
      uint8_t frag_count = temp_route.fragment_count;

      std::cout << "[RTE] Fragment " << static_cast<int>(frag_idx) << "/"
                << static_cast<int>(frag_count) << " has "
                << temp_route.waypoints.size() << " waypoints." << std::endl;

      std::lock_guard<std::mutex> lock(mutex_);
      auto& accum = ongoing_routes_[seq];

      // Save fragment waypoints
      accum.fragments[frag_idx] = temp_route.waypoints;
      accum.frag_count = frag_count;

      // Check if we have all fragments
      if (accum.fragments.size() == frag_count) {
        Route full_route;
        std::set<uint64_t> seen_wp_ids;

        for (uint8_t i = 0; i < frag_count; ++i) {
          auto& frag_wps = accum.fragments[i];
          for (auto& wp : frag_wps) {
            uint64_t id = waypoint_id(wp);
            if (seen_wp_ids.insert(id).second)
              full_route.waypoints.push_back(wp);
          }
        }

        std::cout << "[RTE] Route complete for seq " << seq << " with "
                  << full_route.waypoints.size() << " waypoints." << std::endl;

        if (cb_) cb_(full_route, src_ip_nbo, src_port);
        ongoing_routes_.erase(seq);
      }
    }
  }

  /**
   * @brief Generate a (simple) waypoint identifier used for deduplication
   * @param wp Waypoint to generate id for
   * @return uint64_t composed id (lat/long packed after scaling)
   * @note This uses latitude/longitude scaled by 1e6 and packed into 64 bits.
   */
  static uint64_t waypoint_id(const Waypoint& wp) {
    uint64_t lat = static_cast<uint64_t>(wp.latitude_deg * 1e6);
    uint64_t lon = static_cast<uint64_t>(wp.longitude_deg * 1e6);
    return (lat << 32) | lon;
    // return wp.serial_no;
  }

  std::string bind_ip_;
  uint16_t bind_port_;
  std::string accept_ip_;
  uint16_t accept_port_;

  bool filter_ip_enabled_{false};
  bool filter_port_enabled_{false};
  uint32_t allowed_remote_ip_nbo_{0};

  UdpSocket sock_;
  RouteCallback cb_;
  std::atomic<bool> running_{false};
  std::thread thread_;

  std::mutex mutex_;
  std::map<uint32_t, RouteFragment> ongoing_routes_;

  bool encryption_enabled_{false};
  std::unique_ptr<ugv_net_bridge::CryptoSession> crypto_session_;
  bool handshake_done_{false};
};

}  // namespace gis
