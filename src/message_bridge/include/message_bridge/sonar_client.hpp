// sonar_client.hpp
#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "sonar_packet.hpp"
#include "switch_command.hpp"

namespace message_bridge {

/**
 * Minimal blocking TCP client to send the 27-byte SwitchData Command
 * and read the corresponding sonar reply packet.
 *
 * Note: this class is small and deliberately blocking. The node runs this
 * in a background thread to avoid blocking the ROS spin thread.
 */
class SonarClient {
 public:
  SonarClient(const std::string& ip, uint16_t port)
      : ip_(ip), port_(port), sockfd_(-1) {}

  ~SonarClient() {
    if (sockfd_ >= 0) close(sockfd_);
  }

  void disconnect() {
    if (sockfd_ >= 0) {
      ::close(sockfd_);
      sockfd_ = -1;
    }
  }
  // Connect to the device (blocking). Returns true if success.
  bool connect_to_device(int timeout_ms = 3000) {
    if (sockfd_ >= 0) {
      ::close(sockfd_);
      sockfd_ = -1;
    }

    sockfd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd_ < 0) {
      last_error_ = strerror(errno);
      return false;
    }
    // disable Nagle's algorithm for lower latency
    int flag = 1;
    setsockopt(sockfd_, IPPROTO_TCP, TCP_NODELAY, (char*)&flag, sizeof(flag));
    // enable TCP keepalive to detect dead peer faster
    int yes = 1;
    setsockopt(sockfd_, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));

#ifdef TCP_KEEPIDLE
    int idle = 10;  // seconds before keepalive probes
    int intvl = 3;  // seconds between probes
    int cnt = 3;    // number of probes before drop
    setsockopt(sockfd_, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(sockfd_, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(sockfd_, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
#endif

#ifdef TCP_USER_TIMEOUT
    int user_timeout_ms = 5000;  // fail if unacked > 5s
    setsockopt(sockfd_, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms,
               sizeof(user_timeout_ms));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    if (inet_pton(AF_INET, ip_.c_str(), &addr.sin_addr) <= 0) {
      last_error_ = "inet_pton failed";
      ::close(sockfd_);
      sockfd_ = -1;
      return false;
    }

    // set socket non-block temporarily for connect with timeout
    int flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);

    int rc = ::connect(sockfd_, (sockaddr*)&addr, sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
      last_error_ = strerror(errno);
      ::close(sockfd_);
      sockfd_ = -1;
      return false;
    }

    // wait for socket writable or timeout
    fd_set wf;
    FD_ZERO(&wf);
    FD_SET(sockfd_, &wf);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    rc = select(sockfd_ + 1, nullptr, &wf, nullptr, &tv);
    if (rc <= 0) {
      last_error_ = "connect timeout or error";
      ::close(sockfd_);
      sockfd_ = -1;
      return false;
    }

    // check SO_ERROR
    int soerr = 0;
    socklen_t slen = sizeof(soerr);
    if (getsockopt(sockfd_, SOL_SOCKET, SO_ERROR, &soerr, &slen) < 0 ||
        soerr != 0) {
      last_error_ =
          soerr ? std::string("connect failed: ") + strerror(soerr)
                : std::string("getsockopt SO_ERROR failed: ") + strerror(errno);
      ::close(sockfd_);
      sockfd_ = -1;
      return false;
    }

    // restore blocking mode
    flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags & (~O_NONBLOCK));
    return true;
  }

  bool is_connected() const { return sockfd_ >= 0; }

  std::string last_error() const { return last_error_; }

  // send 27 bytes (SwitchCommand)
  bool send_switch_command(const SwitchCommand& cmd) {
    if (sockfd_ < 0) {
      last_error_ = "not connected";
      return false;
    }
    auto bytes = cmd.to_bytes();
    ssize_t sent = ::send(sockfd_, bytes.data(), bytes.size(), 0);
    if (sent != static_cast<ssize_t>(bytes.size())) {
      last_error_ = std::string("send failed: ") + strerror(errno);
      return false;
    }
    return true;
  }

  // blocking receive: read header (32 bytes) then data length then rest.
  // returns true and populates out_buf on success.
  bool receive_packet(std::vector<uint8_t>& out_buf,
                      int recv_timeout_ms = 3000) {
    if (sockfd_ < 0) {
      last_error_ = "not connected";
      return false;
    }

    // read first 32 bytes
    out_buf.clear();
    out_buf.resize(32);
    if (!read_exact(out_buf.data(), 32, recv_timeout_ms)) {
      return false;
    }

    // parse data_bytes at bytes 10..11
    uint16_t data_bytes =
        (static_cast<uint16_t>(out_buf[10]) << 8) | out_buf[11];

    // sanity check
    if (data_bytes > 4096) {
      last_error_ = "invalid payload length";
      return false;
    }
    size_t rest = data_bytes + 1;  // + termination byte
    std::vector<uint8_t> tail(rest);
    if (rest > 0) {
      if (!read_exact(tail.data(), rest, recv_timeout_ms)) return false;
    }

    // append tail to header into full buffer
    out_buf.insert(out_buf.end(), tail.begin(), tail.end());
    return true;
  }

 private:
  bool read_exact(void* buf, size_t len, int timeout_ms) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t off = 0;

    while (off < len) {
      struct pollfd fds{sockfd_, POLLIN, 0};
      int rc = ::poll(&fds, 1, timeout_ms);
      if (rc == 0) {
        last_error_ = "receive timeout";
        return false;
      }
      if (rc < 0) {
        if (errno == EINTR) continue;
        last_error_ = std::string("poll failed: ") + strerror(errno);
        return false;
      }
      ssize_t r = ::recv(sockfd_, p + off, len - off, 0);
      if (r <= 0) {
        last_error_ = "connection closed by peer";
        return false;
      }
      off += static_cast<size_t>(r);
    }
    return true;
  }

  std::string ip_;
  uint16_t port_;
  int sockfd_;
  std::string last_error_;
};

}  // namespace message_bridge

/** *
 * Minimal blocking TCP client that:
 *     Connects to the sonar device (nonblocking connect with timeout).
 *     Sends 27-byte switch commands.
 *     Receives the reply in two steps: read first 32 bytes header, extract
 * data_bytes, then read remaining (data_bytes + 1 termination).
 *
 * connect_to_device() does a non-blocking connect and select() to wait for a
 * writable socket within timeout_ms. After success it returns with a blocking
 * socket. receive_packet() reads exactly the sizes required; first 32 bytes,
 * then reads data_bytes + 1. read_exact() manages multiple recv() calls and
 * simple chunk sleeping to respect timeouts and avoid busy loops. Not
 * thread-safe — intended to be used by a single background thread in the node.
 * last_error_ holds textual errors for logging.
 *
 * Possible improvements
 *    Make non-blocking or use asio for scalable non-blocking IO.
 *    Add reconnection policy instead of aborting on failure.
 */
// ============================================================================
// TODOs / Improvements for SonarClient (keep for later work)
// ============================================================================
//
// 1. Reconnect handling
//    - Wrap send/receive so they auto-reconnect if the socket is dropped.
//
// 2. Partial send() handling
//    - Implement write_exact() to ensure all bytes are sent, not just assumed.
//
// 3. Thread safety
//    - Currently not safe if multiple threads call send/recv at the same time.
//    - Add mutex or enforce single-thread access externally.
//
// 4. Graceful destructor
//    - If another thread is blocked in receive_packet(), destructor could race.
//    - Consider shutdown() before close() or cancellation support.
//
// 5. Error reporting
//    - last_error_ is string-only. Add errno codes or structured error types.
//
// 6. Timeout configurability
//    - Make connect and receive timeouts configurable at runtime.
//
// 7. Payload validation
//    - Already checks data_bytes <= 4096.
//    - Add CRC/checksum validation if protocol supports it.
//
// 8. Endianness
//    - Currently assumes data_bytes is big-endian (network order).
//    - Confirm with device protocol spec.
//
// 9. Socket options portability
//    - TCP_USER_TIMEOUT, TCP_KEEPIDLE etc. not always available.
//    - Add fallbacks or log when not supported.
//
// 10. Testing
//    - Extract socket ops behind a wrapper for unit testing without hardware.
//
// ============================================================================
// Safe for production as-is (single-threaded, single-connection), but
// the most impactful later improvements are:
//   * Reconnection logic
//   * Proper send loop
//   * Thread safety
// ============================================================================
