/**
 * @file udp_socket.hpp
 * @brief Small RAII wrapper around a blocking/non-blocking UDP socket
 * @details Provides a minimal, portable UDP socket abstraction used by the
 * package for sending and receiving RTE/NAV packets. The class handles
 * creation, binding, optional "connect" to remote, sending, receiving with
 * optional timeout, and proper cleanup. It intentionally exposes a small
 * API surface so it can be embedded into both synchronous loops and
 * background threads.
 */

#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>
#define MAX_UDP_PAYLOAD_SIZE 65507
namespace gis {

/**
 * @class UdpSocket
 * @brief Lightweight UDP socket helper
 *
 * Usage summary:
 * - call try_bind(local_ip, local_port) to bind a local endpoint
 * - optionally call try_connect_remote(remote_ip, remote_port) to "connect"
 *   the socket so send() can be used
 * - use recv_with_timeout() / recv_from() to receive datagrams
 * - send() will attempt to send the provided datagram (throws on serious
 *   errors)
 *
 * Thread-safety: the class is not internally synchronized. Users must ensure
 * external synchronization if the same instance is used across threads.
 */
class UdpSocket {
 public:
  UdpSocket() = default;
  ~UdpSocket() { close(); }

  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;

  UdpSocket(UdpSocket&& other) noexcept { *this = std::move(other); }
  UdpSocket& operator=(UdpSocket&& other) noexcept {
    if (this != &other) {
      close();
      fd_ = other.fd_;
      remote_ = other.remote_;
      has_remote_ = other.has_remote_;
      other.fd_ = -1;
      other.has_remote_ = false;
    }
    return *this;
  }

  /**
   * @brief Bind the socket to a local IPv4 address/port
   * @param ip IPv4 address string (use empty or "0.0.0.0" to bind INADDR_ANY)
   * @param port Local UDP port
   * @return true on success, false on failure (error printed to stderr)
   */
  bool try_bind(const std::string& ip, uint16_t port) {
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      perror("socket()");
      return false;
    }
    set_cloexec();

    int one = 1;
    (void)::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);

    if (ip.empty() || ip == "*" || ip == "0.0.0.0") {
      addr.sin_addr.s_addr = INADDR_ANY;
    } else if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
      std::cerr << "[Error] Invalid local IP: " << ip << std::endl;
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      perror("bind()");
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    if (nonblocking) set_nonblocking(true);
    return true;
  }

  /**
   * @brief Connect the socket to a remote IPv4/port so send() can be used
   * @param ip Remote IPv4 address
   * @param port Remote UDP port
   * @return true on success
   */
  bool try_connect_remote(const std::string& ip, uint16_t port) {
    if (port == 0) {
      std::cerr << "[Error] Remote port cannot be 0" << std::endl;
      return false;
    }

    if (fd_ < 0) {
      fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
      if (fd_ < 0) {
        perror("socket()");
        return false;
      }
      set_cloexec();
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
      std::cerr << "[Error] Invalid remote IP: " << ip << std::endl;
      return false;
    }

    if (::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      perror("connect()");
      return false;
    }

    remote_ = addr;
    has_remote_ = true;
    return true;
  }

  /** @brief Return true if the socket is open and a remote is set */
  bool is_ready() const { return fd_ >= 0 && has_remote_; }

  /**
   * @brief Send a complete UDP datagram to the connected remote
   * @param buf Byte vector containing the datagram payload
   * @throws std::runtime_error or std::system_error on unrecoverable errors
   */
  void send(const std::vector<uint8_t>& buf) const {
    if (!is_ready()) {
      throw std::runtime_error(
          "Failed to send: socket not bound or remote not connected");
    }
    if (buf.size() > MAX_UDP_PAYLOAD_SIZE) {
      throw std::length_error("UDP payload too large (> 65507 bytes)");
    }

    for (;;) {
      ssize_t n = ::send(fd_, buf.data(), buf.size(), 0);
      if (n < 0) {
        if (errno == EINTR) continue;  // retry on signal
        if (errno == EAGAIN || errno == EWOULDBLOCK)
          return;  // non-blocking, no data
        throw_errno("send()");
      }
      if (static_cast<size_t>(n) != buf.size()) {
        // UDP should send the full datagram atomically or fail.
        throw std::runtime_error("send(): partial datagram sent");
      }
      break;
    }
  }

  /** @brief Close the socket and clear remote information */
  void close() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    has_remote_ = false;
    std::memset(&remote_, 0, sizeof(remote_));
  }

  /**
   * @brief Retrieve the local address (IP in network order, port host order)
   * @return pair<uint32_t,uint16_t> (ip_nbo, port_host)
   */
  std::pair<uint32_t, uint16_t> local_address() const {
    if (fd_ < 0) throw std::runtime_error("Socket not open");
    sockaddr_in addr{};
    socklen_t len = sizeof(addr);
    if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) < 0) {
      throw_errno("getsockname()");
    }
    return {addr.sin_addr.s_addr, ntohs(addr.sin_port)};
  }

  /** @brief Return remote address (ip_nbo, port_host) - throws if not set */
  std::pair<uint32_t, uint16_t> remote_address() const {
    if (!has_remote_) throw std::runtime_error("Remote not set");
    return {remote_.sin_addr.s_addr, ntohs(remote_.sin_port)};
  }

  /**
   * @brief Receive a datagram and optionally obtain source address
   * @param buf Destination buffer
   * @param len Buffer length
   * @param src_ipv4 Optional output for source IPv4 (network byte order)
   * @param src_port Optional output for source port (host order)
   * @param flags Flags passed to recvfrom
   * @return ssize_t number of bytes received, -1 on error
   */
  ssize_t recv_from(void* buf, size_t len, uint32_t* src_ipv4 = nullptr,
                    uint16_t* src_port = nullptr, int flags = 0) const {
    if (fd_ < 0) {
      errno = EBADF;
      return -1;
    }
    sockaddr_in from{};
    socklen_t fromlen = sizeof(from);
    for (;;) {
      ssize_t n = ::recvfrom(fd_, buf, len, flags,
                             reinterpret_cast<sockaddr*>(&from), &fromlen);
      if (n < 0) {
        if (errno == EINTR) continue;
        return -1;
      }
      if (src_ipv4) *src_ipv4 = from.sin_addr.s_addr;  // network byte order
      if (src_port) *src_port = ntohs(from.sin_port);  // host order
      return n;
    }
  }

  /**
   * @brief Receive a datagram with a polling timeout
   * @param buf Destination buffer
   * @param len Buffer length
   * @param timeout_ms Timeout in milliseconds (0 = immediate poll)
   * @param src_ipv4 Optional output source IPv4
   * @param src_port Optional output source port
   * @return ssize_t number of bytes received, 0 on timeout, -1 on error
   */
  ssize_t recv_with_timeout(void* buf, size_t len, int timeout_ms,
                            uint32_t* src_ipv4 = nullptr,
                            uint16_t* src_port = nullptr) const {
    if (fd_ < 0) {
      errno = EBADF;
      return -1;
    }

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret < 0) {
      if (errno == EINTR) return 0;  // interrupted by signal
      return -1;
    }
    if (ret == 0) return 0;  // timeout

    // ready to read
    return recv_from(buf, len, src_ipv4, src_port, 0);
  }

  /**
   * @brief Set socket to blocking or non-blocking mode
   * @param nonblocking true to set O_NONBLOCK, false to clear it
   */
  void set_nonblocking(bool nonblocking = true) {
    if (fd_ < 0) return;
    int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags < 0) throw_errno("fcntl(F_GETFL)");
    if (nonblocking)
      flags |= O_NONBLOCK;
    else
      flags &= ~O_NONBLOCK;
    if (::fcntl(fd_, F_SETFL, flags) < 0) throw_errno("fcntl(F_SETFL)");
  }

  /**
   * @brief Send a UDP datagram to a specific remote IP/port (without
   * connect()).
   * @param buf Byte vector containing the datagram payload
   * @param ip  Remote IPv4 address string
   * @param port Remote UDP port
   * @throws std::runtime_error or std::system_error on unrecoverable errors
   */
  void send_to(const std::vector<uint8_t>& buf, const std::string& ip,
               uint16_t port) const {
    if (fd_ < 0) {
      throw std::runtime_error("send_to(): socket not open");
    }
    if (buf.size() > MAX_UDP_PAYLOAD_SIZE) {
      throw std::length_error("UDP payload too large (> 65507 bytes)");
    }
    if (port == 0) {
      throw std::runtime_error("send_to(): remote port cannot be 0");
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
      throw std::runtime_error("send_to(): invalid remote IP: " + ip);
    }

    for (;;) {
      ssize_t n = ::sendto(fd_, buf.data(), buf.size(), 0,
                           reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
      if (n < 0) {
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        throw_errno("sendto()");
      }
      if (static_cast<size_t>(n) != buf.size()) {
        throw std::runtime_error("send_to(): partial datagram sent");
      }
      break;
    }
  }

 private:
  int fd_{-1};
  sockaddr_in remote_{};
  bool has_remote_{false};
  bool nonblocking{true};

  static void throw_errno(const std::string& msg) {
    throw std::system_error(errno, std::generic_category(), msg);
  }

  void set_cloexec() const {
    if (fd_ < 0) return;
    int flags = ::fcntl(fd_, F_GETFD);
    if (flags >= 0) {
      (void)::fcntl(fd_, F_SETFD, flags | FD_CLOEXEC);
    }
  }
};

}  // namespace gis
