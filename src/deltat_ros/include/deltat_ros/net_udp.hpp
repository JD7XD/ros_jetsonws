#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
//net_udp.hpp
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

using namespace std;
namespace deltat::net {

/**
 * RAII-style UDP socket wrapper.
 *
 * Supports:
 *  - Binding to local IP:port
 *  - Sending to a configured remote
 *  - Non-blocking or blocking receive with timeout
 *  - Clear error reporting via std::system_error
 */
class UdpSocket {
 public:
  UdpSocket() = default;
  ~UdpSocket() { close(); }

  // Non-copyable
  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;

  // Movable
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

  void bind_any(const std::string& listen_ip, uint16_t port) {
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw_errno("socket() failed");

    int reuse = 1;
    if (::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0)
      throw_errno("setsockopt(SO_REUSEADDR)");

    int reuse_port = 1;
    if (::setsockopt(fd_, SOL_SOCKET, SO_REUSEPORT, &reuse_port,
                     sizeof(reuse_port)) < 0)
      throw_errno("setsockopt(SO_REUSEPORT)");

    // Allow broadcast
    int broadcast = 1;
    if (::setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &broadcast,
                     sizeof(broadcast)) < 0)
      throw_errno("setsockopt(SO_BROADCAST)");

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr =
        (listen_ip == "0.0.0.0") ? INADDR_ANY : inet_addr(listen_ip.c_str());

    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
      throw_errno("bind() failed");

    // Set non-blocking
    int flags = fcntl(fd_, F_GETFL, 0);
    if (flags == -1) throw_errno("fcntl(F_GETFL)");
    if (fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0)
      throw_errno("fcntl(F_SETFL)");

    std::cerr << "[UdpSocket] Bound to " << listen_ip << ":" << port
              << " (broadcast enabled, non-blocking)" << std::endl;
  }

  // Configure remote peer for send()
  void set_remote(const std::string& ip, uint16_t port) {
    std::memset(&remote_, 0, sizeof(remote_));
    remote_.sin_family = AF_INET;
    remote_.sin_port = htons(port);
    if (::inet_pton(AF_INET, ip.c_str(), &remote_.sin_addr) <= 0) {
      throw std::invalid_argument("invalid remote IP: " + ip);
    }
    has_remote_ = true;
    std::cerr << "[UdpSocket] Remote set to " << ip << ":" << port << std::endl;
  }

  ssize_t recv(std::vector<uint8_t>& out_buf, int timeout_ms = 100) {
    if (fd_ < 0) return -1;

    struct pollfd pfd{fd_, POLLIN, 0};
    int rc = ::poll(&pfd, 1, timeout_ms);
    std::cerr << "poll rc=" << rc << " revents=" << pfd.revents << std::endl;
    if (rc == 0) return 0;  // timeout
    if (rc < 0) throw_errno("poll() failed");

    out_buf.resize(65536);
    sockaddr_in src{};
    socklen_t sl = sizeof(src);
    ssize_t n = ::recvfrom(fd_, out_buf.data(), out_buf.size(), 0,
                           (sockaddr*)&src, &sl);
    if (n > 0) {
      char ip[INET_ADDRSTRLEN];
      inet_ntop(AF_INET, &src.sin_addr, ip, sizeof(ip));
      std::cerr << "[UdpSocket] Received " << n << " bytes from " << ip << ":"
                << ntohs(src.sin_port) << std::endl;
    }
    if (n < 0) {
      if (errno == EWOULDBLOCK || errno == EAGAIN) return 0;
      throw_errno("recvfrom() failed");
    }

    out_buf.resize(static_cast<size_t>(n));
    return n;
  }

  /// Send to configured remote
  void send(const void* data, size_t len) const {
    if (fd_ < 0) throw std::runtime_error("socket not open");
    if (!has_remote_) throw std::runtime_error("remote not set");

    ssize_t n =
        ::sendto(fd_, data, len, 0, (const sockaddr*)&remote_, sizeof(remote_));
    if (n < 0 || static_cast<size_t>(n) != len) {
      throw_errno("sendto() failed");
    }
    std::cerr << "[UdpSocket] Sent " << len << " bytes" << std::endl;
  }

  int fd() const { return fd_; }
  void close() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

 private:
  int fd_{-1};
  sockaddr_in remote_{};
  bool has_remote_{false};

  static void throw_errno(const std::string& msg) {
    throw std::system_error(errno, std::generic_category(), msg);
  }
};

}  // namespace deltat::net
