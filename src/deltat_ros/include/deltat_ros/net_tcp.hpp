#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace deltat::net {

/**
 * RAII-style UDP socket wrapper.
 *
 * Supports:
 *  - Binding to local IP:port
 *  - Optional broadcast enable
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

    // #ifdef SO_REUSEPORT
    //     int reuse_port = 1;
    //     (void)::setsockopt(fd_, SOL_SOCKET, SO_REUSEPORT, &reuse_port,
    //                        sizeof(reuse_port));
    // #endif

    // Allow broadcast receive
    int broadcast = 1;
    (void)::setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &broadcast,
                       sizeof(broadcast));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr =
        (listen_ip == "0.0.0.0") ? INADDR_ANY : inet_addr(listen_ip.c_str());

    int rcvbuf = 4 * 1024 * 1024;
    (void)::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    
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

  // Configure remote peer for send() (not used in RX-only mode)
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

  // Legacy receive (no source info). Returns: 0 timeout, >0 bytes, -1
  // closed/error.
  ssize_t recv(std::vector<uint8_t>& out_buf, int timeout_ms = 100) {
    if (fd_ < 0) return -1;

    struct pollfd pfd{fd_, POLLIN, 0};
    int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc == 0) return 0;  // timeout
    if (rc < 0) throw_errno("poll() failed");
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;

    out_buf.resize(65536);
    sockaddr_in src{};
    socklen_t sl = sizeof(src);
    ssize_t n = ::recvfrom(fd_, out_buf.data(), out_buf.size(), 0,
                           (sockaddr*)&src, &sl);
    if (n == 0) return 0;
    if (n < 0) {
      if (errno == EWOULDBLOCK || errno == EAGAIN) return 0;
      throw_errno("recvfrom() failed");
    }

    out_buf.resize(static_cast<size_t>(n));
    return n;
  }

  // Receive with source address info. Returns: 0 timeout, >0 bytes, -1
  // closed/error.
  ssize_t recv_from(std::vector<uint8_t>& out_buf, std::string* out_src_ip,
                    uint16_t* out_src_port, int timeout_ms = 100) {
    if (fd_ < 0) return -1;

    struct pollfd pfd{fd_, POLLIN, 0};
    int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc == 0) return 0;  // timeout
    if (rc < 0) throw_errno("poll() failed");
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;

    out_buf.resize(65536);
    sockaddr_in src{};
    socklen_t sl = sizeof(src);
    ssize_t n = ::recvfrom(fd_, out_buf.data(), out_buf.size(), 0,
                           (sockaddr*)&src, &sl);
    if (n == 0) return 0;
    if (n < 0) {
      if (errno == EWOULDBLOCK || errno == EAGAIN) return 0;
      throw_errno("recvfrom() failed");
    }

    if (out_src_ip) {
      char ip[INET_ADDRSTRLEN]{};
      ::inet_ntop(AF_INET, &src.sin_addr, ip, sizeof(ip));
      *out_src_ip = ip;
    }
    if (out_src_port) *out_src_port = ntohs(src.sin_port);

    out_buf.resize(static_cast<size_t>(n));
    return n;
  }

  // Send to configured remote (not used in RX-only mode)
  void send(const void* data, size_t len) const {
    if (fd_ < 0) throw std::runtime_error("socket not open");
    if (!has_remote_) throw std::runtime_error("remote not set");

    ssize_t n =
        ::sendto(fd_, data, len, 0, (const sockaddr*)&remote_, sizeof(remote_));
    if (n < 0 || static_cast<size_t>(n) != len) {
      throw_errno("sendto() failed");
    }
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

// #pragma once

// #include <arpa/inet.h>
// #include <fcntl.h>
// #include <netinet/in.h>
// #include <netinet/tcp.h>
// #include <poll.h>
// #include <sys/socket.h>
// #include <unistd.h>

// #include <cerrno>
// #include <cstdint>
// #include <cstring>
// #include <iostream>
// #include <stdexcept>
// #include <string>
// #include <system_error>
// #include <vector>

// namespace deltat::net {

// class TcpClient {
//  public:
//   TcpClient() = default;
//   ~TcpClient() { close(); }

//   TcpClient(const TcpClient&) = delete;
//   TcpClient& operator=(const TcpClient&) = delete;

//   TcpClient(TcpClient&& other) noexcept { *this = std::move(other); }
//   TcpClient& operator=(TcpClient&& other) noexcept {
//     if (this != &other) {
//       close();
//       fd_ = other.fd_;
//       other.fd_ = -1;
//     }
//     return *this;
//   }

//   // Connect to remote (optionally bind to local_ip)
//   void connect_remote(const std::string& remote_ip, uint16_t remote_port,
//                       const std::string& local_ip = "0.0.0.0") {
//     close();

//     fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
//     if (fd_ < 0) throw_errno("socket() failed");

//     int reuse = 1;
//     if (::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) <
//     0)
//       throw_errno("setsockopt(SO_REUSEADDR)");

// #ifdef SO_REUSEPORT
//     int reuse_port = 1;
//     (void)::setsockopt(fd_, SOL_SOCKET, SO_REUSEPORT, &reuse_port,
//                        sizeof(reuse_port));
// #endif

//     // Disable Nagle
//     int nodelay = 1;
//     if (::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &nodelay,
//     sizeof(nodelay)) <
//         0)
//       throw_errno("setsockopt(TCP_NODELAY)");

//     // Enable keepalive (best-effort platform options)
//     int keep = 1;
//     (void)::setsockopt(fd_, SOL_SOCKET, SO_KEEPALIVE, &keep, sizeof(keep));
// #ifdef TCP_KEEPIDLE
//     int idle = 10;
//     (void)::setsockopt(fd_, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
// #endif
// #ifdef TCP_KEEPINTVL
//     int intvl = 3;
//     (void)::setsockopt(fd_, IPPROTO_TCP, TCP_KEEPINTVL, &intvl,
//     sizeof(intvl));
// #endif
// #ifdef TCP_KEEPCNT
//     int cnt = 3;
//     (void)::setsockopt(fd_, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
// #endif
// #ifdef TCP_USER_TIMEOUT
//     int user_timeout_ms = 5000;
//     (void)::setsockopt(fd_, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms,
//                        sizeof(user_timeout_ms));
// #endif

//     // Optional local bind to select interface
//     if (local_ip != "0.0.0.0") {
//       sockaddr_in local{};
//       local.sin_family = AF_INET;
//       local.sin_port = htons(0);  // ephemeral
//       if (::inet_pton(AF_INET, local_ip.c_str(), &local.sin_addr) <= 0) {
//         throw std::invalid_argument("invalid local IP: " + local_ip);
//       }
//       if (::bind(fd_, reinterpret_cast<sockaddr*>(&local), sizeof(local)) <
//       0) {
//         throw_errno("bind(local) failed");
//       }
//     }

//     sockaddr_in remote{};
//     remote.sin_family = AF_INET;
//     remote.sin_port = htons(remote_port);
//     if (::inet_pton(AF_INET, remote_ip.c_str(), &remote.sin_addr) <= 0) {
//       throw std::invalid_argument("invalid remote IP: " + remote_ip);
//     }

//     if (::connect(fd_, reinterpret_cast<sockaddr*>(&remote), sizeof(remote))
//     <
//         0)
//       throw_errno("connect() failed");

//     // Non-blocking for polling
//     int flags = fcntl(fd_, F_GETFL, 0);
//     if (flags == -1) throw_errno("fcntl(F_GETFL)");
//     if (fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0)
//       throw_errno("fcntl(F_SETFL)");

//     std::cerr << "[TcpClient] Connected to " << remote_ip << ":" <<
//     remote_port
//               << " (non-blocking)" << std::endl;
//   }

//   // Receive some bytes (0=timeout, >0=bytes read, -1=peer closed or error)
//   ssize_t recv_some(std::vector<uint8_t>& out_buf, int timeout_ms = 100) {
//     if (fd_ < 0) return -1;

//     struct pollfd pfd{fd_, POLLIN, 0};
//     int rc = ::poll(&pfd, 1, timeout_ms);
//     if (rc == 0) return 0;  // timeout
//     if (rc < 0) throw_errno("poll() failed");
//     if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) return -1;

//     out_buf.resize(65536);
//     ssize_t n = ::recv(fd_, out_buf.data(), out_buf.size(), 0);
//     if (n == 0) {
//       // Peer closed
//       return -1;
//     }
//     if (n < 0) {
//       if (errno == EWOULDBLOCK || errno == EAGAIN) return 0;
//       throw_errno("recv() failed");
//     }

//     out_buf.resize(static_cast<size_t>(n));
//     return n;
//   }

//   // Send all bytes or throw (handles EWOULDBLOCK with POLLOUT)
//   void send_all(const void* data, size_t len) const {
//     if (fd_ < 0) throw std::runtime_error("socket not open");
//     const uint8_t* p = static_cast<const uint8_t*>(data);
//     size_t total = 0;
//     while (total < len) {
//       ssize_t n = ::send(fd_, p + total, len - total, 0);
//       if (n < 0) {
//         if (errno == EINTR) continue;
//         if (errno == EWOULDBLOCK || errno == EAGAIN) {
//           struct pollfd pfd{fd_, POLLOUT, 0};
//           int rc = ::poll(&pfd, 1, 2000);
//           if (rc <= 0) throw_errno("poll(POLLOUT) for send failed");
//           continue;
//         }
//         throw_errno("send() failed");
//       }
//       total += static_cast<size_t>(n);
//     }
//   }

//   int fd() const { return fd_; }
//   void close() {
//     if (fd_ >= 0) {
//       ::close(fd_);
//       fd_ = -1;
//     }
//   }

//  private:
//   int fd_{-1};

//   static void throw_errno(const std::string& msg) {
//     throw std::system_error(errno, std::generic_category(), msg);
//   }
// };

// }  // namespace deltat::net
