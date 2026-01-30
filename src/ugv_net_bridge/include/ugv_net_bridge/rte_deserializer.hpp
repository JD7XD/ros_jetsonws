#pragma once
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "rte_message.hpp"

namespace gis {

namespace detail {
inline uint16_t be16(const uint8_t* p) {
  return static_cast<uint16_t>((uint16_t(p[0]) << 8) | uint16_t(p[1]));
}
inline uint32_t be32(const uint8_t* p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
         (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
inline uint64_t be64(const uint8_t* p) {
  return (uint64_t(p[0]) << 56) | (uint64_t(p[1]) << 48) |
         (uint64_t(p[2]) << 40) | (uint64_t(p[3]) << 32) |
         (uint64_t(p[4]) << 24) | (uint64_t(p[5]) << 16) |
         (uint64_t(p[6]) << 8) | uint64_t(p[7]);
}
inline double be_double(const uint8_t* p) {
  uint64_t u = be64(p);
  double d;
  std::memcpy(&d, &u, sizeof(d));
  return d;
}
}  // namespace detail

class RteDeserializer {
 public:
  /**
   * @brief Deserialize a single RTE fragment datagram
   *
   * This routine parses one received UDP datagram that contains an RTE
   * fragment according to the ICD. It validates the header tag and message
   * type, extracts header fields (sequence, timestamps, endpoints, route id),
   * then reads the fragmentation fields and the waypoint count followed by
   * the waypoint entries themselves.
   *
   * Important details and validation rules:
   * - Expects the ASCII tag 'R','T','E' at bytes 0..2
   * - Total length is read from bytes 4..5 (big-endian) but not strictly
   *   enforced here; callers may use it for additional checks
   * - Message type must be 0x02 (RTE)
   * - Fragmentation fields live at bytes 34 (fragment_index) and 35
   *   (fragment_count). The code includes backward-compatibility handling
   *   for inconsistent or legacy values (see comments below) — these checks
   *   are intentionally preserved to avoid dropping valid fragments from
   *   older senders.
   * - Waypoint count is a uint16 at bytes 39..40 (big-endian). Waypoints
   *   start at byte offset 41 and each waypoint occupies 23 bytes.
   *
   * @param buf Pointer to the received buffer
   * @param len Length of the buffer in bytes
   * @param out Reference to a Route object to populate with parsed fields
   * @param err Optional pointer to a string that will be set on failure
   * @return size_t Number of waypoints parsed on success; 0 on failure.
   */
  size_t deserialize_fragment(const uint8_t* buf, size_t len, Route& out,
                              std::string* err = nullptr) const {
    if (len < kMinHeader) return fail("buffer too small", err);

    if (!(buf[0] == 'R' && buf[1] == 'T' && buf[2] == 'E')){
      // print these first three bytes for debugging as cout hex
      std::cerr << "\033[31m [RTE] Bad tag bytes: " << std::hex
                << std::uppercase << std::setw(2) << std::setfill('0')
                << static_cast<int>(buf[0]) << " " << std::setw(2)
                << static_cast<int>(buf[1]) << " " << std::setw(2)
                << static_cast<int>(buf[2]) << std::dec << " \033[0m"
                << std::endl;
    return fail("bad tag (expected RTE)", err);}

    // 🔍 Debug print: show first 50 bytes of message header
    // std::cout << "[DEBUG] Header bytes:";
    // for (size_t i = 0; i < 50 && i < len; ++i) {
    //   printf(" %02X", buf[i]);
    // }
    std::cout << std::endl;

    const uint8_t version = buf[3];
    const uint16_t total_len = detail::be16(buf + 4);
    const uint8_t message_type = buf[6];
    const uint8_t flags = buf[7];

    if (message_type != 0x02) return fail("unexpected message_type", err);

    out.version = version;
    out.message_type = message_type;
    out.flags = flags;
    out.sequence = detail::be32(buf + 8);
    out.epoch_seconds = detail::be32(buf + 12);
    out.epoch_millis_residual = detail::be32(buf + 16);

    std::memcpy(&out.source_ipv4, buf + 20, 4);
    out.source_port = detail::be16(buf + 24);
    std::memcpy(&out.dest_ipv4, buf + 26, 4);
    out.dest_port = detail::be16(buf + 30);
    out.route_id = detail::be16(buf + 32);
    // **Fragmentation fields from wire**
    // These are read directly from the packet at the offsets defined in the
    // ICD (bytes 34 and 35). We keep the previous validation above to
    // demonstrate defensive handling in case the `out` object carried
    // unexpected values; the assignment below is the authoritative source of
    // fragmentation metadata for this received fragment.
    out.fragment_index = buf[34];
    out.fragment_count = buf[35];

    // ---- Validation & backward-compatibility handling ----
    // NOTE: The code intentionally includes defensive checks for the
    // fragmentation fields. Some legacy senders may produce invalid
    // fragment_count/fragment_index values; we prefer to coerce these into a
    // reasonable default rather than fail outright so that routes are still
    // accepted when possible.
    if (out.fragment_count == 0) {
      // According to ICD, fragment_count must be >= 1.
      // If zero, treat as a legacy "single fragment" message.
      std::cerr << "\033[33m[WARN] RTE: fragment_count=0 (invalid per ICD) "
                   "— treating as single fragment (count=1)\033[0m"
                << std::endl;
      out.fragment_count = 1;
    }

    // Optional: sanity check of indices. Keep this check to avoid crashes if
    // previous values (possibly default-initialized) are inconsistent.
    if (out.fragment_index >= out.fragment_count) {
      std::cerr << "\033[33m[WARN] RTE: fragment_index ("
                << int(out.fragment_index) << ") >= fragment_count ("
                << int(out.fragment_count) << "), resetting to 0\033[0m"
                << std::endl;
      out.fragment_index = 0;
    }

    // Reserved bytes: 36–38 ignored

    // Total waypoint count (uint16) at bytes 39..40
    if (len < 41) return fail("missing waypoint count", err);
    uint16_t wp_count = detail::be16(buf + 39);

    std::cout << "\033[31m [RTE] Fragment " << int(out.fragment_index) << "/"
              << int(out.fragment_count)
              << ", total waypoints in this fragment: " << wp_count << "\033[0m"
              << std::endl;

    size_t p = 41;  // Waypoints start here
    size_t parsed = 0;

    if (p + Waypoint::expected_wire_size() > len)
      return fail("truncated waypoint data", err);

    while (parsed < wp_count && p + Waypoint::expected_wire_size() <= len) {
      Waypoint wp{};
      wp.serial_no = detail::be16(buf + p);
      p += 2;
      wp.mission_type = buf[p++];
      wp.waypoint_tag = buf[p++];
      wp.latitude_deg = detail::be_double(buf + p);
      p += 8;
      wp.longitude_deg = detail::be_double(buf + p);
      p += 8;
      wp.running_depth_m = detail::be16(buf + p);
      p += 2;
      wp.speed_mps = buf[p++];
      // ascii blue color tag
      /* std::cout << "\033[34m  Waypoint " << parsed + 1
                << ": serial=" << wp.serial_no << ", lat=" << wp.latitude_deg
                << ", lon=" << wp.longitude_deg
                << ", depth=" << wp.running_depth_m
                << ", speed=" << int(wp.speed_mps)
                << ", mission_type=" << int(wp.mission_type)
                << ", tag=" << int(wp.waypoint_tag) << "  \033[0m" << std::endl;
       */

      out.waypoints.push_back(wp);
      ++parsed;
    }

    if (parsed != wp_count) return fail("waypoint count mismatch", err);

    return parsed;
  }

 private:
  static constexpr size_t kMinHeader = 41;
  static size_t fail(const char* why, std::string* err) {
    if (err) *err = why;
    return 0;
  }
};

}  // namespace gis
