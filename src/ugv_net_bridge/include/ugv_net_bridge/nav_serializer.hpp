#pragma once
#include <array>
#include <cstdint>
#include <cstring>

#include "ugv_net_bridge/nav_message.hpp"

namespace gis {

/**
 * @file nav_serializer.hpp
 * @brief Serialization helpers for the fixed-size NAV (256 byte) packet
 * @details Functions here convert an in-memory @ref NavMessage into the
 * 256-byte big-endian wire-format defined by the ICD. All multi-byte fields
 * are written in network byte order. Unused bytes are left as zero.
 */

/** @brief Write big-endian uint16 into buffer */
inline void put_be16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[1] = static_cast<uint8_t>(v & 0xFF);
}
/** @brief Write big-endian uint32 into buffer */
inline void put_be32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[3] = static_cast<uint8_t>(v & 0xFF);
}
/** @brief Write big-endian uint64 into buffer */
inline void put_be64(uint8_t* p, uint64_t v) {
  p[0] = static_cast<uint8_t>((v >> 56) & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 48) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 40) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 32) & 0xFF);
  p[4] = static_cast<uint8_t>((v >> 24) & 0xFF);
  p[5] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[6] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[7] = static_cast<uint8_t>(v & 0xFF);
}
/** @brief Write a big-endian float (IEEE-754) into buffer */
inline void put_be_float(uint8_t* p, float f) {
  uint32_t u;
  std::memcpy(&u, &f, sizeof(u));
  put_be32(p, u);
}
/** @brief Write a big-endian double (IEEE-754) into buffer */
inline void put_be_double(uint8_t* p, double d) {
  uint64_t u;
  std::memcpy(&u, &d, sizeof(u));
  put_be64(p, u);
}

/**
 * @brief Serialize a NavMessage into the fixed 256-byte wire format
 * @param m NavMessage to serialize
 * @return std::array<uint8_t,256> The serialized packet ready for UDP send
 * @note All multi-byte fields are written big-endian. The returned buffer is
 * zero-initialized so reserved/unused regions are already cleared.
 */
inline std::array<uint8_t, 256> serialize_nav(const NavMessage& m) {
  std::array<uint8_t, 256> b{};
  // Header
  b[0] = m.tag[0];
  b[1] = m.tag[1];
  b[2] = m.tag[2];
  b[3] = m.version;
  put_be16(&b[4], 256);
  b[6] = m.message_type;
  b[7] = m.flags;

  // Core
  put_be32(&b[8], m.sequence);
  put_be32(&b[12], m.epoch_seconds);
  put_be32(&b[16], m.epoch_ms_residual);

  // Endpoints (IPs already net order; copy bytes as-is)
  std::memcpy(&b[20], &m.source_ipv4_nbo, 4);
  put_be16(&b[24], m.source_port);
  std::memcpy(&b[26], &m.dest_ipv4_nbo, 4);
  put_be16(&b[30], m.dest_port);

  // Timestamp
  put_be16(&b[32], m.year);
  b[34] = m.month;
  b[35] = m.day;
  b[36] = m.hour;
  b[37] = m.minutes;
  b[38] = m.seconds;
  put_be16(&b[39], m.milliseconds);

  // Attitude, rates, heave
  put_be_float(&b[41], m.roll_deg);
  put_be_float(&b[45], m.pitch_deg);
  put_be_float(&b[49], m.heading_deg);
  put_be_float(&b[53], m.roll_rate_dps);
  put_be_float(&b[57], m.pitch_rate_dps);
  put_be_float(&b[61], m.heading_rate_dps);
  put_be_float(&b[65], m.heave_m);

  // Vel NED
  put_be_float(&b[69], m.vel_n_mps);
  put_be_float(&b[73], m.vel_e_mps);
  put_be_float(&b[77], m.vel_d_mps);

  // Geodetic and altitude
  put_be_double(&b[81], m.lat_deg);
  put_be_double(&b[89], m.lon_deg);
  put_be_float(&b[97], m.alt_m);

  // Std devs
  put_be16(&b[101], m.lat_std);
  put_be16(&b[103], m.lon_std);
  put_be16(&b[105], m.vel_n_std);
  put_be16(&b[107], m.vel_e_std);
  put_be16(&b[109], m.vel_d_std);
  put_be16(&b[111], m.roll_std);
  put_be16(&b[113], m.pitch_std);
  put_be16(&b[115], m.heading_std);

  // Altimeter and env
  put_be_float(&b[117], m.altimeter_depth_m);
  put_be_float(&b[121], m.altimeter_temp_c);
  put_be16(&b[125], m.running_depth_mm);
  put_be16(&b[127], m.reserved1);

  // Mission control + reserved
  b[129] = m.mission_cmd;
  b[130] = m.reserved2;

  // Local pose and body velocities
  put_be_float(&b[131], m.x_m);
  put_be_float(&b[135], m.y_m);
  put_be_float(&b[139], m.z_m);
  put_be_float(&b[143], m.surge_mps);
  put_be_float(&b[147], m.sway_mps);

 // --- NEW: Terrain block (12 bytes, 3 floats) ---
  put_be_float(&b[151], m.terrain_depth_m);
  put_be_float(&b[155], m.clearance_safe_m);
  put_be_float(&b[159], m.clearance_ahead_m);

  // [163..255] remain zero  
  return b;
}

}  // namespace gis
