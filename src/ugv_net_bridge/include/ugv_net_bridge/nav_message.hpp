/**
 * @file nav_message.hpp
 * @brief In-memory representation of the NAV UDP message defined by the ICD
 * @details The NAV message is a fixed 256-byte packet carrying the vehicle
 * state (timestamp, pose, velocities, GNSS and quality metrics). Fields are
 * stored in host-native types here; the serializer converts them into
 * the ICD's big-endian wire format.
 */

#pragma once
#include <cstdint>

namespace gis {

/**
 * @brief Representation of a NAV (odometry/state) packet
 *
 * This struct mirrors the logical fields described in the ICD. The
 * serialize/deserialize helpers in the package convert these fields to/from
 * the 256-byte big-endian wire-format. Unused/reserved bytes are set to 0 on
 * the wire.
 */
struct NavMessage {
  // Header
  uint8_t tag[3] = {'N', 'A', 'V'};  ///< ASCII 'N','A','V'
  uint8_t version = 0x01;            ///< ICD version
  uint16_t total_len = 256;          ///< fixed packet length
  uint8_t message_type = 0x03;      ///< NAV
  uint8_t flags = 0;

  // Core
  uint32_t sequence = 0;            ///< monotonic sequence number
  uint32_t epoch_seconds = 0;       ///< UTC seconds
  uint32_t epoch_ms_residual = 0;   ///< millisecond residual

  // Endpoints (IPs in network order; ports in host order)
  uint32_t source_ipv4_nbo = 0;     ///< IPv4 in network byte order
  uint16_t source_port = 0;
  uint32_t dest_ipv4_nbo = 0;       ///< IPv4 in network byte order
  uint16_t dest_port = 0;

  // Timestamp (calendar)
  uint16_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minutes = 0;
  uint8_t seconds = 0;
  uint16_t milliseconds = 0;

  // Attitude, rates, heave
  float roll_deg = 0.f;
  float pitch_deg = 0.f;
  float heading_deg = 0.f;
  float roll_rate_dps = 0.f;
  float pitch_rate_dps = 0.f;
  float heading_rate_dps = 0.f;
  float heave_m = 0.f;

  // Vel NED
  float vel_n_mps = 0.f;
  float vel_e_mps = 0.f;
  float vel_d_mps = 0.f;

  // Geodetic and altitude
  double lat_deg = 0.0;
  double lon_deg = 0.0;
  float alt_m = 0.f;

  // Std devs (units agreed by parties in ICD; stored as uint16 on wire)
  uint16_t lat_std = 0;
  uint16_t lon_std = 0;
  uint16_t vel_n_std = 0;
  uint16_t vel_e_std = 0;
  uint16_t vel_d_std = 0;
  uint16_t roll_std = 0;
  uint16_t pitch_std = 0;
  uint16_t heading_std = 0;

  // Altimeter and environment
  float altimeter_depth_m = 0.f;
  float altimeter_temp_c = 0.f;
  uint16_t running_depth_mm = 0;
  uint16_t reserved1 = 0;

  // Mission control
  uint8_t mission_cmd = 0;
  uint8_t reserved2 = 0;

  // Local pose and body velocities
  float x_m = 0.f;
  float y_m = 0.f;
  float z_m = 0.f;
  float surge_mps = 0.f;
  float sway_mps = 0.f;

  // --- NEW: Terrain metrics (12 bytes) ---
  // terrain_depth_m: estimated seafloor/terrain Z under vehicle
  // clearance_safe_m: current safe clearance under vehicle
  // clearance_ahead_m: predicted safe clearance ahead of vehicle
  float terrain_depth_m = 0.f;
  float clearance_safe_m = 0.f;
  float clearance_ahead_m = 0.f;
};

}  // namespace gis
