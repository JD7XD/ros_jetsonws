/**
 * @file rte_message.hpp
 * @brief Definitions for RTE (Route) wire-format structures
 * @details Contains light-weight in-memory representations of the RTE
 * waypoint and route structures used by the RTE serializer/deserializer
 * and the route receiver. Fields map directly to the ICD provided for the
 * RTE UDP message format (big-endian wire encoding).
 */

#pragma once
#include <cstdint>
#include <vector>

namespace gis {

/**
 * @brief Represents a single waypoint in the RTE protocol
 *
 * Wire-size (on the network) is 23 bytes per waypoint in the ICD:
 * - serial_no      : uint16 (2)
 * - mission_type   : uint8  (1)
 * - waypoint_tag   : uint8  (1)
 * - latitude_deg   : double (8) IEEE-754 big-endian
 * - longitude_deg  : double (8) IEEE-754 big-endian
 * - running_depth_m: uint16 (2)
 * - speed_mps      : uint8  (1)
 */
struct Waypoint {
  uint16_t serial_no = 0;
  uint8_t mission_type = 0;
  uint8_t waypoint_tag = 0;
  double latitude_deg = 0.0;
  double longitude_deg = 0.0;
  uint16_t running_depth_m = 0;
  uint8_t speed_mps = 0;

  /**
   * @brief Returns expected size of a waypoint on the wire (bytes)
   */
  static constexpr size_t expected_wire_size() { return 23; }
};

/**
 * @brief In-memory representation of a Route message (RTE)
 *
 * This structure holds header fields defined by the ICD and a vector of
 * decoded @ref Waypoint entries. Note that the wire-format uses big-endian
 * (network order) for integer fields and IEEE-754 big-endian for doubles.
 */
struct Route {
  uint8_t version = 0x01;
  uint8_t message_type = 0x02;
  uint8_t flags = 0;
  uint32_t sequence = 0;
  uint32_t epoch_seconds = 0;
  uint32_t epoch_millis_residual = 0;
  uint32_t source_ipv4 = 0;  ///< stored in network byte order
  uint16_t source_port = 0;
  uint32_t dest_ipv4 = 0;    ///< stored in network byte order
  uint16_t dest_port = 0;
  uint16_t route_id = 0;

  // Fragmentation info (bytes 34 and 35 of header per ICD)
  uint8_t fragment_index = 0;  ///< 0-based
  uint8_t fragment_count = 1;  ///< total number of fragments

  std::vector<Waypoint> waypoints;  ///< decoded waypoint list for this fragment
};

/**
 * @brief Helper to quickly construct a Waypoint instance
 * @param serial waypoint serial number
 * @param latitude_deg latitude in degrees (WGS84)
 * @param longitude_deg longitude in degrees (WGS84)
 * @param depth_m running depth in meters
 * @param speed_mps speed in m/s (stored as uint8 on the wire)
 * @param mission_type optional mission type byte
 * @param waypoint_tag optional waypoint tag byte
 * @return Waypoint constructed value
 */
inline Waypoint make_waypoint(uint16_t serial, double latitude_deg,
                              double longitude_deg, uint16_t depth_m,
                              uint8_t speed_mps, uint8_t mission_type = 0,
                              uint8_t waypoint_tag = 0) {
  Waypoint wp;
  wp.serial_no = serial;
  wp.latitude_deg = latitude_deg;
  wp.longitude_deg = longitude_deg;
  wp.running_depth_m = depth_m;
  wp.speed_mps = speed_mps;
  wp.mission_type = mission_type;
  wp.waypoint_tag = waypoint_tag;
  return wp;
}

}  // namespace gis
