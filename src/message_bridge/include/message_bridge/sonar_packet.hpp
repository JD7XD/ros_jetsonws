// message_bridge/include/message_bridge/sonar_packet.hpp
#pragma once

#include <vector>
#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <cmath>

namespace message_bridge {

/**
 * Parsed representation of a single sonar return packet (1 of N).
 * This is a light-weight parser that extracts header fields and the echo payload.
 *
 * Usage:
 *   SonarPacket pkt;
 *   pkt.parse_from_buffer(buf, len);
 */
struct SonarPacket
{
  std::array<uint8_t,3> signature{{0,0,0}}; // 'I','U'/'V','X'
  uint8_t head_id = 0;
  uint8_t serial_status = 0;
  uint8_t packet_number = 0;
  uint8_t firmware_version = 0;
  uint8_t range = 0;
  uint16_t data_bytes = 0;
  uint8_t external_trigger_status = 0;

  // PRH converted values (degrees). If PRH not present these are zero.
  float pitch_deg = 0.0f;
  float roll_deg  = 0.0f;
  float heading_deg = 0.0f;

  uint32_t timer_ticks = 0;
  uint8_t run_mode = 0;
  uint8_t gain = 0;
  uint16_t agc_range = 0;
  uint16_t agc_max = 0;

  std::array<uint8_t,3> reserved{{0,0,0}};

  // Echo data for this packet (usually 1000 bytes).
  std::vector<uint8_t> echo_data;

  // parse a complete packet buffer (should contain header + data + terminating byte)
  // returns true on success. Throws on malformed inputs.
  void parse_from_buffer(const uint8_t * buf, size_t len)
  {
    if (!buf || len < 33) {
      throw std::runtime_error("Buffer too small for sonar packet");
    }

    // signature
    signature[0] = buf[0];
    signature[1] = buf[1];
    signature[2] = buf[2];

    head_id = buf[3];
    serial_status = buf[4];
    packet_number = buf[5];
    firmware_version = buf[6];
    range = buf[7];

    // bytes 8-9 internal
    data_bytes = static_cast<uint16_t>( (static_cast<uint16_t>(buf[10]) << 8) | buf[11] );

    external_trigger_status = buf[12];

    // pitch bytes: Byte14 (LO) Byte15 (HI)
    auto decode_angle = [](uint8_t lo, uint8_t hi) -> float {
      uint16_t raw = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
      bool negative = (hi & 0x80) != 0;
      int32_t signed_val = negative ? static_cast<int32_t>(raw) - 65536 : static_cast<int32_t>(raw);
      float deg = static_cast<float>(signed_val) * 360.0f / 65536.0f;
    };

    // Check availability of indices before reading PRH/time fields
    if (len >= 32) {
      pitch_deg = decode_angle(buf[14], buf[15]);
      roll_deg = decode_angle(buf[16], buf[17]);
      heading_deg = decode_angle(buf[18], buf[19]);
      timer_ticks = (static_cast<uint32_t>(buf[21]) << 8) | buf[20];
      run_mode = buf[22];
      // buf[23] reserved
      gain = buf[24];
      agc_range = (static_cast<uint16_t>(buf[25]) << 8) | buf[26];
      agc_max = (static_cast<uint16_t>(buf[27]) << 8) | buf[28];

      reserved[0] = buf[29];
      reserved[1] = buf[30];
      reserved[2] = buf[31];
    }

    // check that the buffer contains the echo payload + termination
    size_t expected_total = 32 + data_bytes + 1; // header + data + terminator
    if (len < expected_total) {
      throw std::runtime_error("Incomplete packet: expected total bytes not present");
    }
    uint8_t term = buf[32 + data_bytes];
    if (term != 0xFC) {
      throw std::runtime_error("Invalid termination byte (expected 0xFC)");
    }

    // copy echo payload
    echo_data.resize(data_bytes);
    if (data_bytes > 0) {
      std::memcpy(echo_data.data(), &buf[32], data_bytes);
    }
  }
};

} // namespace message_bridge

/***
 * Parse a single return packet buffer (header + payload + terminator) into an in-memory representation.
 * Extracts data_bytes from bytes 10-11 ((buf[10] << 8) | buf[11]).
 * Validates terminator is 0xFC.
 * Decodes angles (pitch/roll/heading) from 16-bit values using spec:\
 *     If high bit set: value - 65536, then deg = value * 360 / 65536.
 *     Else deg = raw * 360 / 65536.
 * Copies echo payload to echo_data vector.
 */



