// message_bridge/include/message_bridge/switch_command.hpp
#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <cmath>

namespace message_bridge {

struct SwitchCommand
{
  // Fixed header values
  static constexpr uint8_t HEADER0 = 0xFE;
  static constexpr uint8_t HEADER1 = 0x44;
  static constexpr uint8_t TERM = 0xFD;

  uint8_t head_id = 0x10;
  uint8_t range = 20;             // e.g. 5,10,20,30...
  uint16_t nadir_offset = 0;      // 16-bit encoded per spec
  uint8_t start_gain = 10;        // 0-20
  uint8_t absorption = 10;        // byte 10
  uint8_t agc_threshold = 120;    // byte 11
  uint8_t packet_number = 0;      // 0..7 or 0..15
  uint8_t pulse_length10us = 12;  // byte14 = pulse/10us
  uint8_t external_trigger_control = 0;
  uint16_t external_trigger_delay100us = 0;
  uint8_t data_points = 8;        // 8 or 16
  uint8_t data_bits = 8;
  uint8_t prh_command = 0x00;
  uint8_t run_mode = 0x00;
  uint8_t switch_delay_2ms = 0;   // byte24 = delay(ms)/2
  uint8_t frequency = 86;         // 58,86,169,68

  // Helper: set nadir offset from degrees (Angle = mounting + roll). Negative supported.
  // The spec: NadirOffset = (Angle/360.0)*65536; if Angle < 0 set MSB 0x8000
  void set_nadir_offset_deg(float angle_deg)
  {
    // normalize to [-180,180) for reasonable values
    float ang = angle_deg;
    while (ang >= 180.0f) ang -= 360.0f;
    while (ang < -180.0f) ang += 360.0f;

    uint32_t raw = static_cast<uint32_t>(std::round((ang / 360.0f) * 65536.0f)) & 0x7FFF;
    if (ang < 0.0f) raw |= 0x8000u;
    nadir_offset = static_cast<uint16_t>(raw);
  }

  std::array<uint8_t,27> to_bytes() const
  {
    std::array<uint8_t,27> b;
    b.fill(0);

    b[0] = HEADER0;
    b[1] = HEADER1;
    b[2] = head_id;
    b[3] = range;
    b[4] = 0; // reserved
    b[5] = static_cast<uint8_t>((nadir_offset & 0xFF00) >> 8);
    b[6] = static_cast<uint8_t>(nadir_offset & 0x00FF);
    b[7] = 0; // reserved
    b[8] = start_gain;
    b[9] = 1; // per spec, always 1
    b[10] = absorption;
    b[11] = agc_threshold;
    b[12] = 0; // reserved
    b[13] = packet_number;
    b[14] = pulse_length10us;
    b[15] = 0; // reserved
    b[16] = external_trigger_control;
    b[17] = static_cast<uint8_t>((external_trigger_delay100us & 0xFF00) >> 8);
    b[18] = static_cast<uint8_t>(external_trigger_delay100us & 0x00FF);
    b[19] = data_points;
    b[20] = data_bits;
    b[21] = prh_command;
    b[22] = run_mode;
    b[23] = 0; // reserved
    b[24] = switch_delay_2ms;
    b[25] = frequency;
    b[26] = TERM;

    return b;
  }
};

} // namespace message_bridge


/**************
 *  Build the 27-byte Switch Data Command exactly per the Model 837 spec.
 *  The to_bytes() method guarantees the exact indices and default reserved bytes.
set_nadir_offset_deg() follows spec: NadirOffset = (angle/360)*65536, sets sign bit if negative



*/