#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace deltat {
  
struct PingData {
  std::vector<uint8_t> buf;
};

// --- Helpers ---------------------------------------------------------------

// Big-endian 16-bit
static inline uint16_t read_u16_be(const uint8_t* p) {
  return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

// Find the next "83P" magic marker and return its file position (or -1 on EOF)
std::streampos findNextPingStart(std::ifstream& file) {
  char a = 0, b = 0, c = 0;
  bool primed1 = false, primed2 = false;

  while (true) {
    int ch = file.get();
    if (!file) break;

    a = b;
    b = c;
    c = static_cast<char>(ch);

    if (!primed1) {
      primed1 = true;
      continue;
    }
    if (!primed2) {
      primed2 = true;
      continue;
    }

    if (a == '8' && b == '3' && c == 'P') {
      return file.tellg() - std::streamoff(3);
    }
  }
  return static_cast<std::streampos>(-1);
}

// Read the next complete ping starting at the sync marker
bool readNextPing(std::ifstream& file, PingData& ping) {
  std::streampos start = findNextPingStart(file);
  if (start == static_cast<std::streampos>(-1)) return false;

  file.seekg(start);

  // Read fixed 256-byte header
  std::vector<uint8_t> header(256);
  file.read(reinterpret_cast<char*>(header.data()), 256);
  if (file.gcount() < 256) return false;

  // Verify magic
  if (!(header[0] == '8' && header[1] == '3' && header[2] == 'P')) {
    std::cerr << "[ERROR] Magic mismatch at " << start << "\n";
    return false;
  }

  // Parse big-endian fields per spec
  const uint8_t version = header[3];
  const uint16_t total_bytes_be = read_u16_be(&header[4]);       // bytes 4-5
  const uint16_t number_of_beams_be = read_u16_be(&header[70]);  // bytes 70-71
  const bool intensity_included = (header[117] == 1);

  // Cross-check expected size from beams/intensity
  const uint32_t expected_bytes =
      256u + (intensity_included ? 4u : 2u) *
                 static_cast<uint32_t>(number_of_beams_be);

  uint32_t total_bytes = total_bytes_be;  // canonical per spec

  // Sanity/consistency checks
  if (total_bytes < 256 || total_bytes > 65535) {
    // Fallback if header length is corrupt
    total_bytes = expected_bytes;
  }
  if (total_bytes != expected_bytes) {
    std::cerr << "[WARN] Size mismatch at " << start
              << " header_total=" << total_bytes_be
              << " expected=" << expected_bytes << "\n";
  }

  // Read the rest of the ping
  ping.buf.resize(total_bytes);
  std::copy(header.begin(), header.end(), ping.buf.begin());

  const uint32_t remaining = total_bytes - 256u;
  file.read(reinterpret_cast<char*>(ping.buf.data() + 256), remaining);
  if (file.gcount() < static_cast<std::streamsize>(remaining)) {
    std::cerr << "[ERROR] Incomplete ping at position " << start << "\n";
    return false;
  }

  std::cout << "[DEBUG] Ping at " << start
            << ", ver=" << static_cast<int>(version) << ", size=" << total_bytes
            << ", beams=" << number_of_beams_be
            << ", intensity=" << (intensity_included ? 1 : 0) << "\n";

  return true;
}

// Utilities
inline uint16_t be16(const uint8_t* p) { return (uint16_t(p[0]) << 8) | p[1]; }
inline float clamp_sv(float v) { return (v > 0.f ? v : 1500.f); }

// Decoded 83P ping
struct P83P {
  // meta
  uint16_t num_beams = 0;
  float sector_deg = 0.f;
  float start_angle_deg = 0.f;
  float angle_increment_deg = 0.f;
  float acoustic_range_m = 0.f;
  float frequency_khz = 0.f;
  float sound_velocity_mps = 1500.f;  // fallback if V=0
  float range_resolution_mm = 0.f;
  uint8_t sample_rate_mode = 0;  // 0 std (0..499), 1 high (0..4999)
  bool intensities_included = true;

  std::vector<uint16_t> range_samples;  // size = num_beams
  std::vector<uint16_t> intensities;    // optional, size = num_beams

  // convenience: compute beam bearing for index i (deg)
  inline float beam_angle_deg(uint16_t i) const {
    return start_angle_deg + angle_increment_deg * float(i);
  }
  // convert a sample value to meters (corrected)
  inline float sample_to_m(uint16_t s) const {
    return (float(s) * (range_resolution_mm / 1000.f)) *
           (sound_velocity_mps / 1500.f);
  }
};

class Parser83P {
 public:
  // Throws std::runtime_error on malformed datagram
  static P83P parse(std::string_view dat) {
    if (dat.size() < 256)
      throw std::runtime_error("83P: datagram too small (<256)");
    const uint8_t* b = reinterpret_cast<const uint8_t*>(dat.data());

    // Magic
    if (b[0] != '8' || b[1] != '3' || b[2] != 'P') {
      throw std::runtime_error("83P: bad magic");
    }

    // Byte 4-5: total bytes 'N' (what was written for this ping)
    const uint16_t total_N = be16(&b[4]);
    if (total_N != dat.size()) {
      // Some streams might not fill header N consistently; warn but continue if
      // dat.size() >= N
      if (total_N > dat.size())
        throw std::runtime_error("83P: announced size > buffer");
    }

    // Byte 70-71: number of beams
    const uint16_t num_beams = be16(&b[70]);
    if (num_beams == 0) throw std::runtime_error("83P: zero beams");

    // Byte 74-75: sector size deg
    const uint16_t sector_x100 = be16(
        &b[74]);  // spec says "in degrees" (not x100) but vendor variants exist
    // The doc table shows "in degrees" (not x100). Most dumps are integer
    // degrees. Use as integer degrees:
    float sector_deg = float(sector_x100);

    // Byte 76-77: Start angle
    // Spec: [Start Angle (in degrees) + 180] * 100
    const uint16_t start_enc = be16(&b[76]);
    float start_angle_deg = (float(start_enc) / 100.f) - 180.f;

    // Byte 78: angle increment (deg / 100)
    float angle_increment_deg = float(b[78]) / 100.f;

    // Byte 79-80: acoustic range (meters)
    float acoustic_range_m = float(be16(&b[79]));

    // Byte 81-82: acoustic frequency (kHz)
    float frequency_khz = float(be16(&b[81]));

    // Byte 83-84: Sound Vel (decimeters/s), V bit is MSB of Byte 83
    float sv_mps = 1500.f;
    if (b[83] & 0x80) {
      const uint16_t sv_dmps = ((uint16_t(b[83] & 0x7F) << 8) | b[84]);
      sv_mps = float(sv_dmps) / 10.f;
    }

    // Byte 85-86: range resolution (mm)
    float range_res_mm = float(be16(&b[85]));

    // Byte 117: intensity flag
    const bool intensities = (b[117] == 1);

    // Byte 122: sample rate (0 std 1 high)
    const uint8_t sample_rate_mode = b[122];

    // Data layout
    const size_t ranges_off = 256;
    const size_t ranges_len = size_t(num_beams) * 2;
    const size_t intens_off = ranges_off + ranges_len;
    const size_t intens_len = intensities ? (size_t(num_beams) * 2) : 0;

    if (dat.size() < ranges_off + ranges_len + intens_len) {
      throw std::runtime_error("83P: truncated payload");
    }

    P83P out;
    out.num_beams = num_beams;
    out.sector_deg = sector_deg;
    out.start_angle_deg = start_angle_deg;
    out.angle_increment_deg = angle_increment_deg;
    out.acoustic_range_m = acoustic_range_m;
    out.frequency_khz = frequency_khz;
    out.sound_velocity_mps = clamp_sv(sv_mps);
    out.range_resolution_mm = range_res_mm;
    out.sample_rate_mode = sample_rate_mode;
    out.intensities_included = intensities;

    out.range_samples.resize(num_beams);
    for (uint16_t i = 0; i < num_beams; ++i) {
      out.range_samples[i] = be16(&b[ranges_off + i * 2]);
    }

    if (intensities) {
      out.intensities.resize(num_beams);
      for (uint16_t i = 0; i < num_beams; ++i) {
        out.intensities[i] = be16(&b[intens_off + i * 2]);
      }
    }

    return out;
  }
};

}  // namespace deltat
