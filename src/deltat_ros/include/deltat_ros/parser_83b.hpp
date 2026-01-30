#pragma once
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <vector>
#include <iostream>
#include <fstream>
#include <vector>
#include <cstdint>
#include <algorithm>

namespace deltat83b {

struct PingData {
    std::vector<uint8_t> buf;
};

// --- Helpers ---------------------------------------------------------------

// Big-endian 16-bit
static inline uint16_t read_u16_be(const uint8_t* p) {
    return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

// Big-endian 24-bit (for total size in header bytes 4–6)
static inline uint32_t read_u24_be(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 16) |
           (static_cast<uint32_t>(p[1]) << 8)  |
           static_cast<uint32_t>(p[2]);
}

// Scan forward until "83B" magic marker is found
std::streampos findNextPingStart(std::ifstream& file) {
    char a = 0, b = 0, c = 0;
    bool primed1 = false, primed2 = false;

    while (true) {
        int ch = file.get();
        if (!file) break;

        a = b;
        b = c;
        c = static_cast<char>(ch);

        if (!primed1) { primed1 = true; continue; }
        if (!primed2) { primed2 = true; continue; }

        if (a == '8' && b == '3' && c == 'B') {
            return file.tellg() - std::streamoff(3);
        }
    }
    return static_cast<std::streampos>(-1);
}

// Read the next ping from an 83B file
bool readNextPing(std::ifstream& file, PingData& ping) {
    std::streampos start = findNextPingStart(file);
    if (start == static_cast<std::streampos>(-1)) return false;

    file.seekg(start);

    // Read header
    std::vector<uint8_t> header(256);
    file.read(reinterpret_cast<char*>(header.data()), 256);
    if (file.gcount() < 256) return false;

    // Verify magic
    if (!(header[0] == '8' && header[1] == '3' && header[2] == 'B')) {
        std::cerr << "[ERROR] Magic mismatch at " << start << "\n";
        return false;
    }

    // Parse header fields
    const uint8_t  version            = header[3];
    const uint32_t total_bytes_be     = read_u24_be(&header[4]);    // bytes 4-6
    const uint16_t number_of_beams_be = read_u16_be(&header[70]);   // bytes 70-71

    // Expected size from beams
    const uint32_t expected_bytes =
        256u + 500u * static_cast<uint32_t>(number_of_beams_be);

    uint32_t total_bytes = total_bytes_be;

    // Sanity check
    if (total_bytes < 256 || total_bytes > 50'000'000) {
        total_bytes = expected_bytes;
    }
    if (total_bytes != expected_bytes) {
        std::cerr << "[WARN] Size mismatch at " << start
                  << " header_total=" << total_bytes_be
                  << " expected=" << expected_bytes << "\n";
    }

    // Read rest of ping
    ping.buf.resize(total_bytes);
    std::copy(header.begin(), header.end(), ping.buf.begin());

    const uint32_t remaining = total_bytes - 256u;
    file.read(reinterpret_cast<char*>(ping.buf.data() + 256), remaining);
    if (file.gcount() < static_cast<std::streamsize>(remaining)) {
        std::cerr << "[ERROR] Incomplete ping at position " << start << "\n";
        return false;
    }

    std::cout << "[DEBUG] Ping at " << start
              << ", ver=" << static_cast<int>(version)
              << ", size=" << total_bytes
              << ", beams=" << number_of_beams_be
              << "\n";

    return true;
}

} // namespace deltat83b
namespace deltat {

struct P83B {
  uint16_t num_beams{};
  uint16_t num_bins{};
  float sector_deg{};
  float start_angle_deg{};
  float angle_increment_deg{};
  float frequency_khz{};
  float sound_velocity_mps{1500.f};
  float dr_m{0.0f};               // range resolution (meters/bin)
  bool range_major_layout{true};  // we’ll publish range-major for ROS consumer

  std::vector<uint8_t> amplitudes;  // size = num_beams * num_bins
};

class Parser83B {
 public:
  static P83B parse(std::string_view dat) {
    if (dat.size() < 256) throw std::runtime_error("83B: too small");
    const uint8_t* b = reinterpret_cast<const uint8_t*>(dat.data());

    // Magic
    if (b[0] != '8' || b[1] != '3' || b[2] != 'B')
      throw std::runtime_error("83B: bad magic");

    // Total length (3 bytes)
    const uint32_t total_N =
        (uint32_t(b[4]) << 16) | (uint32_t(b[5]) << 8) | b[6];
    if (total_N > dat.size())
      throw std::runtime_error("83B: announced size > buffer");

    // Header fields
    const uint16_t num_beams = (uint16_t(b[70]) << 8) | b[71];
    if (!num_beams) throw std::runtime_error("83B: zero beams");

    const uint16_t num_bins = (uint16_t(b[72]) << 8) | b[73];  // usually 500

    const float sector_deg = float((uint16_t(b[74]) << 8) | b[75]);

    const uint16_t start_enc = (uint16_t(b[76]) << 8) | b[77];
    const float start_angle_deg = (float(start_enc) / 100.f) - 180.f;

    const float angle_increment_deg = float(b[78]) / 100.f;

    const float acoustic_range_m = float((uint16_t(b[79]) << 8) | b[80]);

    const float frequency_khz = float((uint16_t(b[81]) << 8) | b[82]);

    float sv_mps = 1500.f;
    if (b[83] & 0x80) {
      const uint16_t sv_dmps = ((uint16_t(b[83] & 0x7F) << 8) | b[84]);
      sv_mps = float(sv_dmps) / 10.f;
    }

    float dr_m = 0.f;
    const uint16_t rr_mm = (uint16_t(b[85]) << 8) | b[86];
    if (rr_mm > 0) dr_m = rr_mm / 1000.f;
    if (dr_m == 0.f && num_bins > 0) dr_m = acoustic_range_m / float(num_bins);

    // Payload check
    const size_t header = 256;
    const size_t need = size_t(num_beams) * size_t(num_bins);
    if (dat.size() < header + need)
      throw std::runtime_error("83B: truncated payload");

    // Beam-major -> Range-major transpose
    const uint8_t* p = b + header;
    P83B out;
    out.num_beams = num_beams;
    out.num_bins = num_bins;
    out.sector_deg = sector_deg;
    out.start_angle_deg = start_angle_deg;
    out.angle_increment_deg = angle_increment_deg;
    out.frequency_khz = frequency_khz;
    out.sound_velocity_mps = sv_mps;
    out.dr_m = dr_m;
    out.range_major_layout = true;
    out.amplitudes.resize(need);

    for (uint16_t beam = 0; beam < num_beams; ++beam) {
      const size_t beam_off = size_t(beam) * num_bins;
      for (uint16_t r = 0; r < num_bins; ++r) {
        out.amplitudes[size_t(r) * num_beams + beam] = p[beam_off + r];
      }
    }

    return out;
  }
};

}  // namespace deltat
