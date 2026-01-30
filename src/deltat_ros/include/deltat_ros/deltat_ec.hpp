#pragma once
#include <array>
#include <cstdint>

namespace deltat::ec {

enum class RangeCode : uint8_t {
  R5m = 2,
  R10m = 3,
  R20m = 4,
  R30m = 5,
  R40m = 6,
  R50m = 7,
  R60m = 8,
  R80m = 9,
  R100m = 10,
  R150m = 11,
  R200m = 12,
  R250m = 13,
  R300m = 14
};
enum class SectorSize : uint8_t { DEG30 = 0, DEG60 = 1, DEG90 = 2, DEG120 = 3 };
enum class Beamwidth : uint8_t {
  WIDE = 0,
  NORMAL = 1,
  NARROW = 2,
  NARROW_MIXED = 3
};
enum class NumBeamsSel : uint8_t { B480 = 0, B240 = 1, B120 = 2 };
enum class Mode : uint8_t {
  Sector = 0,
  Linear = 1,
  Perspective = 2,
  Profile = 3,
  Beamtest = 4
};
enum class OutputSel : uint8_t { O83P = 0, O83B = 1, O83F = 2 };
enum class ProfileFilter : uint8_t {
  FirstReturn = 0,
  MaximumReturn = 1,
  BottomFollowing = 2
};

struct EC {
  std::array<uint8_t, 256> bytes{};
  EC() {
    bytes.fill(0);
    bytes[0] = 'E';
    bytes[1] = 'C';
  }
  EC& external_control(bool on) {
    on ? bytes[3] |= 0x01 : bytes[3] &= ~uint8_t(0x01);
    return *this;
  }
  EC& receive_only(bool on) {
    on ? bytes[4] |= 0x01 : bytes[4] &= ~uint8_t(0x01);
    return *this;
  }
  EC& plotting_enabled(bool on) {
    !on ? bytes[4] |= 0x02 : bytes[4] &= ~uint8_t(0x02);
    return *this;
  }

  EC& range(RangeCode r) {
    bytes[7] = static_cast<uint8_t>(r);
    return *this;
  }
  EC& gain_db(uint8_t db) {
    bytes[8] = db;
    return *this;
  }
  EC& display_gain_pct(uint8_t p) {
    bytes[9] = p;
    return *this;
  }
  EC& gain_eq(bool on) {
    bytes[10] = on ? 1 : 0;
    return *this;
  }

  EC& sector(SectorSize s) {
    bytes[11] = static_cast<uint8_t>(s);
    return *this;
  }
  EC& beamwidth(Beamwidth b) {
    bytes[12] = static_cast<uint8_t>(b);
    return *this;
  }
  EC& num_beams(NumBeamsSel n) {
    bytes[13] = static_cast<uint8_t>(n);
    return *this;
  }
  EC& averaging(uint8_t shots) {
    bytes[14] = shots;
    return *this;
  }
  EC& persistence_sec(uint16_t sec) {
    bytes[15] = sec >> 8;
    bytes[16] = sec & 0xFF;
    return *this;
  }

  EC& sound_velocity_mps(float sv) {
    uint16_t dmps = static_cast<uint16_t>(sv * 10.f + 0.5f);
    bytes[17] = dmps >> 8;
    bytes[18] = dmps & 0xFF;
    return *this;
  }
  EC& mode(Mode m) {
    bytes[19] = static_cast<uint8_t>(m);
    return *this;
  }

  EC& output(OutputSel o) {
    bytes[20] = static_cast<uint8_t>(o);
    return *this;
  }
  EC& profile_enable(bool on) {
    bytes[21] = on ? 1 : 0;
    return *this;
  }
  EC& profile_min_range_m(uint8_t m) {
    bytes[22] = m;
    return *this;
  }
  EC& profile_min_level_pct(uint8_t p) {
    bytes[23] = p;
    return *this;
  }
  EC& profile_tilt_code(uint8_t c) {
    bytes[25] = c;
    return *this;
  }
  EC& roll_correction(bool on) {
    bytes[26] = on ? 1 : 0;
    return *this;
  }
  EC& units_meters() {
    bytes[27] = 0;
    return *this;
  }
  EC& profile_filter(ProfileFilter f) {
    bytes[34] = static_cast<uint8_t>(f);
    return *this;
  }
  
  EC& intensity(uint8_t v) {
  bytes[58] = v;
  return *this;
}

  // Presets
  static EC preset_83P(RangeCode r, float sv_mps, SectorSize sec,
                       NumBeamsSel nb, ProfileFilter filt,
                       uint8_t min_lvl_pct = 30, uint8_t min_rng_m = 0) {
    EC e;
    return e.external_control(true)
        .receive_only(false)
        .plotting_enabled(true)
        .units_meters()
        .mode(Mode::Profile)
        .output(OutputSel::O83P)
        .profile_enable(true)
        .profile_filter(filt)
        .profile_min_level_pct(min_lvl_pct)
        .profile_min_range_m(min_rng_m)
        .sector(sec)
        .num_beams(nb)
        .range(r)
        .sound_velocity_mps(sv_mps)
        .intensity(1);
  }

  static EC preset_83B(RangeCode r, float sv_mps) {
    // 83B requires: sector 120°, 120 beams (spec note)
    EC e;
    return e.external_control(true)
        .receive_only(false)
        .plotting_enabled(true)
        .units_meters()
        .mode(Mode::Sector)
        .output(OutputSel::O83B)
        .profile_enable(false)
        .sector(SectorSize::DEG120)
        .num_beams(NumBeamsSel::B120)
        .range(r)
        .sound_velocity_mps(sv_mps)
        .intensity(1);
  }

  const std::array<uint8_t, 256>& build() const { return bytes; }
};

}  // namespace deltat::ec
