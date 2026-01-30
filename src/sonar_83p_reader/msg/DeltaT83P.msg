# deltat_ros/msg/DeltaT83P.msg
std_msgs/Header header
 
# Meta copied from 83P header (degrees/meters)
uint16 num_beams
float32 sector_deg          # Bytes 74-75
float32 start_angle_deg     # Bytes 76-77 (decoded per spec)
float32 angle_increment_deg # Byte 78 / 100
float32 acoustic_range_m    # Bytes 79-80
float32 frequency_khz       # Bytes 81-82
float32 sound_velocity_mps  # Bytes 83-84 (fallback 1500.0 if V=0)
float32 range_resolution_mm # Bytes 85-86
uint8   sample_rate_mode    # Byte 122: 0 std (0..499), 1 high (0..4999)
bool    intensities_included # Byte 117 == 1
 
# Raw “profile point” samples per beam (indexes into range bins)
# Convert to meters with:
#   r_m[i] = range_samples[i] * (range_resolution_mm / 1000.0) * (sound_velocity_mps / 1500.0)
uint16[] range_samples
 
# Optional per-beam intensities (valid only if intensities_included)
uint16[] intensities
