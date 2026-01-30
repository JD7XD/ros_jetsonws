# DeltaT83B.msg
std_msgs/Header header

uint16 num_beams
uint16 num_bins
float32 sector_deg
float32 start_angle_deg
float32 angle_increment_deg
float32 frequency_khz
float32 sound_velocity_mps
float32 range_resolution_m   # dr (meters per bin), r0 assumed 0
bool    range_major_layout   # true => [range][beam] contiguous

uint8[] amplitudes           # size = num_beams * num_bins
