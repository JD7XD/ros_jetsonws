# SonarEcho.msg - assembled full echo from multiple packets (all packets aggregated)
std_msgs/Header header

uint8 head_id
uint8 range
uint8 data_points   # 8 or 16
uint8 frequency

uint32 total_bytes  # total assembled bytes (e.g. 8000 or 16000)

float32 nadir_offset_deg

# full assembled echo data
uint8[] echo_data
uint16 agc_bin 