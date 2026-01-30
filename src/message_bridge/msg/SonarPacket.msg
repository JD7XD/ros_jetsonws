# SonarPacket.msg - one return packet from the head (e.g. packet 0..7 or 0..15)
std_msgs/Header header

# the ASCII signature, e.g. ['I','U','X'] or ['I','V','X']
uint8[3] signature

uint8 head_id
uint8 serial_status
uint8 packet_number
uint8 firmware_version
uint8 range
uint16 data_bytes

uint8 external_trigger_status

# PRH converted fields (if available); otherwise zero
float32 pitch_deg
float32 roll_deg
float32 heading_deg

uint32 timer_ticks

uint8 run_mode
uint8 gain
uint16 agc_range
uint16 agc_max

uint8[3] reserved

# raw echo bytes for this packet (variable length, typically 1000)
uint8[] echo_data
