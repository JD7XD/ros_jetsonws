# Header for timestamp and frame
std_msgs/Header header

# Geometry info
float32 range_max_m
float32 fov_rad
uint32 beam_count
uint32 range_bins
uint32 data_points_mode

# Array of detected obstacles
SonarObstacle[] obstacles
