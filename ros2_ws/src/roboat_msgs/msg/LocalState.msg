# Planar state in the dock-local frame. Y is port, yaw is CCW from +X.
# Row-major covariance order: x_m, y_m, yaw_rad, surge_mps, gyro_bias_rps.
std_msgs/Header header
string run_id
string source
uint64 sequence
bool valid
string revision
float64 x_m
float64 y_m
float64 yaw_rad
float64 surge_mps
float64 gyro_bias_rps
float64[25] covariance
