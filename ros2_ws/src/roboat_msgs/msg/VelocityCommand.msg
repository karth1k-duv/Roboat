# Body-frame request to Pilot, stamped by the command producer.
# Positive surge is forward. Positive yaw rate is CCW (port turn).
std_msgs/Header header
string run_id
string source
uint64 sequence
bool valid
string revision
float64 surge_mps
float64 yaw_rate_rps
