# Frame origin is the top-deck center. Starboard is negative ROS body Y.
# Stamp is the oldest contributing image, or publication time when invalid.
std_msgs/Header header
string run_id
string source
uint64 sequence
bool valid
string revision
roboat_msgs/BuoyDetection[] buoys
