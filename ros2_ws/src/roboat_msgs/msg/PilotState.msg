std_msgs/Header header
string run_id
string source
uint64 sequence
bool valid
string revision
string mode
bool armed
bool lease_active
bool heartbeat_ok
bool stop_latched
string drive_source
string reason
# Thrust the motors are applying, per side: Minn Kota plus U92 PWM, each clamped to [-255, 255],
# [left, right]. applied_capture_seconds is the Unix wall time of that motor feedback, or 0 when
# Pilot has none. Estimators use it in place of the commanded thrust when it is fresh.
int16[2] applied_pwm
float64 applied_capture_seconds
