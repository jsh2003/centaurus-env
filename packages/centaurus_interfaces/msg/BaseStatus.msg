# BaseStatus — base_interface -> all. SD5.3, FR-4, SR-5.
# Topic: /centaurus/base/status (config key centaurus.base_status_topic), reliable, depth 10, >= 2 Hz.
std_msgs/Header header            # stamp = time of the pose sample; frame_id = frame of x/y/yaw (odometry frame)
bool moving                       # true while a MoveBase goal is active and non-zero velocity is commanded
bool estop                        # true if the e-stop input reports active (real robot: platform/emergency_stop)
bool watchdog_tripped             # true if the watchdog stopped the base (stale odometry, missing heartbeat, e-stop)
float64 x                         # latest base x [m] from PoseSource in header.frame_id
float64 y                         # latest base y [m] from PoseSource in header.frame_id
float64 yaw                       # latest base heading [rad] in header.frame_id, wrapped to (-pi, pi]
