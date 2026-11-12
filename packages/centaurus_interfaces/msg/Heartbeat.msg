# Heartbeat — task_server -> base_interface. SD5.5, SR-5 (connection-loss stop).
# Topic: /centaurus/heartbeat (config key centaurus.heartbeat_topic), 10 Hz, best effort, depth 1.
# base_interface stops the base when no heartbeat arrived for base.heartbeat_timeout_s.
std_msgs/Header header            # stamp = send time on the task_server host (only arrival time is evaluated; clocks may differ)
uint32 seq                        # increasing counter, wraps at 2^32; lets the receiver detect gaps
