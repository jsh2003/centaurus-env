# ArmStatus — arm_interface -> all (task_server, base_interface). SD5.2, SR-6.
# Topic: /centaurus/arm/status (config key centaurus.arm_status_topic), reliable, depth 10, >= 2 Hz.
std_msgs/Header header            # stamp = time of the joint state used for the evaluation
bool in_transport_posture         # true if every joint is within arm.transport_tolerance_rad of the 'transport' named pose
bool moving                       # true while a trajectory goal is active
string last_error                 # last refusal/failure reason of arm_interface; empty if none
