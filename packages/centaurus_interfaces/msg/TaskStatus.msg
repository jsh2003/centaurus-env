# TaskStatus — task_server -> all. SD5.5, FR-8 (>= 1 Hz, planned 2 Hz in every state).
# Topic: /centaurus/task_status (config key centaurus.task_status_topic), reliable, depth 10.
std_msgs/Header header            # stamp = publication time; frame_id unused (empty)
string state                      # one of IDLE|VALIDATE|ARM_TRANSPORT|BASE_MOVE|ARM_REACH|DONE|FAILED|STOP (CLAUDE.md §5 state machine)
string step                       # human-readable current step, e.g. 'arm: moving to transport posture'
string task_id                    # goal UUID of the active/last ExecuteTask goal as hex string; empty if none
string message                    # last reason/event text, e.g. failure or stop reason
bool reset_required               # true after STOP until an operator calls /centaurus/reset (SR-4)
