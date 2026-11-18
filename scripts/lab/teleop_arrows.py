#!/usr/bin/env python3
"""Arrow-key teleop for the Clearpath Ridgeback, ROS 2 Jazzy (CENTAURUS, Autumn 2026), v2.2 17 Nov 2026.

Two ways to drive:
  HOLD   - the robot moves only while a key is held down (dead-man).
  CRUISE - tap the same motion key twice quickly: the robot keeps moving
           without holding the key, until ANY key is pressed, or until
           cruise_max_s seconds have passed (then it stops by itself).

Run it on the Ridgeback onboard PC over SSH (recommended) or in the VM.

Safety (Operation & Safety Guidelines, Specification SR-3/SR-4, repo CLAUDE.md section 2):
  - settings above the limits (0.1 m/s, 0.1 rad/s, cruise time) are REFUSED with a
    reason and the node does not start; they are never clipped silently;
  - MAX_TURN = 0.1 rad/s is valid for the base WITHOUT the arm. With the arm mounted,
    SR-3 (V1.4) limits the outermost point of the extended arm to 0.1 m/s during
    rotation, so MAX_TURN must be recomputed (0.1 / outer radius) before use;
  - the physical emergency stop is always the primary brake;
  - after an emergency stop, press Space before releasing the button, so the
    robot cannot restart on its own (the script also does this by itself if
    the estop_topic parameter is set).

Usage:
  python3 teleop_arrows.py --ros-args -p cmd_vel_topic:=/<ns>/cmd_vel
"""
import os
import select
import signal
import sys
import termios
import time
import tty

# ---------------------------------------------------------------------------
# Settings. The robot namespace <ns> is read in Test #4.1/4.3; it can be set
# here once or passed as ROS parameters on the command line.
# ---------------------------------------------------------------------------
CMD_VEL_TOPIC = "/r100_XXXX/cmd_vel"   # velocity input of the base (Test #4.3)
STAMPED = True                         # True: TwistStamped, False: Twist (Test #4.3)
FRAME_ID = "base_link"                 # header.frame_id when STAMPED (R100-0135: base_link, Test #4.3)
ESTOP_TOPIC = ""                       # optional std_msgs/Bool, True = e-stop engaged (Test #4.5)

SPEED = 0.05             # m/s, default linear speed
TURN_SPEED = 0.1         # rad/s, default turn speed
MAX_SPEED = 0.1          # m/s hard cap (guidelines), never exceeded
MAX_TURN = 0.1           # rad/s hard cap (team choice), never exceeded

KEY_TIMEOUT = 0.6        # s without a key event before HOLD stops
DOUBLE_TAP_WINDOW = 0.4  # s: max time between the two taps of a double tap
REPEAT_GAP = 0.12        # s: an event this soon after the 2nd tap means the key is held
CRUISE_MAX_S = 5.0       # s: cruise stops by itself after this time
# Hard limit for cruise_max_s: the measured safety box is 3.36 x 1.74 m (Test #4),
# so from its centre the robot has 0.87 m sideways; 8 s at 0.1 m/s = 0.8 m.
CRUISE_LIMIT_S = 8.0
# The Ridgeback wheel controller resets its command after reference_timeout = 0.1 s
# (read on R100-0135, 17 Nov 2026). At 10 Hz the margin is zero; 20 Hz keeps every
# measured interval below 0.065 s over Wi-Fi (Test #4, attempts 15-16).
RATE_HZ = 20
# header.stamp: False leaves it at zero, so the robot uses its own receive time, as in
# all Test #4 commands. True stamps with this computer's clock: only with synced clocks,
# because the controller may judge the command age from the stamp.
STAMP_NOW = False
# Only the key help is printed by default; show_status:=true prints one line per change.
SHOW_STATUS = False

# Key sequence -> (label, linear.x sign, linear.y sign, angular.z sign)
# Arrows in normal and application mode; Shift+arrow (xterm "1;2" modifier).
KEYS = {
    "\x1b[1;2C": ("TURN CW", 0, 0, -1),
    "\x1b[1;2D": ("TURN CCW", 0, 0, 1),
    "\x1b[A": ("FORWARD", 1, 0, 0),
    "\x1bOA": ("FORWARD", 1, 0, 0),
    "\x1b[B": ("BACKWARD", -1, 0, 0),
    "\x1bOB": ("BACKWARD", -1, 0, 0),
    "\x1b[D": ("LEFT", 0, 1, 0),
    "\x1bOD": ("LEFT", 0, 1, 0),
    "\x1b[C": ("RIGHT", 0, -1, 0),
    "\x1bOC": ("RIGHT", 0, -1, 0),
    "d": ("TURN CW", 0, 0, -1),
    "a": ("TURN CCW", 0, 0, 1),
    " ": ("STOP", 0, 0, 0),
    "q": ("QUIT", 0, 0, 0),
}
# Longest sequences first, so "\x1b[1;2C" is not read as "\x1b[C"
_ORDERED_KEYS = sorted(KEYS, key=len, reverse=True)


def parse_keys(data):
    """Split a raw input buffer into the list of known keys, in order."""
    keys, i = [], 0
    while i < len(data):
        for seq in _ORDERED_KEYS:
            if data.startswith(seq, i):
                keys.append(seq)
                i += len(seq)
                break
        else:
            i += 1  # unknown byte: skip
    return keys


def limit_violations(speed, turn_speed, cruise_max_s):
    """Return the reasons why the settings must be refused (empty list = accepted)."""
    reasons = []
    if not 0.0 < speed <= MAX_SPEED:
        reasons.append("speed %.3f m/s is outside (0, %.2f] m/s (SR-3)" % (speed, MAX_SPEED))
    if not 0.0 < turn_speed <= MAX_TURN:
        reasons.append("turn_speed %.3f rad/s is outside (0, %.2f] rad/s" % (turn_speed, MAX_TURN))
    if not 0.0 < cruise_max_s <= CRUISE_LIMIT_S:
        reasons.append("cruise_max_s %.1f s is outside (0, %.1f] s (safety box)"
                       % (cruise_max_s, CRUISE_LIMIT_S))
    return reasons


class TeleopLogic:
    """Key handling and HOLD/CRUISE state machine, independent of ROS.

    Times are passed in (seconds, monotonic), so the logic can be tested
    without a robot or a keyboard. Settings above the limits raise ValueError
    with the reason; they are never clipped.
    """

    def __init__(self, speed, turn_speed, cruise_max_s):
        reasons = limit_violations(speed, turn_speed, cruise_max_s)
        if reasons:
            raise ValueError("; ".join(reasons))
        self.speed = speed
        self.turn_speed = turn_speed
        self.cruise_max_s = cruise_max_s
        self.mode = "STOPPED"          # STOPPED, HOLD or CRUISE
        self.label = "STOPPED"
        self.cmd = (0.0, 0.0, 0.0)
        self.last_event = 0.0          # last event of the active motion key
        self.cruise_start = 0.0
        self.message = ""
        # double-tap tracking
        self.tap_key = None
        self.tap_count = 0
        self.tap_last = 0.0
        self.tap_held = False
        self.pending_latch = None      # time of the 2nd tap, waiting for REPEAT_GAP
        # after a cruise is cancelled, ignore motion keys until they are released
        self.blocked = False
        self.last_any_event = 0.0
        self.estop = False

    # -- helpers ----------------------------------------------------------
    def _velocity(self, key):
        _, sx, sy, sz = KEYS[key]
        return (sx * self.speed, sy * self.speed, sz * self.turn_speed)

    def _stop(self, message=""):
        self.mode, self.label, self.cmd = "STOPPED", "STOPPED", (0.0, 0.0, 0.0)
        self.pending_latch = None
        self.tap_key, self.tap_count, self.tap_held = None, 0, False
        if message:
            self.message = message

    def set_estop(self, engaged):
        """E-stop state from the robot. While engaged, no motion key is accepted,
        so nothing is pending when the button is released (SR-4)."""
        if engaged and not self.estop:
            self._stop("e-stop engaged: motion keys ignored")
        elif not engaged and self.estop:
            self.message = "e-stop released: press a key to move"
        self.estop = engaged

    # -- events -----------------------------------------------------------
    def on_key(self, key, t):
        """Handle one key event. Returns False when the user asked to quit."""
        name = KEYS[key][0]
        self.last_any_event = t
        if name == "QUIT":
            self._stop()
            return False
        if self.mode == "CRUISE":
            # Any key ends cruise; the key itself does not start a new motion
            self._stop("cruise stopped by key")
            self.blocked = True
            return True
        if name == "STOP":
            self._stop("stopped")
            return True
        if self.blocked or self.estop:
            return True

        # Motion key: HOLD behaviour (dead-man)
        if self.mode != "HOLD" or self.label != name:
            self.mode, self.label, self.cmd = "HOLD", name, self._velocity(key)
            self.message = ""
        self.last_event = t

        # Double-tap detection
        gap = t - self.tap_last
        if key != self.tap_key or gap > DOUBLE_TAP_WINDOW:
            # new sequence
            self.tap_key, self.tap_count, self.tap_held = key, 1, False
            self.pending_latch = None
        elif self.tap_held:
            pass  # key is being held: never latch
        elif self.tap_count == 1:
            self.tap_count = 2
            self.pending_latch = t  # latch if nothing follows within REPEAT_GAP
        elif self.pending_latch is not None and gap < REPEAT_GAP:
            # third event right after the second: auto-repeat of a held key
            self.tap_held = True
            self.pending_latch = None
        self.tap_last = t
        return True

    def tick(self, t):
        """Advance timers. Returns (mode, label, (vx, vy, wz), cruise_left_s)."""
        if self.blocked and t - self.last_any_event > KEY_TIMEOUT:
            self.blocked = False
        if self.mode == "HOLD":
            if self.pending_latch is not None and t - self.pending_latch >= REPEAT_GAP:
                self.mode = "CRUISE"
                self.cruise_start = t
                self.pending_latch = None
                self.message = "cruise: any key stops it (max %.0f s)" % self.cruise_max_s
            elif t - self.last_event > KEY_TIMEOUT:
                self._stop()
        if self.mode == "CRUISE" and t - self.cruise_start >= self.cruise_max_s:
            self._stop("cruise time limit reached (%.0f s)" % self.cruise_max_s)
        left = self.cruise_max_s - (t - self.cruise_start) if self.mode == "CRUISE" else 0.0
        return self.mode, self.label, self.cmd, max(left, 0.0)


def status_line(mode, label, cmd, message=""):
    """One status line, shorter than 80 characters so it never wraps."""
    vx, vy, wz = cmd
    line = "%-7s %-9s x=%+.2f y=%+.2f wz=%+.2f" % (mode, label, vx, vy, wz)
    if message:
        line += "  " + message
    return line[:79]


HELP = """
Ridgeback teleop, ROS 2  (linear %.2f m/s, turn %.2f rad/s)  ->  %s
  Up / Down            : forward / backward
  Left / Right         : strafe left / right
  Shift+Right  or  d   : turn clockwise
  Shift+Left   or  a   : turn counter-clockwise
  HOLD a key           : moves while held, stops when released
  TAP a key TWICE      : CRUISE, keeps moving; ANY key stops it (max %.0f s)
  Space                : stop
  q / Ctrl+C           : stop and quit
The physical emergency stop is always the primary brake.
"""


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TwistStamped
    from std_msgs.msg import Bool

    # Without rclpy's own SIGINT handler, Ctrl+C raises KeyboardInterrupt and the ROS
    # context stays valid, so the final zero commands can still be published.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):  # older rclpy without signal_handler_options
        rclpy.init(args=sys.argv)
    node = rclpy.create_node("teleop_arrows")
    topic = node.declare_parameter("cmd_vel_topic", CMD_VEL_TOPIC).value
    stamped = node.declare_parameter("stamped", STAMPED).value
    frame_id = node.declare_parameter("frame_id", FRAME_ID).value
    estop_topic = node.declare_parameter("estop_topic", ESTOP_TOPIC).value
    speed = node.declare_parameter("speed", SPEED).value
    turn_speed = node.declare_parameter("turn_speed", TURN_SPEED).value
    cruise_max_s = node.declare_parameter("cruise_max_s", CRUISE_MAX_S).value
    stamp_now = node.declare_parameter("stamp_now", STAMP_NOW).value
    show_status = node.declare_parameter("show_status", SHOW_STATUS).value

    if "XXXX" in topic or (stamped and "XXXX" in frame_id):
        print("Set the robot namespace first: edit CMD_VEL_TOPIC / FRAME_ID at the top of "
              "this file, or pass -p cmd_vel_topic:=... -p frame_id:=...")
        node.destroy_node()
        rclpy.shutdown()
        return

    try:
        logic = TeleopLogic(float(speed), float(turn_speed), float(cruise_max_s))
    except ValueError as err:
        print("Refused, nothing was published: %s" % err)
        node.destroy_node()
        rclpy.shutdown()
        return
    msg_type = TwistStamped if stamped else Twist
    pub = node.create_publisher(msg_type, topic, 1)

    def make_msg(vx, vy, wz):
        if stamped:
            msg = TwistStamped()
            if stamp_now:
                msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = frame_id
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x, twist.linear.y, twist.angular.z = float(vx), float(vy), float(wz)
        return msg

    def publish_zero(times=3):
        try:
            for _ in range(times):
                pub.publish(make_msg(0.0, 0.0, 0.0))
                time.sleep(0.05)
        except Exception as err:  # e.g. ROS context already shut down
            print("\nCould not publish the final stop (%s). The base still stops by itself: "
                  "wheel controller reference_timeout 0.1 s, twist_mux timeout 0.5 s."
                  % type(err).__name__)

    if estop_topic:
        def on_estop(msg):
            logic.set_estop(bool(msg.data))
        # The robot publishes the e-stop state best effort (repo CLAUDE.md, real Ridgeback
        # table); a reliable subscriber would receive nothing.
        node.create_subscription(Bool, estop_topic, on_estop, qos_profile_sensor_data)

    # Wait for the base to subscribe, as in the ROS 1 version
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("No subscriber on %s: check the topic name, ROS_DOMAIN_ID and RMW "
              "(Test #4.3). Aborting." % topic)
        node.destroy_node()
        rclpy.shutdown()
        return

    hang_up = {"flag": False}
    signal.signal(signal.SIGHUP, lambda s, f: hang_up.update(flag=True))

    print(HELP % (logic.speed, logic.turn_speed, topic, logic.cruise_max_s))
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)  # cbreak (not raw) so Ctrl+C still raises KeyboardInterrupt
    period = 1.0 / RATE_HZ
    last_line = None
    try:
        running = True
        while running and not hang_up["flag"] and rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], period)
            now = time.monotonic()
            if ready:
                data = os.read(fd, 1024).decode(errors="ignore")
                if data == "":
                    break  # terminal closed
                for key in parse_keys(data):
                    if not logic.on_key(key, now):
                        running = False
                        break
            rclpy.spin_once(node, timeout_sec=0)
            mode, label, cmd, _left = logic.tick(time.monotonic())
            pub.publish(make_msg(*cmd))
            # Print only when something changes: one line per event, no stream.
            if show_status:
                line = status_line(mode, label, cmd, logic.message)
                if line != last_line:
                    print(line, flush=True)
                    last_line = line
    except KeyboardInterrupt:
        pass
    finally:
        publish_zero()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        if show_status:
            print("Stopped.")
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
