#!/usr/bin/env python3
# Copyright 2026 CENTAURUS team, ENIT Tarbes (EPS Autumn 2026)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
One-run verification of the open software requirements on R100-0135 or in the Digital Twin.

Owner role: requirements lead for the technical closure (Hof), 2 Dec 2026.

Start it through the session script, which sets the ROS environment:
    scripts/session/centaurus.sh verify robot [--trials 10] [--resume DIR] [--from STAGE]
    scripts/session/centaurus.sh verify sim   [...]          (Digital Twin first, VR-1)
    python3 scripts/session/verify_requirements.py --list    (stages, no ROS needed)

What it does:
    Runs the stages below in order. Every stage writes its evidence into one results directory
    (~/centaurus-session-logs/verify_<target>_<date>/) and summary.json is saved after each
    stage, so a stopped run continues with --resume DIR (and --from STAGE). When a stage fails,
    the script stops and asks: retry, continue (record the failure) or abort. Fixing a failure
    is done with the requirements lead, then the stage is run again.

    Every stage that moves the robot first shows what will move and needs a typed "yes"
    (CLAUDE.md §2: nothing moves without a human starting it). The e-stop check stays at the
    start ('centaurus.sh start robot') and the end (stage estop_end) of the session (SR-1).

Stages (requirement in brackets; * = moves the robot):
    preflight         same commit on robot and laptop (FR-2), our nodes and the laptop heartbeat
                      running, Kinova link 0 % loss and both arm controllers active, robot on
                      blocks, roles recorded (SR-1), arm in transport
    access            laptop sudo for iptables (R7a); temporary robot sudo rule that allows only
                      'systemctl stop|start clearpath-manipulators' (R7b), removed in cleanup
    sr3_refusal       10 MoveArm goals of 5 s refused; configured and hard limits read back (SR-3)
    fr3_unreachable   10 unreachable targets refused with a reason before anything moves (FR-3)
    fr8_status_rate   TaskStatus >= 1 Hz and no gap > 1 s over 60 s in IDLE (FR-8)
  * fr8_cancel        test_cancel, 10 trials: both stop within 1 s, STOP + reset (FR-8, SR-4)
  * fr7_tasks         test_task, 10 coordinated tasks; arrival checked in arm_interface (FR-7,
                      FR-5)
  * sr6_interlock     one task, then a MoveBase with the arm out of transport is refused (SR-6)
  * sr5_r7a           10 x laptop link cut during BASE_MOVE (iptables on the laptop) (SR-5)
  * sr5_r7b           10 x Kinova driver stopped during BASE_MOVE (SR-5)
  * sr5_r7c           10 x task_server killed during BASE_MOVE, then 'restart robot' (SR-5)
  * sr5_r7d           10 x base_interface killed during BASE_MOVE, then 'restart robot' (SR-5)
  * nfr2_soak         test_soak 30 min on the robot, with ping logs of both links (NFR-2, NFR-3)
    sr3_webapp        Kortex Web App speed limits checked by the operator and recorded (SR-3)
    estop_end         e-stop check at the end of the session (SR-1, SR-4)
    cleanup           robot sudo rule removed and checked, laptop iptables clean, our launch logs
                      and the journals of clearpath-robot / clearpath-manipulators since the start
                      of the run collected, all robot data copied, summary.md per requirement

    In the Digital Twin (--target sim) R7a pauses the operator heartbeat node and R7b pauses
    arm_interface (ArmStatus goes silent like on a lost Kinova link); access, sr5_r7c/d,
    sr3_webapp and estop_end are robot-only. Pass rule of a series: VR-2, at least 8 of 10.
    After every R7 trial (once its analysed window has ended) the base drives back to where the
    series started, with one base_only task through task_server, like the test scenarios do.
    NFR-3 (the router network) has no counterpart in the Digital Twin: N/A there.

Called by: the operator, through centaurus.sh verify robot|sim.
Calls: centaurus.sh (restart robot, run robot estop-check), the centaurus_tests scenarios,
    verify_bag.py (on the robot over SSH, or locally), ssh/scp, sudo iptables (laptop),
    rclpy (TaskStatus, ArmStatus, BaseStatus, ExecuteTask, MoveArm, MoveBase, reset).

Units: m, s, deg; times compared across machines are converted with the measured clock offset.

Deliberately NOT done here: no code or configuration change, no deploy (centaurus.sh setup
    robot), no free arm joint goals, nothing for the requirements that need people or documents
    (listed in summary.md: SR-2, MR-1..6, NFR-1, DR-1..3, VR-2 on the floor).
"""

import argparse
import atexit
import csv
import datetime
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import threading
import time

REPO = Path(__file__).resolve().parents[2]
SESSION = REPO / 'scripts' / 'session' / 'centaurus.sh'
BAG_HELPER = REPO / 'scripts' / 'session' / 'verify_bag.py'
LOG_ROOT = Path.home() / 'centaurus-session-logs'
ROBOT = os.environ.get('CENTAURUS_ROBOT', 'robot@192.168.4.2')
ROBOT_HOST = ROBOT.split('@')[-1]
KINOVA_IP = '192.168.131.40'
LAB_WS = Path(os.environ.get('CENTAURUS_LAB_WS', str(Path.home() / 'centaurus_lab_ws')))
COMMIT_MARKER = '.centaurus_commit'
SUDOERS_FILE = '/etc/sudoers.d/centaurus-r7b'
ROBOT_ENV = ('source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash && '
             'source ~/centaurus_ws/install/setup.bash && export ROS_DOMAIN_ID=0 '
             'RMW_IMPLEMENTATION=rmw_fastrtps_cpp')
LONG_TASK = (2.0, 0.0, 0.6)          # base drives about 1.3 m (13 s at 0.1 m/s): time to act
SHORT_TASK = (1.3, 0.0, 0.6)         # the R4 / R7 task of the lab procedure
UNREACHABLE = (0.865, 0.0, 2.5)      # 2.5 m above the floor: beyond the 0.902 m reach (FR-3)
TRIGGER_AFTER_S = 3.0                # act this long after BASE_MOVE appears
WINDOW_AFTER_CUT_S = 12.0            # analysed window of a trial ends this long after the cut
DRIVE_BACK_TIMEOUT_S = 120.0         # wait limit of the base_only task back to the series start
STOP_LIMIT_S = 1.0                   # SR-5 / FR-8
PASS_FRACTION = 0.8                  # VR-2: at least 80 % of the trials
MOVING = ('ARM_TRANSPORT', 'BASE_MOVE', 'ARM_REACH', 'VALIDATE')
BAG_TOPICS = ('/centaurus/task_status', '/centaurus/operator_heartbeat', '/centaurus/heartbeat',
              '/centaurus/arm/status', '/centaurus/base/status', '{ns}/platform/joint_states',
              '{ns}/platform/odom', '{ns}/platform/odom/filtered', '{ns}/platform/cmd_vel',
              '{ns}/centaurus/cmd_vel', '{ns}/platform/emergency_stop')

STAGES = ['preflight', 'access', 'sr3_refusal', 'fr3_unreachable', 'fr8_status_rate',
          'fr8_cancel', 'fr7_tasks', 'sr6_interlock', 'sr5_r7a', 'sr5_r7b', 'sr5_r7c', 'sr5_r7d',
          'nfr2_soak', 'sr3_webapp', 'estop_end', 'cleanup']
ROBOT_ONLY = {'access', 'sr5_r7c', 'sr5_r7d', 'sr3_webapp', 'estop_end'}
REQUIREMENTS = {
    'preflight': ['FR-2', 'SR-1'], 'access': [], 'sr3_refusal': ['SR-3'],
    'fr3_unreachable': ['FR-3'], 'fr8_status_rate': ['FR-8'], 'fr8_cancel': ['FR-8', 'SR-4'],
    'fr7_tasks': ['FR-7', 'FR-5'], 'sr6_interlock': ['SR-6', 'FR-5'], 'sr5_r7a': ['SR-5'],
    'sr5_r7b': ['SR-5'], 'sr5_r7c': ['SR-5'], 'sr5_r7d': ['SR-5'],
    'nfr2_soak': ['NFR-2', 'NFR-3'], 'sr3_webapp': ['SR-3'], 'estop_end': ['SR-1', 'SR-4'],
    'cleanup': []}
NOT_BY_SCRIPT = [
    ('FR-1', 'Mounted, SR-6 forbids arm and base moving together; evidence is Test #6 '
             '(side by side, 5/5) and the FR-1 individual trials of 26 Nov.'),
    ('FR-6', 'Should: path check off on R100-0135 (park is a contact pose in the model); the '
             'session guard checks the joint path with the Gen3 model instead.'),
    ('SR-2', 'Extended safety guidelines approved by the technical supervisors (signature).'),
    ('MR-1..MR-6', 'Mechanical analyses and inspections (Gielen): documents.'),
    ('NFR-1', 'Set-up from the guide by a team member who did not write it, on two computers.'),
    ('DR-1..DR-3', 'Guides reviewed by a non-author, repository handover, handover package.'),
    ('VR-1', 'Digital Twin run of the same commit before the robot: run this script with '
             '--target sim first and keep its summary.'),
    ('VR-2', 'End effector in a 10 cm sphere, 8/10, measured on the floor: needs SR-2 and the '
             'MR-3 tipping analysis first; not measurable on blocks.'),
]


# --------------------------------------------------------------------------- small helpers
def say(text=''):
    """Print one line immediately."""
    print(text, flush=True)


ASSUME_YES = False  # --assume-yes (Digital Twin only): no operator at the terminal
# requirements a stage covers on the robot but that have no counterpart in the Digital Twin
SIM_NOT_APPLICABLE = {'NFR-3': 'no router network in the Digital Twin: measured on the robot '
                               '(ping logs of both links during the soak)'}


def ask(prompt, choices=None):
    """Ask on the terminal; with choices, repeat until the answer is one of them.

    Without a terminal (end of input) the safe choice is taken: 'a' (abort) or the last one.
    """
    while True:
        try:
            answer = input(prompt).strip()
        except EOFError:
            if choices is None:
                return ''
            answer = 'a' if 'a' in choices else choices[-1]
            say(f'{prompt}{answer}  (no input: safe choice)')
            return answer
        if choices is None or answer in choices:
            return answer
        say(f'  please answer one of: {", ".join(choices)}')


def confirm_motion(text):
    """Return True only on a typed 'yes' after showing what will move (CLAUDE.md §2)."""
    say('')
    say(f'MOTION: {text}')
    if ASSUME_YES:
        say('  --assume-yes (Digital Twin): started without a typed yes')
        return True
    say('  Robot on blocks, zone clear, safety person at the Ridgeback e-stop, checker reads it')
    say('  aloud.')
    return ask('  Type yes to start, anything else skips: ') == 'yes'


def run(cmd, timeout=60, check=False, quiet=False):
    """Run a local shell command; return (rc, combined output)."""
    try:
        p = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=timeout)
        out = (p.stdout + p.stderr).strip()
        rc = p.returncode
    except subprocess.TimeoutExpired:
        rc, out = 124, f'timeout after {timeout} s: {cmd[:80]}'
    if check and rc != 0:
        raise RuntimeError(f'command failed ({rc}): {cmd[:120]}\n{out[-800:]}')
    if not quiet and rc != 0:
        say(f'  ({rc}) {out[-300:]}')
    return rc, out


def run_tty(cmd):
    """Run a local command on the terminal (password prompts, operator interaction)."""
    return subprocess.call(['bash', '-c', cmd])


class Target:
    """Where the robot software runs: R100-0135 over SSH, or the local Digital Twin."""

    def __init__(self, name):
        """Set the namespace, config and command wrappers for 'real' or 'sim'."""
        self.name = name
        self.real = name == 'real'
        self.ns = '/r100_0135' if self.real else '/r100_0000'
        self.offset_s = 0.0
        self.data_dir = None   # results dir on the target (robot) or local
        self.env = ROBOT_ENV   # sim: replaced by 'source <results>/target/ros_env.sh'
        self.config = load_config(name)

    def sh(self, cmd, timeout=60, check=False, quiet=False):
        """Run a command where the robot software runs (SSH on the robot, else locally)."""
        if self.real:
            return run(f'ssh -o BatchMode=yes -o ConnectTimeout=8 {ROBOT} {shlex.quote(cmd)}',
                       timeout=timeout, check=check, quiet=quiet)
        return run(cmd, timeout=timeout, check=check, quiet=quiet)

    def ros(self, cmd, timeout=60, check=False, quiet=False):
        """Run a ROS command where the robot software runs (robot env on the robot)."""
        return self.sh(f'{ROBOT_ENV} && {cmd}' if self.real else cmd, timeout, check, quiet)

    def write_file(self, path, content):
        """Write a text file where the robot software runs."""
        if self.real:
            p = subprocess.run(['ssh', '-o', 'BatchMode=yes', ROBOT, f'cat > {path}'],
                               input=content, text=True, capture_output=True, timeout=30)
            if p.returncode != 0:
                raise RuntimeError(f'could not write {path} on the robot: {p.stderr}')
        else:
            Path(os.path.expanduser(path)).write_text(content)

    def measure_offset(self):
        """Measure target clock - laptop clock [s] (0 for the local sim)."""
        if not self.real:
            self.offset_s = 0.0
            return
        samples = []
        for _ in range(5):
            t_a = time.time()
            rc, out = self.sh('date +%s.%N', timeout=10, quiet=True)
            t_b = time.time()
            if rc == 0:
                samples.append((t_b - t_a, float(out.split()[-1]) - (t_a + t_b) / 2))
        if samples:
            samples.sort()
            self.offset_s = samples[0][1]   # the sample with the shortest round trip
        say(f'  clock offset robot - laptop: {self.offset_s:+.3f} s')

    def now(self):
        """Return the current time on the target clock (unix seconds)."""
        return time.time() + self.offset_s


def relative_pose(origin, pose):
    """
    Return pose (x, y, yaw) in the frame of origin (both planar, same frame).

    Same formula as centaurus_tests.scenarios.client.relative_pose (the scenarios' drive back).
    """
    ox, oy, oyaw = (float(v) for v in origin)
    px, py, pyaw = (float(v) for v in pose)
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = px - ox, py - oy
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(pyaw - oyaw, 2.0 * math.pi)


def row_passed(row):
    """Return whether a scenario CSV row passed (report.py writes the bool as 'True')."""
    return str(row.get('passed', '')).strip().lower() in ('true', 'yes')


def ping_counts(log):
    """Return (sent, received) of a 'ping -D' log: highest icmp_seq and reply count."""
    import re
    seqs = [int(x) for x in re.findall(r'icmp_seq=(\d+)', log)]
    return (max(seqs) if seqs else 0), log.count('bytes from')


def load_config(target):
    """Return the flat parameter dict of common.yaml + <target>.yaml from the repository."""
    import yaml
    merged = {}

    def flat(d, prefix=''):
        for key, value in d.items():
            if isinstance(value, dict):
                flat(value, f'{prefix}{key}.')
            else:
                merged[f'{prefix}{key}'] = value
    cfg_dir = REPO / 'packages' / 'centaurus_bringup' / 'config'
    for name in ('common.yaml', f'{target}.yaml'):
        with open(cfg_dir / name) as f:
            flat(yaml.safe_load(f)['/**']['ros__parameters'])
    return merged


# --------------------------------------------------------------------------- ROS access
class Ros:
    """rclpy node on the laptop: status, actions and the reset service, spun in a thread."""

    def __init__(self, cfg):
        """Create subscriptions and clients from the configured names."""
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor
        from centaurus_interfaces.action import ExecuteTask, MoveArm, MoveBase
        from centaurus_interfaces.msg import ArmStatus, BaseStatus, TaskStatus
        from std_srvs.srv import Trigger
        self._m = {'ExecuteTask': ExecuteTask, 'MoveArm': MoveArm, 'MoveBase': MoveBase,
                   'Trigger': Trigger}
        rclpy.init()
        self.node = rclpy.create_node('centaurus_verify')
        self.cfg = cfg
        self.lock = threading.Lock()
        self.task = None
        self.task_rx = None
        self.task_log = []          # (laptop time, state)
        self.arm = None
        self.arm_rx = None
        self.base = None
        self.base_rx = None
        n = self.node
        n.create_subscription(TaskStatus, cfg['centaurus.task_status_topic'], self._on_task, 10)
        n.create_subscription(ArmStatus, cfg['centaurus.arm_status_topic'], self._on_arm, 10)
        n.create_subscription(BaseStatus, cfg['centaurus.base_status_topic'], self._on_base, 10)
        self.execute = ActionClient(n, ExecuteTask, cfg['centaurus.execute_task_action'])
        self.move_arm = ActionClient(n, MoveArm, cfg['centaurus.move_arm_action'])
        self.move_base = ActionClient(n, MoveBase, cfg['centaurus.move_base_action'])
        self.reset_client = n.create_client(Trigger, cfg['centaurus.reset_service'])
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(n)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()

    def _on_task(self, msg):
        with self.lock:
            self.task, self.task_rx = msg, time.time()
            self.task_log.append((self.task_rx, msg.state))

    def _on_arm(self, msg):
        with self.lock:
            self.arm, self.arm_rx = msg, time.time()

    def _on_base(self, msg):
        with self.lock:
            self.base, self.base_rx = msg, time.time()

    def snapshot(self):
        """Return (TaskStatus, age_s, ArmStatus, age_s, BaseStatus, age_s); age inf if none."""
        now = time.time()
        with self.lock:
            return (self.task, now - self.task_rx if self.task_rx else math.inf,
                    self.arm, now - self.arm_rx if self.arm_rx else math.inf,
                    self.base, now - self.base_rx if self.base_rx else math.inf)

    def wait_for(self, predicate, timeout_s, period_s=0.05):
        """Wait until predicate(snapshot) is true; return True or False on timeout."""
        end = time.time() + timeout_s
        while time.time() < end:
            if predicate(*self.snapshot()):
                return True
            time.sleep(period_s)
        return False

    def wait_future(self, future, timeout_s):
        """Wait for an rclpy future without spinning here; return its result or None."""
        end = time.time() + timeout_s
        while not future.done() and time.time() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def send_task(self, xyz, mode=''):
        """Send an ExecuteTask (tool axis down) and return the goal handle, or None."""
        goal = self._m['ExecuteTask'].Goal()
        goal.target.header.frame_id = self.cfg['centaurus.task_frame_id']
        goal.target.pose.position.x, goal.target.pose.position.y, goal.target.pose.position.z = xyz
        goal.target.pose.orientation.x, goal.target.pose.orientation.w = 1.0, 0.0
        goal.mode = mode
        if not self.execute.wait_for_server(timeout_sec=10.0):
            return None
        return self.wait_future(self.execute.send_goal_async(goal), 10.0)

    def send_base_only(self, x, y, yaw):
        """Send a base_only ExecuteTask (ADR-015) to (x, y, yaw) in the new task frame."""
        goal = self._m['ExecuteTask'].Goal()
        goal.mode = 'base_only'
        goal.target.header.frame_id = self.cfg['centaurus.task_frame_id']
        p, q = goal.target.pose.position, goal.target.pose.orientation
        p.x, p.y, p.z = float(x), float(y), 0.0          # base goal on the floor
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        if not self.execute.wait_for_server(timeout_sec=10.0):
            return None
        return self.wait_future(self.execute.send_goal_async(goal), 10.0)

    def result_of(self, handle, timeout_s):
        """Return the action result message of an accepted goal, or None on timeout."""
        if handle is None or not handle.accepted:
            return None
        res = self.wait_future(handle.get_result_async(), timeout_s)
        return res.result if res is not None else None

    def arm_goal(self, named_pose, duration_s, timeout_s=60.0):
        """Send MoveArm to a named pose and return the result (None if no answer)."""
        goal = self._m['MoveArm'].Goal(named_pose=named_pose, duration_s=float(duration_s))
        if not self.move_arm.wait_for_server(timeout_sec=10.0):
            return None
        handle = self.wait_future(self.move_arm.send_goal_async(goal), 10.0)
        if handle is None:
            return None
        if not handle.accepted:
            return type('R', (), {'success': False, 'reason': 'goal not accepted'})()
        return self.result_of(handle, timeout_s)

    def base_goal_relative(self, dx, timeout_s=30.0):
        """Send MoveBase dx metres forward of the current pose; return the result or None."""
        _, _, _, _, base, age = self.snapshot()
        if base is None or age > 2.0:
            return None
        goal = self._m['MoveBase'].Goal(frame_id=base.header.frame_id,
                                        x=base.x + dx * math.cos(base.yaw),
                                        y=base.y + dx * math.sin(base.yaw), yaw=base.yaw)
        if not self.move_base.wait_for_server(timeout_sec=10.0):
            return None
        handle = self.wait_future(self.move_base.send_goal_async(goal), 10.0)
        if handle is None:
            return None
        if not handle.accepted:
            return type('R', (), {'success': False, 'reason': 'goal not accepted'})()
        return self.result_of(handle, timeout_s)

    def reset(self, timeout_s=15.0):
        """Call the operator reset; return (success, message)."""
        if not self.reset_client.wait_for_service(timeout_sec=timeout_s):
            return False, 'reset service not available'
        res = self.wait_future(self.reset_client.call_async(self._m['Trigger'].Request()),
                               timeout_s)
        return (res.success, res.message) if res is not None else (False, 'no answer')

    def shutdown(self):
        """Stop spinning and shut rclpy down."""
        import rclpy
        rclpy.try_shutdown()            # wakes the spinning executor
        self._thread.join(timeout=5.0)
        self.executor.shutdown(timeout_sec=2.0)
        self.node.destroy_node()


# --------------------------------------------------------------------------- the run
class Verifier:
    """Runs the stages, keeps summary.json, and cleans up on every exit."""

    def __init__(self, args):
        """Prepare the target, the results directory and the cleanup hooks."""
        self.args = args
        self.target = Target(args.target)
        stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H%M')
        self.dir = Path(args.resume) if args.resume else LOG_ROOT / f'verify_{args.target}_{stamp}'
        self.dir.mkdir(parents=True, exist_ok=True)
        self.summary_path = self.dir / 'summary.json'
        self.summary = (json.loads(self.summary_path.read_text())
                        if self.summary_path.exists() else
                        {'target': args.target, 'started': stamp,
                         'started_unix': round(time.time()), 'stages': {}})
        remote = f'~/verify_{self.dir.name}' if self.target.real else str(self.dir / 'target')
        self.target.data_dir = remote
        if not self.target.real:
            # tmux sessions do not inherit this shell's ROS environment: write it to a file
            Path(remote).mkdir(parents=True, exist_ok=True)
            keys = ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH',
                    'LD_LIBRARY_PATH', 'PATH', 'ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION',
                    'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_AUTOMATIC_DISCOVERY_RANGE')
            env = ''.join(f'export {k}={shlex.quote(os.environ[k])}\n'
                          for k in keys if k in os.environ)
            Path(remote, 'ros_env.sh').write_text(env)
            self.target.env = f'source {remote}/ros_env.sh'
        self.ros = None
        self.blocked = False          # laptop iptables block active (R7a, real)
        self.paused = []              # pids paused with SIGSTOP (sim)
        self.sudo_keepalive = None
        atexit.register(self.emergency_cleanup)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    # ---- persistence
    def record(self, stage, status, details):
        """Store one stage result and save summary.json."""
        self.summary['stages'][stage] = {
            'status': status, 'requirements': REQUIREMENTS[stage],
            'time': datetime.datetime.now().isoformat(timespec='seconds'), **details}
        self.summary_path.write_text(json.dumps(self.summary, indent=2, default=str))

    # ---- cleanup that must happen whatever goes wrong
    def emergency_cleanup(self):
        """Lift the laptop network block and resume paused processes."""
        if self.blocked:
            self.unblock_link()
        for pid in self.paused:
            run(f'kill -CONT {pid}', quiet=True)
        self.paused = []

    # ---- main loop
    def stages(self):
        """Return the stage list for this target, honouring --only and --from."""
        names = [s for s in STAGES if self.target.real or s not in ROBOT_ONLY]
        if self.args.only:
            wanted = self.args.only.split(',')
            names = [s for s in names if s in wanted]
        if self.args.start:
            names = names[names.index(self.args.start):]
        return names

    def main(self):
        """Run every stage; ask on failure; write summary.md at the end."""
        say(f'Results: {self.dir}')
        if self.target.real:
            self.target.measure_offset()
        self.target.sh(f'mkdir -p {self.target.data_dir}', quiet=True)
        from rclpy.utilities import ok  # noqa: F401  (fails early without a ROS environment)
        self.ros = Ros(self.target.config)
        time.sleep(2.0)
        try:
            for stage in self.stages():
                done = self.summary['stages'].get(stage, {}).get('status')
                if self.args.resume and done == 'pass' and stage != 'cleanup':
                    say(f'\n== {stage}: passed earlier, skipped (--resume)')
                    continue
                while True:
                    say(f'\n== {stage} ({", ".join(REQUIREMENTS[stage]) or "set-up"})')
                    try:
                        status, details = getattr(self, f'stage_{stage}')()
                    except KeyboardInterrupt:
                        self.emergency_cleanup()
                        status, details = 'fail', {'error': 'interrupted (Ctrl+C)'}
                    except Exception as exc:  # report and let the operator decide
                        self.emergency_cleanup()
                        status, details = 'fail', {'error': f'{type(exc).__name__}: {exc}'}
                    self.record(stage, status, details)
                    say(f'-> {stage}: {status.upper()}  {details.get("verdict", "")}')
                    if status in ('pass', 'skip', 'info'):
                        break
                    if ASSUME_YES:
                        say('   --assume-yes: failure recorded, continuing with the next stage')
                        break
                    answer = ask('   [r]etry, [c]ontinue with the failure recorded, [a]bort: ',
                                 ('r', 'c', 'a'))
                    if answer == 'c':
                        break
                    if answer == 'a':
                        mode = 'robot' if self.target.real else 'sim'
                        say(f'Stopped. Continue later: centaurus.sh verify {mode} '
                            f'--resume {self.dir} --from {stage}')
                        return 1
            self.write_report()
            return 0
        finally:
            self.emergency_cleanup()
            if self.sudo_keepalive:
                self.sudo_keepalive.set()
            if self.ros:
                self.ros.shutdown()

    # ---- shared pieces
    def ready_for_motion(self, need_transport=True):
        """Bring the task to IDLE without reset (reset if needed); check the transport posture."""
        task, task_age, arm, arm_age, base, base_age = self.ros.snapshot()
        if task_age > 3.0:
            return 'no TaskStatus for > 3 s: is task_server running?'
        if task.state in MOVING:
            return f'a task is running ({task.state})'
        if task.reset_required or (base is not None and base.watchdog_tripped):
            ok, message = self.ros.reset()
            say(f'  reset: {ok} {message}')
            time.sleep(1.0)
            task, task_age, arm, arm_age, base, base_age = self.ros.snapshot()
            if task.reset_required:
                return f'reset not accepted: {message}'
        if need_transport and (arm is None or arm_age > 2.0 or not arm.in_transport_posture):
            return 'arm not in transport (or no ArmStatus): bring it to transport first'
        if base is not None and base.estop:
            return 'e-stop pressed'
        return ''

    def bag_start(self, name):
        """Start a bag of the SR-5 topics on the target in its own tmux session."""
        topics = ' '.join(t.format(ns=self.target.ns) for t in BAG_TOPICS)
        out = f'{self.target.data_dir}/{name}'
        env = self.target.env
        self.target.sh('tmux kill-session -t vbag 2>/dev/null; true', quiet=True)
        self.target.sh(f'mkdir -p {self.target.data_dir} && cd {self.target.data_dir} && '
                       f'tmux new-session -d -s vbag "{env} && ros2 bag record -s mcap -o {out} '
                       f'--topics {topics} > {out}.log 2>&1"', check=True)
        time.sleep(4.0)
        return out

    def bag_stop(self):
        """Stop the bag cleanly (Ctrl+C) so it can be read."""
        self.target.sh('tmux send-keys -t vbag C-c 2>/dev/null; sleep 4; '
                       'tmux kill-session -t vbag 2>/dev/null; true', timeout=30, quiet=True)

    def bag_analyse(self, bag, trials):
        """Run verify_bag.py on the target for (name, kind, t0, t1) windows; return its JSON."""
        helper = f'{self.target.data_dir}/verify_bag.py'
        if self.target.real:
            run(f'scp -q -o BatchMode=yes {BAG_HELPER} {ROBOT}:{helper}', check=True)
        else:
            run(f'cp {BAG_HELPER} {helper}', check=True)
        specs = ' '.join(f'--trial {n}:{k}:{t0:.3f}:{t1:.3f}' for n, k, t0, t1 in trials)
        rc, out = self.target.ros(f'python3 {helper} {bag} --ns {self.target.ns} {specs}',
                                  timeout=600)
        if rc != 0:
            raise RuntimeError(f'bag analysis failed: {out[-600:]}')
        return json.loads(out.splitlines()[-1])

    # ---- link cut (R7a)
    def block_link(self):
        """Drop all traffic between the laptop and the robot (laptop iptables)."""
        run(f'sudo -n iptables -I OUTPUT -d {ROBOT_HOST} -j DROP && '
            f'sudo -n iptables -I INPUT -s {ROBOT_HOST} -j DROP', check=True)
        self.blocked = True

    def unblock_link(self):
        """Remove the laptop iptables rules again (repeat until none is left)."""
        for _ in range(5):
            rc1, _ = run(f'sudo -n iptables -D OUTPUT -d {ROBOT_HOST} -j DROP', quiet=True)
            rc2, _ = run(f'sudo -n iptables -D INPUT -s {ROBOT_HOST} -j DROP', quiet=True)
            if rc1 != 0 and rc2 != 0:
                break
        self.blocked = False

    def pause(self, pattern, seconds):
        """Sim: SIGSTOP the processes matching pattern for `seconds`, then SIGCONT them."""
        rc, out = run(f'pgrep -f {shlex.quote(pattern)}', quiet=True)
        pids = [p for p in out.split() if p.isdigit() and int(p) != os.getpid()]
        if not pids:
            raise RuntimeError(f'no process matches {pattern}')
        self.paused = pids
        run('kill -STOP ' + ' '.join(pids), check=True)
        time.sleep(seconds)
        run('kill -CONT ' + ' '.join(pids), quiet=True)
        self.paused = []

    # ---- stages --------------------------------------------------------------------------
    def stage_preflight(self):
        """Stage preflight: see the module docstring."""
        t, details, problems = self.target, {}, []
        rc, head = run(f'git -C {REPO} rev-parse --short HEAD', quiet=True)
        dirty = run(f'git -C {REPO} diff --quiet HEAD -- packages', quiet=True)[0] != 0
        details['repo_commit'] = head + (' (+ local changes in packages/)' if dirty else '')
        if t.real:
            if run(f'ping -c 2 -W 2 -q {ROBOT_HOST}', quiet=True)[0] != 0:
                return 'fail', {'verdict': f'robot {ROBOT_HOST} not reachable'}
            robot_commit = t.sh(f'cat ~/centaurus_ws/{COMMIT_MARKER}', quiet=True)[1]
            laptop_commit = (LAB_WS / COMMIT_MARKER).read_text().strip() \
                if (LAB_WS / COMMIT_MARKER).exists() else '?'
            details.update(robot_commit=robot_commit, laptop_commit=laptop_commit)
            if dirty or not (robot_commit == laptop_commit == head):
                problems.append(f'FR-2: repo {head}, robot {robot_commit}, laptop '
                                f'{laptop_commit}: deploy with centaurus.sh setup robot')
            n = t.sh("pgrep -f 'centaurus_(arm|base|coordinator)/lib/' | wc -l", quiet=True)[1]
            details['robot_nodes'] = n
            if n.strip() != '3':
                problems.append(f'{n.strip()} of 3 nodes on the robot: centaurus.sh start robot')
            if run('tmux has-session -t centaurus-robot', quiet=True)[0] != 0:
                problems.append('laptop heartbeat not running: centaurus.sh start robot')
            loss = t.sh(f"ping -c 20 -i 0.2 -q {KINOVA_IP} | grep -oE '[0-9.]+% packet loss'",
                        quiet=True)[1]
            details['kinova_loss'] = loss
            if not loss.startswith('0%'):
                problems.append(f'Kinova link {loss}: centaurus.sh run robot driver-restart')
            ctl = t.ros('timeout 20 ros2 service call /r100_0135/manipulators/controller_manager/'
                        'list_controllers controller_manager_msgs/srv/ListControllers',
                        timeout=40, quiet=True)[1]
            active = ctl.count("state='active'")
            details['arm_controllers_active'] = active
            if active < 2:
                problems.append(f'{active} of 2 arm controllers active')
            dropin = '/etc/systemd/system/clearpath-manipulators.service.d/wait-for-kinova.conf'
            details['wait_for_kinova_dropin'] = t.sh(
                f'test -f {dropin} && echo installed || echo missing', quiet=True)[1]
        else:
            details['sim_commit'] = head
        if not self.ros.wait_for(lambda task, ta, *_: ta < 2.0, 10.0):
            problems.append('no TaskStatus from task_server')
        if problems:
            return 'fail', {**details, 'verdict': '; '.join(problems)}
        if t.real:
            say('  SR-1 session record: roles (they go into summary.md).')
            details['operator'] = ask('  operator name: ')
            details['safety_person'] = ask('  safety person (only at the e-stop) name: ')
            details['checker'] = ask('  checker name: ')
            if ask('  Robot on blocks, wheels free, zone marked and clear? [y/N] ') != 'y':
                verdict = 'robot not confirmed on blocks (SR-5: first tested lifted)'
                return 'fail', {**details, 'verdict': verdict}
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {**details, 'verdict': problem}
        verdict = 'same commit, links and nodes ready, arm in transport'
        return 'pass', {**details, 'verdict': verdict}

    def stage_access(self):
        """Stage access: see the module docstring."""
        say('  Laptop sudo (for the iptables link cut of R7a): type the LAPTOP password.')
        if run_tty('sudo -v') != 0:
            return 'fail', {'verdict': 'laptop sudo refused'}
        stop_event = threading.Event()

        def keepalive():
            while not stop_event.wait(60):
                run('sudo -n -v', quiet=True)
        threading.Thread(target=keepalive, daemon=True).start()
        self.sudo_keepalive = stop_event
        user = ROBOT.split('@')[0]
        rule = (f'{user} ALL=(root) NOPASSWD: /usr/bin/systemctl stop clearpath-manipulators, '
                f'/usr/bin/systemctl start clearpath-manipulators, '
                f'/usr/bin/rm -f {SUDOERS_FILE}\n')
        say('  Temporary robot sudo rule (approved 2 Dec, removed in cleanup):')
        say(f'    {SUDOERS_FILE}: {rule.strip()}')
        if self.target.sh('sudo -n -l /usr/bin/systemctl stop clearpath-manipulators',
                          quiet=True)[0] != 0:
            if ask('  Install it now? You type the ROBOT password once. [y/N] ') != 'y':
                return 'fail', {'verdict': 'robot sudo rule not installed: R7b cannot run'}
            run(f'ssh -o BatchMode=yes {ROBOT} "cat > /tmp/centaurus-r7b" <<< {shlex.quote(rule)}',
                check=True)
            rc = run_tty(f'ssh -t {ROBOT} "sudo visudo -cf /tmp/centaurus-r7b && sudo install -m '
                         f'0440 -o root -g root /tmp/centaurus-r7b {SUDOERS_FILE} && rm -f '
                         f'/tmp/centaurus-r7b"')
            if rc != 0:
                return 'fail', {'verdict': 'installing the robot sudo rule failed'}
        ok = self.target.sh('sudo -n -l /usr/bin/systemctl stop clearpath-manipulators',
                            quiet=True)[0] == 0
        ipt = run('sudo -n iptables -S OUTPUT', quiet=True)[0] == 0
        if ok and ipt:
            return 'pass', {'verdict': 'laptop iptables and robot driver stop/start available'}
        return 'fail', {'verdict': f'robot rule {ok}, laptop iptables {ipt}'}

    def stage_sr3_refusal(self):
        """Stage sr3_refusal: see the module docstring."""
        c = self.target.config
        results = []
        for i in range(self.args.trials):
            res = self.ros.arm_goal('transport', 5.0, timeout_s=20.0)
            refused = res is not None and not res.success and '8' in res.reason
            results.append({'trial': i + 1, 'refused': refused,
                            'reason': getattr(res, 'reason', 'no answer')})
        limits = {'base.max_linear_speed_mps': c.get('base.max_linear_speed_mps'),
                  'base.max_angular_speed_radps': c.get('base.max_angular_speed_radps'),
                  'arm.min_move_duration_s': c.get('arm.min_move_duration_s')}
        hard = ''
        if self.target.real:
            pattern = r"'linear\.(x|y)\.max_velocity|angular\.z\.max_velocity'"
            hard = self.target.sh(f'grep -E {pattern} /etc/clearpath/robot.yaml', quiet=True)[1]
        n = sum(r['refused'] for r in results)
        ok_limits = (float(limits['base.max_linear_speed_mps']) <= 0.1
                     and float(limits['base.max_angular_speed_radps']) <= 0.0895
                     and float(limits['arm.min_move_duration_s']) >= 8.0)
        status = 'pass' if n == len(results) and ok_limits else 'fail'
        return status, {'verdict': f'{n}/{len(results)} refused; limits {limits}',
                        'trials': results, 'limits': limits, 'robot_yaml_hard_limits': hard}

    def stage_fr3_unreachable(self):
        """Stage fr3_unreachable: see the module docstring."""
        problem = self.ready_for_motion(need_transport=False)
        if problem:
            return 'fail', {'verdict': problem}
        results = []
        for i in range(self.args.trials):
            t_send = time.time()
            handle = self.ros.send_task(UNREACHABLE)
            res = self.ros.result_of(handle, 20.0)
            with self.ros.lock:
                states = [s for t, s in self.ros.task_log if t >= t_send]
            moved = any(s in ('ARM_TRANSPORT', 'BASE_MOVE', 'ARM_REACH') for s in states)
            refused = (handle is not None and (not handle.accepted or
                       (res is not None and not res.success and res.reason)))
            reason = getattr(res, 'reason', '' if handle is None or handle.accepted
                             else 'goal rejected')
            results.append({'trial': i + 1, 'refused': bool(refused), 'moved': moved,
                            'reason': reason})
            self.ready_for_motion(need_transport=False)
        n = sum(r['refused'] and not r['moved'] for r in results)
        moved = any(r['moved'] for r in results)
        status = 'pass' if n >= PASS_FRACTION * len(results) and not moved else 'fail'
        return status, {'verdict': f'{n}/{len(results)} refused without motion', 'trials': results}

    def stage_fr8_status_rate(self):
        """Stage fr8_status_rate: see the module docstring."""
        with self.ros.lock:
            start = len(self.ros.task_log)
        say('  measuring TaskStatus for 60 s ...')
        time.sleep(60.0)
        with self.ros.lock:
            times = [t for t, _ in self.ros.task_log[start:]]
        if len(times) < 2:
            return 'fail', {'verdict': 'no TaskStatus received'}
        rate = (len(times) - 1) / (times[-1] - times[0])
        gap = max(b - a for a, b in zip(times, times[1:]))
        status = 'pass' if rate >= 1.0 and gap <= 1.0 else 'fail'
        return status, {'verdict': f'{rate:.2f} Hz, longest gap {gap:.2f} s (IDLE)',
                        'rate_hz': rate, 'max_gap_s': gap}

    def scenario(self, name, extra, prompts):
        """Run a centaurus_tests scenario on the laptop (sim: locally) with answered prompts."""
        out = self.dir / name
        out.mkdir(exist_ok=True)
        feed = f'yes {shlex.quote(prompts)} | ' if prompts else ''
        cmd = (f'{feed}ros2 run centaurus_tests {name} --target {self.target.name} '
               f'{extra} --results-dir {out} 2>&1 | tee {out}/console.log')
        say(f'  {cmd}')
        rc = run_tty(cmd)
        rows = []
        for path in out.rglob(f'{name}.csv'):
            with open(path) as f:
                rows = list(csv.DictReader(f))
        return rc, rows, out

    def stage_fr8_cancel(self):
        """Stage fr8_cancel: see the module docstring."""
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {'verdict': problem}
        if not confirm_motion(f'test_cancel, {self.args.trials} tasks to (1.3, 0.2, 0.6): the '
                              'base drives about 0.6 m, the arm reaches; each one is cancelled '
                              'while moving'):
            return 'skip', {'verdict': 'not started by the operator'}
        bag = self.bag_start('fr8_cancel')
        t0 = self.target.now()
        rc, rows, out = self.scenario('test_cancel', f'--trials {self.args.trials}', '')
        self.bag_stop()
        n = sum(row_passed(r) for r in rows)
        speeds = self.bag_analyse(bag, [('cancel', 'none', t0, self.target.now())])['trials'][0]
        gap = speeds.get('task_status_max_gap_moving_s')
        status = 'pass' if rows and n == len(rows) and gap is not None and gap <= 1.0 else 'fail'
        return status, {'verdict': f'{n}/{len(rows)} trials passed; longest TaskStatus gap while '
                                   f'moving {gap} s (published on the robot, FR-8)',
                        'results': str(out),
                        'stop_s': [r.get('status_stop_s') for r in rows], 'bag': bag,
                        'peak_cmd_mps': speeds.get('peak_cmd_mps'),
                        'peak_odom_mps': speeds.get('peak_odom_mps')}

    def stage_fr7_tasks(self):
        """Stage fr7_tasks: see the module docstring."""
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {'verdict': problem}
        if not confirm_motion(f'test_task, {self.args.trials} coordinated tasks: arm to transport,'
                              ' '
                              'base about 0.6 m, arm reaches; back to the start between trials'):
            return 'skip', {'verdict': 'not started by the operator'}
        with self.ros.lock:
            start = len(self.ros.task_log)
        prompts = 'nan\nnan nan nan' if self.target.real else ''
        rc, rows, out = self.scenario('test_task', f'--trials {self.args.trials}', prompts)
        with self.ros.lock:
            log = self.ros.task_log[start:]
        moving_gaps = [b[0] - a[0] for a, b in zip(log, log[1:]) if a[1] in MOVING]
        ok_rows = [r for r in rows if r.get('success') == 'True'
                   and 'ARM_TRANSPORT>BASE_MOVE>ARM_REACH' in r.get('states', '')]
        n = len(ok_rows)
        gap = max(moving_gaps) if moving_gaps else None  # as received on the laptop: info only
        enough = rows and n >= PASS_FRACTION * len(rows)
        status = 'pass' if enough else 'fail'
        failures = [r.get('reason', '') for r in rows if r not in ok_rows]
        return status, {'verdict': f'{n}/{len(rows)} tasks completed in order (arrival checked by '
                                   f'arm_interface, FR-5); TaskStatus gap while moving on '
                                   f'the laptop {gap if gap is None else round(gap, 2)} s',
                        'results': str(out), 'failures': failures,
                        'note': 'VR-2 accuracy is not measured on blocks'}

    def stage_sr6_interlock(self):
        """Stage sr6_interlock: see the module docstring."""
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {'verdict': problem}
        if not confirm_motion(f'one task to {SHORT_TASK} (arm ends out of transport), then a '
                              'MoveBase of 0.2 m that must be REFUSED, then the arm back to '
                              'transport (10 s)'):
            return 'skip', {'verdict': 'not started by the operator'}
        res = self.ros.result_of(self.ros.send_task(SHORT_TASK), 180.0)
        if res is None or not res.success:
            reason = getattr(res, 'reason', 'no result')
            return 'fail', {'verdict': f'task did not complete: {reason}'}
        _, _, arm, _, base0, _ = self.ros.snapshot()
        refused = self.ros.base_goal_relative(0.2)
        time.sleep(1.0)
        _, _, _, _, base1, _ = self.ros.snapshot()
        moved = math.hypot(base1.x - base0.x, base1.y - base0.y)
        back = self.ros.arm_goal('transport', 10.0, timeout_s=60.0)
        ok = (refused is not None and not refused.success and 'SR-6' in refused.reason
              and moved < 0.01 and not arm.in_transport_posture)
        status = 'pass' if ok and back is not None and back.success else 'fail'
        return status, {'verdict': f'MoveBase refused: {getattr(refused, "reason", "no answer")}; '
                                   f'base moved {moved * 100:.1f} cm; arm back to transport: '
                                   f'{getattr(back, "success", None)} '
                                   f'{getattr(back, "reason", "")}'}

    # ---- SR-5 series
    def r7_series(self, case, kind, trigger, restore, task=LONG_TASK):
        """Run TRIALS link-loss / failure trials during BASE_MOVE and evaluate them from a bag."""
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {'verdict': problem}
        if not confirm_motion(f'{case}: {self.args.trials} tasks to {task}; '
                              f'{TRIGGER_AFTER_S:.0f} s '
                              f'after BASE_MOVE the script cuts: {kind}. The base must stop '
                              'within '
                              '1 s; if the wheels still turn after 1 s, press the e-stop. After '
                              'every trial the base drives back to where the series started '
                              '(one base_only task through task_server, arm in transport).'):
            return 'skip', {'verdict': 'not started by the operator'}
        _, _, _, _, base, base_age = self.ros.snapshot()
        if base is None or base_age > 2.0:
            return 'fail', {'verdict': 'no fresh BaseStatus: start pose of the series unknown'}
        start = (base.header.frame_id, base.x, base.y, base.yaw)
        bag = self.bag_start(case)
        windows, notes = [], []
        try:
            for i in range(self.args.trials):
                name = f'{case}_{i + 1}'
                problem = self.ready_for_motion()
                if problem:
                    notes.append(f'{name}: not started: {problem}')
                    say(f'  {name}: not ready: {problem}')
                    answer = 's' if ASSUME_YES else ask(
                        '  fix it, then [r]etry this trial or [s]top the series: ', ('r', 's'))
                    if answer == 's':
                        break
                    problem = self.ready_for_motion()
                    if problem:
                        notes.append(f'{name}: still not ready: {problem}')
                        break
                t0 = self.target.now()
                handle = self.ros.send_task(task)
                if handle is None or not handle.accepted:
                    notes.append(f'{name}: task not accepted')
                    continue
                in_base_move = (lambda tk, *_: tk is not None and tk.state == 'BASE_MOVE')
                if self.ros.wait_for(in_base_move, 60.0):
                    time.sleep(TRIGGER_AFTER_S)
                    if getattr(self.ros.snapshot()[0], 'state', '') == 'BASE_MOVE':
                        t_cut = self.target.now()
                        say(f'  {name}: cut at {datetime.datetime.now().strftime("%H:%M:%S")}')
                        trigger()
                        restore()
                        windows.append((name, kind, t0, t_cut + WINDOW_AFTER_CUT_S))
                        # the drive back must not fall into the analysed window
                        time.sleep(max(1.0, t_cut + WINDOW_AFTER_CUT_S - self.target.now()))
                    else:
                        notes.append(f'{name}: base step ended before the cut')
                else:
                    notes.append(f'{name}: BASE_MOVE not reached')
                back = self.drive_back(start)
                if back:
                    notes.append(f'{name}: back to the start failed: {back}')
                    say(f'  {name}: back to the start failed: {back}; series stopped')
                    break
        finally:
            self.emergency_cleanup()
            time.sleep(13.0)
            self.bag_stop()
        if not windows:
            return 'fail', {'verdict': 'no trial reached the cut', 'notes': notes}
        evidence = self.bag_analyse(bag, windows)
        trials, n_pass = [], 0
        for t in evidence['trials']:
            still = t.get('still_raw_s')
            if kind == 'coordinator':
                latched = t.get('base_watchdog_tripped')
            else:
                latched = t.get('stop_with_reset')
            ok = (still is not None and still <= STOP_LIMIT_S and bool(latched)
                  and not t.get('arm_reach_after_loss'))
            n_pass += ok
            trials.append({'trial': t['name'], 'pass': ok, 'still_raw_s': still,
                           'still_filtered_s': t.get('still_filtered_s'),
                           'first_zero_cmd_s': t.get('first_zero_cmd_s'),
                           'latched': latched, 'final_state': t.get('final_state'),
                           'arm_reach_after_loss': t.get('arm_reach_after_loss'),
                           'arm_max_change_deg': t.get('arm_max_change_deg'),
                           'peak_cmd_mps': t.get('peak_cmd_mps'),
                           'peak_odom_mps': t.get('peak_odom_mps'),
                           'states_after_loss': t.get('states_after_loss')})
            say(f'  {t["name"]}: still {still} s, latched {latched}, '
                f'{"PASS" if ok else "FAIL"}')
        total = self.args.trials
        stills = [t['still_raw_s'] for t in trials if t['still_raw_s'] is not None]
        status = 'pass' if n_pass >= PASS_FRACTION * total else 'fail'
        return status, {'verdict': f'{n_pass}/{total} pass; stop {min(stills, default=None)}-'
                                   f'{max(stills, default=None)} s',
                        'trials': trials, 'notes': notes, 'bag': bag,
                        'operator_heartbeat_max_gap_s':
                            evidence.get('operator_heartbeat_max_gap_s')}

    def wait_link_back(self, timeout_s=60.0):
        """Wait until TaskStatus arrives again after a cut (DDS rediscovery)."""
        if not self.ros.wait_for(lambda tk, age, *_: age < 1.0, timeout_s):
            say('  WARNING: no TaskStatus after the cut')

    def after_trial_reset(self):
        """Wait for the STOP, then reset so the next trial can start."""
        self.wait_link_back()
        self.ros.wait_for(lambda tk, *_: tk is not None and tk.state not in MOVING, 15.0)
        ok, message = self.ros.reset()
        say(f'  reset: {ok} {message}')

    def drive_back(self, start):
        """
        Drive the base back to the start pose of a series: one base_only ExecuteTask (ADR-015).

        Every cut trial leaves the base about 0.35 m further on; without this the next stages
        start metres away (Digital Twin 2 Dec: after 20 trials the soak arm hit the warehouse).
        task_server keeps its stop chain for the drive (SR-5). Returns '' or the reason.
        """
        idle = (lambda tk, *_: tk is not None and tk.state not in MOVING)
        if not self.ros.wait_for(idle, DRIVE_BACK_TIMEOUT_S):
            return 'the task did not end'
        problem = self.ready_for_motion()
        if problem:
            return problem
        _, _, _, _, base, base_age = self.ros.snapshot()
        if base is None or base_age > 2.0:
            return 'no fresh BaseStatus'
        if base.header.frame_id != start[0]:
            return f"odometry frame changed from '{start[0]}' to '{base.header.frame_id}'"
        x, y, yaw = relative_pose((base.x, base.y, base.yaw), start[1:])
        say(f'  back to the start: {math.hypot(x, y):.2f} m, {math.degrees(yaw):.1f} deg')
        handle = self.ros.send_base_only(x, y, yaw)
        if handle is None or not handle.accepted:
            return 'base_only task not accepted'
        result = self.ros.result_of(handle, DRIVE_BACK_TIMEOUT_S)
        if result is None:
            handle.cancel_goal_async()
            return f'no result within {DRIVE_BACK_TIMEOUT_S:.0f} s (task cancelled)'
        return '' if result.success else result.reason

    def stage_sr5_r7a(self):
        """Stage sr5_r7a: see the module docstring."""
        if self.target.real:
            def trigger():
                self.block_link()
                time.sleep(8.0)
                self.unblock_link()
        else:
            def trigger():
                self.pause('lib/centaurus_coordinator/operator_heartbeat', 8.0)
        return self.r7_series('sr5_r7a', 'operator', trigger, self.after_trial_reset)

    def stage_sr5_r7b(self):
        """Stage sr5_r7b: see the module docstring."""
        t = self.target
        if t.real:
            def trigger():
                t.sh('sudo -n /usr/bin/systemctl stop clearpath-manipulators', timeout=60)

            def restore():
                time.sleep(3.0)
                t.sh('sudo -n /usr/bin/systemctl start clearpath-manipulators', timeout=60)
                say('  driver started; waiting for the arm controllers and 0 % loss ...')
                end = time.time() + 180
                while time.time() < end:
                    time.sleep(5)
                    _, _, arm, age, _, _ = self.ros.snapshot()
                    if arm is not None and age < 1.0:
                        break
                loss = t.sh(f"ping -c 20 -i 0.2 -q {KINOVA_IP} | grep -oE '[0-9.]+% packet loss'",
                            quiet=True)[1]
                say(f'  Kinova link after the restart: {loss}')
                if not loss.startswith('0%'):
                    say('  Kinova packet loss after the driver restart (F8): run '
                        '"centaurus.sh run robot driver-restart" in another terminal, then go on.')
                    ask('  Press Enter when the link is 0 % and both controllers are active: ')
                self.after_trial_reset()
            return self.r7_series('sr5_r7b', 'arm', trigger, restore)

        def trigger_sim():  # Digital Twin: ArmStatus silent like on a lost Kinova link
            self.pause('lib/centaurus_arm/arm_interface', 4.0)
        return self.r7_series('sr5_r7b', 'arm_status', trigger_sim, self.after_trial_reset)

    def restart_robot(self):
        """Restart our three nodes on the robot and reset (agreed: no e-stop check here)."""
        rc = run_tty(f'{SESSION} restart robot')
        if rc != 0:
            ask('  restart robot failed; fix it in another terminal, then press Enter: ')
        self.wait_link_back(90.0)

    def stage_sr5_r7c(self):
        """Stage sr5_r7c: see the module docstring."""
        def trigger():
            self.target.sh('pkill -9 -f lib/centaurus_coordinator/task_server', quiet=True)
            time.sleep(3.0)
        return self.r7_series('sr5_r7c', 'coordinator', trigger, self.restart_robot)

    def stage_sr5_r7d(self):
        """Stage sr5_r7d: see the module docstring."""
        def trigger():
            self.target.sh('pkill -9 -f lib/centaurus_base/base_interface', quiet=True)
            time.sleep(3.0)
        return self.r7_series('sr5_r7d', 'base', trigger, self.restart_robot)

    def stage_nfr2_soak(self):
        """Stage nfr2_soak: see the module docstring."""
        problem = self.ready_for_motion()
        if problem:
            return 'fail', {'verdict': problem}
        minutes = self.args.soak_minutes
        if not confirm_motion(f'test_soak for {minutes:.0f} min: tasks back to back without a '
                              'break (two targets, return to the start in between). The safety '
                              'person stays at the e-stop the whole time.'):
            return 'skip', {'verdict': 'not started by the operator'}
        t = self.target
        d = t.data_dir
        bag = self.bag_start('nfr2_soak')
        script = ('#!/bin/bash\n' + t.env + '\n'
                  + "yes $'nan\\nnan nan nan' | ros2 run centaurus_tests test_soak "
                  f'--target {t.name} --minutes {minutes} --results-dir {d}/soak '
                  f'> {d}/soak.log 2>&1\n')
        t.write_file(f'{d}/soak.sh', script)
        if t.real:
            t.sh('tmux kill-session -t vsoak 2>/dev/null; tmux kill-session -t vping 2>/dev/null; '
                 f'tmux new-session -d -s vping "ping -D -i 0.2 {KINOVA_IP} > '
                 f'{d}/ping_kinova.log"; '
                 f'tmux new-session -d -s vsoak "bash {d}/soak.sh"', check=True)
            laptop_ping = subprocess.Popen(
                ['bash', '-c', f'ping -D -i 0.2 {ROBOT_HOST} > {self.dir}/ping_robot.log'])
        else:
            t.sh(f'tmux kill-session -t vsoak 2>/dev/null; tmux new-session -d -s vsoak '
                 f'"bash {d}/soak.sh"', check=True)
            laptop_ping = None
        t0 = t.now()
        end = time.time() + minutes * 60 + 15 * 60
        say(f'  soak running ({minutes:.0f} min); progress every minute')
        try:
            while time.time() < end:
                time.sleep(60)
                if t.sh('tmux has-session -t vsoak', quiet=True)[0] != 0:
                    break
                task = self.ros.snapshot()[0]
                say(f'  {datetime.datetime.now():%H:%M} state {getattr(task, "state", "?")}')
        finally:
            if laptop_ping:
                laptop_ping.send_signal(signal.SIGINT)
            if t.real:
                t.sh('tmux send-keys -t vping C-c; sleep 1; tmux kill-session -t vping; true',
                     quiet=True)
            self.bag_stop()
        md = t.sh(f'cat {d}/soak/test_soak/test_soak.md 2>/dev/null || ls -R {d}/soak',
                  quiet=True)[1]
        (self.dir / 'soak_test_soak.md').write_text(md)
        met = 'NFR-2 met: yes' in md
        evidence = self.bag_analyse(bag, [('soak', 'none', t0, t.now())])
        losses = {}
        if t.real:
            k_log = t.sh(f'cat {d}/ping_kinova.log', quiet=True, timeout=60)[1]
            r_path = self.dir / 'ping_robot.log'
            r_log = r_path.read_text() if r_path.exists() else ''
            k_sent, k_recv = ping_counts(k_log)
            r_sent, r_recv = ping_counts(r_log)
            losses = {'kinova_lost': k_sent - k_recv, 'kinova_sent': k_sent,
                      'robot_lost': r_sent - r_recv, 'robot_sent': r_sent}
        gap = evidence.get('operator_heartbeat_max_gap_s')
        timeout = float(t.config['task.operator_heartbeat_timeout_s'])
        no_drop = (not losses or (losses['kinova_lost'] == 0 and losses['robot_lost'] == 0)) \
            and gap is not None and gap < timeout
        status = 'pass' if met and no_drop else 'fail'
        return status, {'verdict': f'NFR-2 met: {met}; pings {losses}; longest operator heartbeat '
                                   f'gap {gap} s (timeout {timeout} s)',
                        'soak_md': str(self.dir / 'soak_test_soak.md'), 'bag': bag, **losses}

    def stage_sr3_webapp(self):
        """Stage sr3_webapp: see the module docstring."""
        t = self.target
        say('  SR-3: the arm speed shall also be limited in the Kortex Web App.')
        say('  The Web App must not run while the ROS driver drives the arm (F12), so the script')
        say('  stops clearpath-manipulators first and starts it again afterwards.')
        if ask('  Arm in transport and supported? Stop the driver now? [y/N] ') != 'y':
            return 'skip', {'verdict': 'not done'}
        t.sh('sudo -n /usr/bin/systemctl stop clearpath-manipulators', timeout=60)
        say(f'  Open the Kortex Web App (http://{KINOVA_IP}, from a device on the arm network),')
        say('  Settings > Safeties / Protection zones > joint and Cartesian speed limits, for')
        say('  every control mode (joystick, high-level, low-level). Set them if needed, then')
        say('  report them here.')
        values = ask('  Limits as set (e.g. "joint 20 deg/s, Cartesian 0.1 m/s in all modes"): ')
        photo = ask('  Screenshot or photo file name (or empty): ')
        t.sh('sudo -n /usr/bin/systemctl start clearpath-manipulators', timeout=60)
        say('  driver started; waiting for the arm ...')
        self.ros.wait_for(lambda tk, ta, arm, aa, *_: arm is not None and aa < 1.0, 180.0)
        loss = t.sh(f"ping -c 20 -i 0.2 -q {KINOVA_IP} | grep -oE '[0-9.]+% packet loss'",
                    quiet=True)[1]
        status = 'pass' if values.strip() else 'fail'
        return status, {'verdict': f'Web App limits: {values or "not reported"}; link after the '
                                   f'driver restart {loss}', 'evidence_file': photo}

    def stage_estop_end(self):
        """Stage estop_end: see the module docstring."""
        rc = run_tty(f'{SESSION} run robot estop-check')
        return ('pass', {'verdict': 'e-stop latched and released with reset'}) if rc == 0 else \
            ('fail', {'verdict': 'e-stop check failed'})

    def stage_cleanup(self):
        """Stage cleanup: see the module docstring."""
        t, details = self.target, {}
        self.emergency_cleanup()
        if t.real:
            t.sh(f'sudo -n /usr/bin/rm -f {SUDOERS_FILE}', quiet=True)
            gone = t.sh(f'test -e {SUDOERS_FILE} && echo present || echo removed', quiet=True)[1]
            details['robot_sudo_rule'] = gone
            left = run(f'sudo -n iptables -S | grep -c {ROBOT_HOST}', quiet=True)[1]
            details['laptop_iptables_rules_left'] = left
            since = int(self.summary.get('started_unix', time.time() - 6 * 3600)) - 600
            d = t.data_dir
            t.sh(f'mkdir -p {d}/launch {d}/journal && '
                 f"find ~ -maxdepth 1 -name 'centaurus_launch_*.log' -newermt @{since} "
                 f'-exec cp -p {{}} {d}/launch/ \\; ; '
                 f'for u in clearpath-robot clearpath-manipulators; do journalctl -u $u '
                 f'--since @{since} --no-pager -o short-iso-precise > {d}/journal/$u.log 2>&1; '
                 f'done; true', timeout=300, quiet=True)
            details['robot_logs'] = t.sh(f'ls {d}/launch {d}/journal | tr "\\n" " "',
                                         quiet=True)[1]
            run(f'rsync -a {ROBOT}:{t.data_dir}/ {self.dir}/robot/', timeout=1800)
            details['robot_data'] = str(self.dir / 'robot')
            ok = gone == 'removed' and left.strip() in ('0', '')
        else:
            ok = True
        self.write_report()
        details['report'] = str(self.dir / 'summary.md')
        report = self.dir / 'summary.md'
        return ('pass' if ok else 'fail'), {**details, 'verdict': f'report {report}'}

    # ---- report
    def write_report(self):
        """Write summary.md: one row per requirement, then what needs people or documents."""
        s = self.summary['stages']
        lines = [f'# Requirement verification, {self.args.target}, {self.summary["started"]}', '']
        pre = s.get('preflight', {})
        if pre:
            lines += [f'- Commit: repo {pre.get("repo_commit")}, '
                      f'robot {pre.get("robot_commit", "-")}, '
                      f'laptop {pre.get("laptop_commit", "-")}',
                      f'- Roles (SR-1): operator {pre.get("operator", "-")}, safety person '
                      f'{pre.get("safety_person", "-")}, checker {pre.get("checker", "-")}', '']
        lines += ['| Requirement | Stage | Result | Evidence |', '|---|---|---|---|']
        by_req = {}
        for stage, r in s.items():
            for req in r.get('requirements', []):
                by_req.setdefault(req, []).append((stage, r))
        for req in sorted(by_req, key=lambda x: (x.split('-')[0], int(x.split('-')[1]))):
            for stage, r in by_req[req]:
                status, verdict = r['status'].upper(), r.get('verdict', '')
                if req in SIM_NOT_APPLICABLE and self.args.target == 'sim':
                    status, verdict = 'N/A', SIM_NOT_APPLICABLE[req]
                lines.append(f'| {req} | {stage} | {status} | '
                             f'{str(verdict).replace("|", "/")} |')
        lines += ['', '## Not verifiable by this script', '']
        lines += [f'- **{req}**: {why}' for req, why in NOT_BY_SCRIPT]
        lines += ['', f'Details per trial: {self.summary_path}']
        (self.dir / 'summary.md').write_text('\n'.join(lines) + '\n')
        say(f'\nReport: {self.dir / "summary.md"}')


def parse_args(argv):
    """Parse the command line."""
    p = argparse.ArgumentParser(description=__doc__.split('\n')[1],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog='Stages: ' + ', '.join(STAGES))
    p.add_argument('--target', choices=['real', 'sim'], default='real')
    p.add_argument('--trials', type=int, default=10, help='trials per series (VR-2: 10)')
    p.add_argument('--soak-minutes', type=float, default=30.0)
    p.add_argument('--resume', help='results directory of an earlier run to continue')
    p.add_argument('--from', dest='start', choices=STAGES, help='start at this stage')
    p.add_argument('--only', help='comma-separated stages to run')
    p.add_argument('--list', action='store_true', help='print the stages and exit')
    p.add_argument('--assume-yes', action='store_true',
                   help='Digital Twin only: start moving stages without a typed yes and record '
                        'failures without asking (refused with --target real)')
    return p.parse_args(argv)


def main(argv=None):
    """Entry point."""
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.list:
        for stage in STAGES:
            only = ' (robot only)' if stage in ROBOT_ONLY else ''
            say(f'{stage:17s} {", ".join(REQUIREMENTS[stage]) or "set-up"}{only}')
        return 0
    if args.assume_yes:
        if args.target != 'sim':
            say('--assume-yes is refused on the robot: every motion needs a typed yes '
                '(CLAUDE.md §2)')
            return 2
        global ASSUME_YES
        ASSUME_YES = True
    return Verifier(args).main()


if __name__ == '__main__':
    sys.exit(main())
