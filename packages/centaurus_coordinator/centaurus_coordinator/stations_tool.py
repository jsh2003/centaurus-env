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
Operator tool `stations`: set home, go to named stations, run routes (ADR-015).

Owner role: verification / safety (Rico); reviewers: coordinator owners (Hof, Lartey).

What it does:
    Thin ROS adapter around centaurus_coordinator.core.stations. Every motion is ONE ExecuteTask
    goal to task_server: a 'base' station or home = mode base_only (arm to transport, base to the
    pose); a 'reach' station = full task (transport, base, arm reach). task_server therefore keeps
    the stop chain for all of them: SR-6 interlock, cancel within 1 s (FR-8), operator heartbeat
    and status watchdogs (SR-5), manual reset (SR-4). This tool never sends MoveArm / MoveBase,
    never calls the reset service and never publishes the operator heartbeat.

Commands (ros2 run centaurus_coordinator stations --target sim|real COMMAND):
    home-set      store the base pose as home (robot on the home floor marks, standing still)
    where         base pose in the home frame, checks, task state
    list          every station with the goal it would send from here
    go NAME       one station ('home' = back to home, arm folded)
    route A,B,..  stations in order; stops at the first failure, prints the restart command
    Ctrl-C during a goal cancels it (task_server -> STOP, reset required).
    target real: refused while stations.verified is false (VR-1); every goal needs a typed 'yes'.

Configuration: names and splitter geometry from the installed centaurus_bringup config
    (common.yaml + <target>.yaml), stations from config/stations.yaml (or --stations FILE).
    Session (home, last pose) in ~/.ros/centaurus/stations_<target>.yaml.

Node interfaces (names are parameters from the YAML files; never hard-coded):
    Action client  centaurus.execute_task_action  centaurus_interfaces/action/ExecuteTask
    Subscription   centaurus.task_status_topic    centaurus_interfaces/msg/TaskStatus
    Subscription   centaurus.base_status_topic    centaurus_interfaces/msg/BaseStatus
    Subscription   centaurus.arm_status_topic     centaurus_interfaces/msg/ArmStatus

Called by: the operator (console script 'stations'), test/test_stations_tool.py.
Calls: task_server (ExecuteTask).

Deliberately NOT done here: no planning or avoidance (straight base lines), no localisation
    (odometry; drift accumulates, re-home on the marks), no reset, no heartbeat.

Units and frames: m, rad internally; printed angles in deg. Poses printed in the home frame.
"""

import argparse
from collections.abc import Mapping, Sequence
import math
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
from centaurus_coordinator.core import stations as core
from centaurus_coordinator.core.config_schema import flatten
from centaurus_coordinator.core.target_splitter import MODE_BASE_ONLY, splitter_config_from
from centaurus_coordinator.core.task_frame import fix_task_frame, odom_to_task, Pose2D
from centaurus_coordinator.task_server_node import quaternion_from_tool_axis
from centaurus_interfaces.action import ExecuteTask
from centaurus_interfaces.msg import ArmStatus, BaseStatus, TaskStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
import yaml

POLL_S = 0.05  # wait loop period [s]
SERVER_WAIT_S = 10.0  # ExecuteTask server discovery [s]
STATUS_WAIT_S = 5.0  # first TaskStatus / BaseStatus [s]
SETTLE_WAIT_S = 3.0  # after a result: wait for BaseStatus.moving false [s]
GOAL_LIMIT_S = 900.0  # upper bound for one goal; task_server's own timeouts end it much earlier


def load_parameters(target: str, stations_file: str | None) -> dict[str, Any]:
    """
    Return the flat parameters: common.yaml, <target>.yaml, then the stations file.

    Parameters
    ----------
    target
        'sim' or 'real'.
    stations_file
        Path of a stations file, or None for the installed config/stations.yaml.

    Returns
    -------
    dict[str, Any]
        Dotted keys; later files win.

    """
    config_dir = Path(get_package_share_directory('centaurus_bringup')) / 'config'
    files = [config_dir / 'common.yaml', config_dir / f'{target}.yaml',
             Path(stations_file) if stations_file else config_dir / 'stations.yaml']
    merged: dict[str, Any] = {}
    for path in files:
        with open(path) as handle:
            merged.update(flatten(yaml.safe_load(handle)['/**']['ros__parameters']))
    return merged


class RosStationDriver(Node):
    """ROS side of the stations tool: status recorder, ExecuteTask client (core.StationDriver)."""

    def __init__(self, params: Mapping[str, Any], echo=print, **node_kwargs) -> None:
        """
        Create the clients and subscriptions from the flat parameters.

        Parameters
        ----------
        params
            Flat dotted parameters (centaurus.* names).
        echo
            Output function for progress lines (print, or a recorder in tests).
        **node_kwargs
            Passed to rclpy Node (context in tests).

        """
        super().__init__('centaurus_stations', **node_kwargs)
        self.echo = echo
        self.lock = threading.Lock()
        self.task_status: tuple[float, TaskStatus] | None = None
        self.base_status: tuple[float, BaseStatus] | None = None
        self.arm_status: tuple[float, ArmStatus] | None = None
        self.task_frame_id = params['centaurus.task_frame_id']
        self.client = ActionClient(self, ExecuteTask, params['centaurus.execute_task_action'])
        self.create_subscription(TaskStatus, params['centaurus.task_status_topic'],
                                 lambda m: self._keep('task_status', m), 10)
        self.create_subscription(BaseStatus, params['centaurus.base_status_topic'],
                                 lambda m: self._keep('base_status', m), 10)
        self.create_subscription(ArmStatus, params['centaurus.arm_status_topic'],
                                 lambda m: self._keep('arm_status', m), 10)
        self._last_state = ''

    def _keep(self, name: str, msg: Any) -> None:
        """Store the latest message with its monotonic receive time."""
        with self.lock:
            setattr(self, name, (time.monotonic(), msg))

    @staticmethod
    def _wait(predicate, timeout_s: float) -> bool:
        """Poll predicate until true or timeout; True if it became true."""
        deadline = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() > deadline:
                return False
            time.sleep(POLL_S)
        return True

    def wait_for_status(self, timeout_s: float = STATUS_WAIT_S) -> bool:
        """
        Wait for a first TaskStatus and BaseStatus.

        Parameters
        ----------
        timeout_s
            Wait limit [s].

        Returns
        -------
        bool
            True if both arrived.

        """
        return self._wait(lambda: self.task_status is not None
                          and self.base_status is not None, timeout_s)

    def base_pose(self) -> tuple[str, Pose2D]:
        """
        Return (odometry frame_id, base pose) of the latest BaseStatus.

        Returns
        -------
        tuple[str, Pose2D]
            ('', NaN pose) without any BaseStatus.

        """
        with self.lock:
            latest = self.base_status
        if latest is None:
            return '', Pose2D(math.nan, math.nan, math.nan)
        msg = latest[1]
        return msg.header.frame_id, Pose2D(msg.x, msg.y, msg.yaw)

    def base_moving(self) -> bool:
        """
        Return BaseStatus.moving of the latest sample (True without any sample).

        Returns
        -------
        bool
            Moving flag.

        """
        with self.lock:
            latest = self.base_status
        return True if latest is None else bool(latest[1].moving)

    def arm_in_transport(self) -> bool:
        """
        Return ArmStatus.in_transport_posture of the latest sample (False without any).

        Returns
        -------
        bool
            Transport flag.

        """
        with self.lock:
            latest = self.arm_status
        return False if latest is None else bool(latest[1].in_transport_posture)

    def task_readiness(self) -> core.TaskReadiness:
        """
        Return the latest TaskStatus as a TaskReadiness (age inf without any).

        Returns
        -------
        core.TaskReadiness
            Age, state, reset flag and message.

        """
        with self.lock:
            latest = self.task_status
        if latest is None:
            return core.TaskReadiness(math.inf, '', False, '')
        received, msg = latest
        return core.TaskReadiness(time.monotonic() - received, msg.state,
                                  bool(msg.reset_required), msg.message)

    def make_goal(self, plan: core.GoalPlan) -> ExecuteTask.Goal:
        """
        Build the ExecuteTask goal of a plan (task frame, ADR-013 / ADR-015).

        Parameters
        ----------
        plan
            Planned station goal.

        Returns
        -------
        ExecuteTask.Goal
            base_only: heading quaternion about z; full task: tool-axis quaternion.

        """
        goal = ExecuteTask.Goal()
        goal.mode = plan.mode
        goal.target.header.frame_id = self.task_frame_id
        p = goal.target.pose.position
        p.x, p.y, p.z = (float(v) for v in plan.position_m)
        if plan.mode == MODE_BASE_ONLY:
            qx, qy, qz, qw = 0.0, 0.0, math.sin(plan.yaw / 2.0), math.cos(plan.yaw / 2.0)
        else:
            qx, qy, qz, qw = quaternion_from_tool_axis(plan.tool_axis)
        o = goal.target.pose.orientation
        o.x, o.y, o.z, o.w = float(qx), float(qy), float(qz), float(qw)
        return goal

    def _on_feedback(self, feedback_msg) -> None:
        """Print every new state / step once."""
        fb = feedback_msg.feedback
        text = f'{fb.state}: {fb.step}'
        if text != self._last_state:
            self._last_state = text
            extra = (f' ({fb.remaining_distance_m:.2f} m left)' if fb.state == 'BASE_MOVE'
                     else '')
            self.echo(f'  {text}{extra}')

    def execute(self, plan: core.GoalPlan) -> core.GoalOutcome:
        """
        Send the plan, wait for the result; Ctrl-C cancels the goal (task_server -> STOP).

        Parameters
        ----------
        plan
            Planned station goal.

        Returns
        -------
        core.GoalOutcome
            Result, final state (DONE / FAILED / STOP) and the logged error estimate.

        """
        if not self.client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            return core.GoalOutcome(False, 'ExecuteTask server not found: is task_server running?')
        self._last_state = ''
        sent = self.client.send_goal_async(self.make_goal(plan),
                                           feedback_callback=self._on_feedback)
        if not self._wait(sent.done, SERVER_WAIT_S):
            return core.GoalOutcome(False, 'ExecuteTask goal not answered')
        handle = sent.result()
        if not handle.accepted:
            return core.GoalOutcome(False, 'ExecuteTask goal rejected (task_server busy or reset '
                                    'required)', self.task_readiness().state)
        result_future = handle.get_result_async()
        try:
            if not self._wait(result_future.done, GOAL_LIMIT_S):
                handle.cancel_goal_async()
                self._wait(result_future.done, SERVER_WAIT_S)
        except KeyboardInterrupt:
            self.echo('  Ctrl-C: cancelling the goal (task_server -> STOP, reset required)')
            handle.cancel_goal_async()
            self._wait(result_future.done, SERVER_WAIT_S)
        self._wait(lambda: not self.base_moving(), SETTLE_WAIT_S)
        time.sleep(0.3)  # one more TaskStatus after the result (STOP vs FAILED)
        if not result_future.done():
            return core.GoalOutcome(False, 'no ExecuteTask result', self.task_readiness().state)
        result = result_future.result().result
        status = self.task_readiness()
        state = 'DONE' if result.success else ('STOP' if status.reset_required else 'FAILED')
        return core.GoalOutcome(bool(result.success), result.reason, state,
                                float(result.position_error_m),
                                float(result.orientation_error_deg))


# -------------------------------------------------------------------------------- commands


def session_path(target: str, given: str | None) -> Path:
    """
    Return the session file path (given, or ~/.ros/centaurus/stations_<target>.yaml).

    Parameters
    ----------
    target
        'sim' or 'real'.
    given
        --session argument or None.

    Returns
    -------
    Path
        Session file path.

    """
    if given:
        return Path(given)
    return Path(os.path.expanduser('~')) / '.ros' / 'centaurus' / f'stations_{target}.yaml'


def save_session(path: Path, session: core.Session) -> None:
    """
    Write the session file (creates the folder).

    Parameters
    ----------
    path
        Session file.
    session
        Session to save.

    """
    path.parent.mkdir(parents=True, exist_ok=True)
    data = session.to_dict()
    data['saved'] = time.strftime('%Y-%m-%d %H:%M:%S %z')
    with open(path, 'w') as handle:
        yaml.safe_dump(data, handle)


def load_session(path: Path, target: str) -> core.Result:
    """
    Read the session file of this target.

    Parameters
    ----------
    path
        Session file.
    target
        'sim' or 'real'.

    Returns
    -------
        Ok(Session) or Refused(reason).

    """
    if not path.exists():
        return core.Refused(f'no home set yet ({path}): stand the robot on the home floor marks '
                            'and run `home-set`')
    with open(path) as handle:
        loaded = core.Session.from_dict(yaml.safe_load(handle) or {})
    if loaded.ok and loaded.value.target != target:
        return core.Refused(f'session file {path} belongs to target {loaded.value.target}')
    return loaded


def in_home_frame(session: core.Session, pose: Pose2D) -> Pose2D:
    """
    Express an odometry pose in the home frame.

    Parameters
    ----------
    session
        Session (home pose).
    pose
        Odometry pose.

    Returns
    -------
    Pose2D
        Pose in the home frame.

    """
    return odom_to_task(pose, fix_task_frame(session.home))


def fmt(pose: Pose2D) -> str:
    """Return '(x, y) m, yaw deg' with two decimals (no '-0.00')."""
    x, y = round(pose.x, 2) + 0.0, round(pose.y, 2) + 0.0
    yaw = round(math.degrees(pose.yaw)) + 0.0
    return f'({x:.2f}, {y:.2f}) m, {yaw:.0f} deg'


def ask_yes(question: str, read=input) -> bool:
    """
    Ask the operator; only the typed word 'yes' counts.

    Parameters
    ----------
    question
        Text shown.
    read
        Input function (input, or a fake in tests).

    Returns
    -------
    bool
        True only for 'yes'.

    """
    try:
        return read(f'{question}\n  type yes to start, anything else to stop: ').strip() == 'yes'
    except EOFError:
        return False


class StationsCommands:
    """The five commands, independent of argparse (tests call them directly)."""

    def __init__(self, driver: RosStationDriver, params: Mapping[str, Any], target: str,
                 session_file: Path, echo=print, read=input) -> None:
        """
        Parse the stations and keep everything a command needs.

        Parameters
        ----------
        driver
            Running RosStationDriver.
        params
            Flat parameters (names, splitter, task.status_timeout_s, stations.*).
        target
            'sim' or 'real'.
        session_file
            Session file path.
        echo
            Output function.
        read
            Input function for confirmations (real only).

        Raises
        ------
        ValueError
            If the stations file is unusable (reason in the message).

        """
        parsed = core.parse_stations(params)
        if not parsed.ok:
            raise ValueError(parsed.reason)
        self.config: core.StationsConfig = parsed.value
        self.driver = driver
        self.target = target
        self.splitter = splitter_config_from(params)
        self.status_timeout_s = float(params['task.status_timeout_s'])
        self.session_file = session_file
        self.echo = echo
        self.read = read

    def _confirm(self, plan: core.GoalPlan) -> bool:
        """Show the plan; in the Digital Twin go on, on the robot ask for 'yes'."""
        self.echo(plan.describe())
        if self.target == 'sim':
            return True
        return ask_yes('Safety person at the Ridgeback e-stop, zone empty, two people present?',
                       self.read)

    def home_set(self) -> int:
        """
        Store the current base pose as home (robot standing still on the home marks).

        Returns
        -------
        int
            0 on success, 1 if refused.

        """
        ready = core.check_task_ready(self.driver.task_readiness(), self.status_timeout_s)
        frame_id, pose = self.driver.base_pose()
        reasons = [] if ready.ok else [ready.reason]
        if not frame_id or not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
            reasons.append('no BaseStatus: is base_interface running?')
        if self.driver.base_moving():
            reasons.append('the base is moving')
        if reasons:
            self.echo('home-set refused: ' + '; '.join(reasons))
            return 1
        if self.target == 'real' and not ask_yes(
                'Is base_link exactly on the home floor marks (centre cross, heading along the '
                'tape)?', self.read):
            self.echo('home-set: not confirmed, nothing stored')
            return 1
        save_session(self.session_file, core.Session(self.target, frame_id, pose, pose))
        transport = 'yes' if self.driver.arm_in_transport() else 'NO (the first goal folds it)'
        self.echo(f'home set: odometry {fmt(pose)} in {frame_id!r}; arm in transport: '
                  f'{transport}; saved to {self.session_file}')
        return 0

    def _session(self):
        """Load the session; print the refusal and return None if unusable."""
        loaded = load_session(self.session_file, self.target)
        if not loaded.ok:
            self.echo(loaded.reason)
            return None
        return loaded.value

    def where(self) -> int:
        """
        Print the base pose in the home frame, the checks and the task state.

        Returns
        -------
        int
            0 if a goal could be sent now, else 1.

        """
        session = self._session()
        if session is None:
            return 1
        frame_id, pose = self.driver.base_pose()
        self.echo(f'base in the home frame: {fmt(in_home_frame(session, pose))}')
        area = self.config.base_area
        here = in_home_frame(session, pose)
        if not area.contains(here.x, here.y):
            self.echo('WARNING: base_link is outside the base area (closer to the tape than the '
                      'arm margin)')
        checks = [core.check_unmoved(session, frame_id, pose, self.config),
                  core.check_task_ready(self.driver.task_readiness(), self.status_timeout_s),
                  core.check_target_allowed(self.config, self.target)]
        problems = [c.reason for c in checks if not c.ok]
        self.echo('ready for a goal' if not problems else 'not ready: ' + '; '.join(problems))
        return 0 if not problems else 1

    def list_stations(self) -> int:
        """
        Print every station with the goal it would send from the current pose.

        Returns
        -------
        int
            0 (listing only).

        """
        session = self._session()
        if session is None:
            return 1
        _, pose = self.driver.base_pose()
        for name in sorted(self.config.stations):
            plan = core.plan_goal(self.config.stations[name], session, pose, self.config,
                                  self.splitter)
            self.echo(f'- {plan.value.describe() if plan.ok else name + ": " + plan.reason}')
        return 0

    def route(self, names: Sequence[str]) -> int:
        """
        Go to the stations in order (one name = `go`).

        Parameters
        ----------
        names
            Station names.

        Returns
        -------
        int
            0 if every station was reached, else 1 (with the restart command printed).

        """
        allowed = core.check_target_allowed(self.config, self.target)
        if not allowed.ok:
            self.echo(allowed.reason)
            return 1
        unknown = [n for n in names if n not in self.config.stations]
        if unknown:
            self.echo(f'unknown station(s) {unknown}; known: {sorted(self.config.stations)}')
            return 1
        session = self._session()
        if session is None:
            return 1
        outcome = core.run_route(names, self.config, session, self.splitter, self.driver,
                                 self.status_timeout_s, self._confirm,
                                 lambda _pose: save_session(self.session_file, session))
        for name, result in zip(outcome.completed, outcome.outcomes):
            self.echo(f'{name}: DONE (self-estimate {result.position_error_m:.3f} m, '
                      f'{result.orientation_error_deg:.1f} deg; odometry, not the acceptance '
                      'measurement)')
        _, pose = self.driver.base_pose()
        self.echo(f'base now at {fmt(in_home_frame(session, pose))} in the home frame')
        if outcome.ok:
            return 0
        self.echo(f'route stopped at {outcome.stopped_at}: {outcome.reason}')
        self.echo('restart, after checking the robot (and the reset if one is required): '
                  f'stations --target {self.target} route {",".join(outcome.remaining)}')
        return 1


def main(argv: list[str] | None = None) -> int:
    """
    Run one command of the stations tool (console script 'stations').

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 success, 1 refused or failed, 2 configuration error.

    """
    parser = argparse.ArgumentParser(
        prog='stations', description='Home, named stations and routes through task_server '
        '(ADR-015). Every motion is one ExecuteTask goal; Ctrl-C cancels it.')
    parser.add_argument('--target', choices=('sim', 'real'), required=True)
    parser.add_argument('--stations', help='stations file (default: installed '
                        'centaurus_bringup/config/stations.yaml)')
    parser.add_argument('--session', help='session file (default ~/.ros/centaurus/'
                        'stations_<target>.yaml)')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('home-set', help='store the current base pose as home (on the floor marks)')
    sub.add_parser('where', help='base pose in the home frame and readiness')
    sub.add_parser('list', help='stations and the goals they would send from here')
    go = sub.add_parser('go', help='go to one station (home = back home, arm folded)')
    go.add_argument('name')
    route = sub.add_parser('route', help='stations in order, e.g. table_a,home,table_b,home')
    route.add_argument('names')
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)

    params = load_parameters(args.target, args.stations)
    rclpy.init(args=None)
    driver = RosStationDriver(params)
    executor = MultiThreadedExecutor()
    executor.add_node(driver)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        try:
            commands = StationsCommands(driver, params, args.target,
                                        session_path(args.target, args.session))
        except ValueError as error:
            print(error)
            return 2
        if not driver.wait_for_status():
            print('no TaskStatus / BaseStatus: start the coordination software first (and the '
                  'operator heartbeat)')
            return 1
        if args.command == 'home-set':
            return commands.home_set()
        if args.command == 'where':
            return commands.where()
        if args.command == 'list':
            return commands.list_stations()
        names = [args.name] if args.command == 'go' else [
            n.strip() for n in args.names.split(',') if n.strip()]
        return commands.route(names)
    finally:
        executor.shutdown()
        driver.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
