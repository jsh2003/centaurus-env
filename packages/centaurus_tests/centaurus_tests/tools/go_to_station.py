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
Lab tool go_to_station: drive the Ridgeback to named stations, continue after a restart (ADR-009).

Owner role: verification (Rico).

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines (docs/SAFETY.md: marked
    zone, e-stop person, two people at the keyboard). Never run from CI.
    `ros2 run centaurus_tests go_to_station --target sim --route test_zone,loading_zone --laps 3`
    Start it with the robot standing on the loading-zone floor marks: that pose is the origin of
    every station (config/stations.yaml).

Talks to (names from centaurus_bringup/config/common.yaml):
    centaurus.move_base_action (MoveBase action), centaurus.base_status_topic (BaseStatus).
    It does not command the arm: base_interface refuses to drive unless the arm reports the
    transport posture (SR-6). task_server must run (its heartbeat keeps the base watchdog fresh).

On a stop (proximity stop, e-stop, watchdog, time limit, refusal):
    the tool prints the reason and waits. Only when the operator types 'continue' does it send a
    new goal, planned from the MEASURED pose to the same station (SR-4). Ctrl-C cancels the active
    MoveBase goal (base_interface stops within 1 s, FR-8) before the tool exits. If the tool dies
    without cancelling, base_interface finishes the current leg: the e-stop person stays the
    primary stop.

Status: the ROS part is not run in CI (no robot, no simulator) and was not run before this PR,
    because base_interface (SD5.3) is still a stub. The logic it calls is tested in
    test/test_stations.py.

Called by: a human via ros2 run. Calls: centaurus_tests.stations, rclpy, ament_index_python.
Units and frames: m, rad (printed yaw in deg); MoveBase goals in the odometry frame of
    BaseStatus (ADR-007); stations in the session frame (centaurus_tests.stations).

Deliberately NOT done here: no path planning or avoidance (Spec V1.3 §6.3), no arm motion, no
    CSV report (centaurus_tests.report is still a stub).
"""

import argparse
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from centaurus_interfaces.action import MoveBase
from centaurus_interfaces.msg import BaseStatus
from centaurus_tests.stations import (drive_route, LegResult, load_parameter_files,
                                      parse_route, parse_stations, Pose2D, SessionFrame,
                                      StationOutcome, Tolerance)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

READY_TIMEOUT_S = 10.0   # wait for the MoveBase server and a first BaseStatus [s]
STATUS_TIMEOUT_S = 2.0   # wait for a fresh BaseStatus [s]
SEND_TIMEOUT_S = 10.0    # wait for goal acceptance [s]
CANCEL_TIMEOUT_S = 2.0   # wait for the cancel answer [s]


class RosBaseDriver:
    """BaseDriver over the MoveBase action and the BaseStatus topic."""

    def __init__(self, node: Node, move_base_action: str, base_status_topic: str,
                 leg_timeout_s: float) -> None:
        """
        Create the action client and the status subscription.

        Parameters
        ----------
        node
            Node used for all communication (spun by this class).
        move_base_action
            MoveBase action name (centaurus.move_base_action).
        base_status_topic
            BaseStatus topic (centaurus.base_status_topic).
        leg_timeout_s
            Maximum wait for one MoveBase result [s] (task.base_step_timeout_s).

        """
        self._node = node
        self._action_name = move_base_action
        self._client = ActionClient(node, MoveBase, move_base_action)
        self._status: BaseStatus | None = None
        self._status_time_s = -math.inf
        self._leg_timeout_s = leg_timeout_s
        self._active = None
        node.create_subscription(BaseStatus, base_status_topic, self._on_status, 10)

    def wait_until_ready(self) -> str:
        """
        Wait for the MoveBase server and a BaseStatus with a pose.

        Returns
        -------
        str
            Empty when ready, else the problem.

        """
        if not self._client.wait_for_server(timeout_sec=READY_TIMEOUT_S):
            return (f'MoveBase server {self._action_name} not available within '
                    f'{READY_TIMEOUT_S:.0f} s (is centaurus.launch.py running?)')
        try:
            self.current_pose(READY_TIMEOUT_S)
        except TimeoutError as error:
            return str(error)
        return ''

    def current_pose(self, timeout_s: float = STATUS_TIMEOUT_S) -> tuple[str, Pose2D]:
        """
        Return the odometry frame and pose of a BaseStatus received after this call started.

        Parameters
        ----------
        timeout_s
            Maximum wait [s].

        Returns
        -------
        tuple
            (frame_id, pose) of the fresh BaseStatus.

        Raises
        ------
        TimeoutError
            If no fresh BaseStatus with a frame arrives in time.

        """
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            rclpy.spin_once(self._node, timeout_sec=0.1)
            status = self._status
            if status is not None and self._status_time_s >= start and status.header.frame_id:
                return status.header.frame_id, Pose2D(status.x, status.y, status.yaw)
        raise TimeoutError(f'no fresh BaseStatus with a pose within {timeout_s:.1f} s')

    def move(self, frame_id: str, goal: Pose2D) -> LegResult:
        """
        Send one MoveBase goal and wait for its result; cancel it on timeout.

        Parameters
        ----------
        frame_id
            Odometry frame of the goal.
        goal
            Goal pose in frame_id.

        Returns
        -------
        LegResult
            Success, reason and measured stop pose from the MoveBase result.

        """
        request = MoveBase.Goal(frame_id=frame_id, x=goal.x, y=goal.y, yaw=goal.yaw)
        sent = self._client.send_goal_async(request)
        try:
            rclpy.spin_until_future_complete(self._node, sent, timeout_sec=SEND_TIMEOUT_S)
        except KeyboardInterrupt:
            self._cancel_if_accepted_later(sent)
            rclpy.spin_until_future_complete(self._node, sent, timeout_sec=SEND_TIMEOUT_S)
            raise
        if not sent.done():
            self._cancel_if_accepted_later(sent)
            return LegResult(False, f'MoveBase goal not answered within {SEND_TIMEOUT_S:.0f} s '
                                    '(cancelled if it is accepted later)', None)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return LegResult(False, 'MoveBase goal not accepted by base_interface '
                                    '(another goal active?)', None)
        self._active = handle
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self._node, result_future,
                                         timeout_sec=self._leg_timeout_s)
        if not result_future.done():
            self.cancel_active()
            return LegResult(False, f'no MoveBase result within {self._leg_timeout_s:.0f} s '
                                    '(goal cancelled)', None)
        self._active = None
        result = result_future.result().result
        return LegResult(result.success, result.reason,
                         Pose2D(result.final_x, result.final_y, result.final_yaw))

    def cancel_active(self) -> None:
        """Cancel the active MoveBase goal, if any, and wait briefly for the answer."""
        handle, self._active = self._active, None
        if handle is not None:
            future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=CANCEL_TIMEOUT_S)

    def _cancel_if_accepted_later(self, sent) -> None:
        """
        Cancel a goal whose acceptance arrives after we stopped waiting (runs while spinning).

        Parameters
        ----------
        sent
            Future of send_goal_async.

        """
        def cancel(future) -> None:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        sent.add_done_callback(cancel)

    def _on_status(self, msg: BaseStatus) -> None:
        """
        Store the latest BaseStatus with its arrival time.

        Parameters
        ----------
        msg
            The received status.

        """
        self._status = msg
        self._status_time_s = time.monotonic()


class ConsoleOperator:
    """Operator on the terminal: progress lines and explicit restart confirmation."""

    def report(self, text: str) -> None:
        """
        Print a progress line.

        Parameters
        ----------
        text
            The line to print.

        """
        print(text, flush=True)

    def confirm_start(self, target: str, route: list[str]) -> bool:
        """
        Ask for the start checklist; the current pose becomes the loading zone.

        Parameters
        ----------
        target
            'sim' or 'real'.
        route
            Station names in driving order.

        Returns
        -------
        bool
            True only if the operator typed 'start'.

        """
        stops = ' -> '.join(route)
        print(f'go_to_station, target {target}, route: {stops}')
        print('The CURRENT base pose becomes the loading zone (origin of every station).')
        if target == 'real':
            print('Before you start (docs/SAFETY.md): robot on the loading-zone floor marks; '
                  'marked zone clear; the straight path between the stations clear; e-stop '
                  'person ready and doing nothing else; two people present.')
        return input('Type "start" to begin, anything else aborts: ').strip() == 'start'

    def continue_after_failure(self, station: str, reason: str) -> bool:
        """
        Ask whether to restart and continue to the same station.

        Parameters
        ----------
        station
            Station the base was driving to.
        reason
            Failure reason from MoveBase.

        Returns
        -------
        bool
            True only if the operator typed 'continue'.

        """
        print(f'\nSTOPPED on the way to {station}: {reason}')
        print('Before continuing: path clear, nobody in the marked zone, e-stop released and '
              'reset, e-stop person ready. One person checks, the other types.')
        prompt = (f'Type "continue" to drive on to {station} from where the base stopped, '
                  'anything else aborts: ')
        return input(prompt).strip() == 'continue'


def main(argv: list[str] | None = None) -> int:
    """
    Drive the route and return 0 if every station was reached, else 1 (2 = refused to start).

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code.

    """
    args = _parse_args(argv)
    try:
        bringup = args.config_dir or Path(get_package_share_directory('centaurus_bringup'),
                                          'config')
        stations_file = args.stations or Path(get_package_share_directory('centaurus_tests'),
                                              'config', 'stations.yaml')
        params = load_parameter_files([bringup / 'common.yaml', stations_file])
        stations = parse_stations(params, args.target)
        route = parse_route(args.route, stations) * args.laps
        tolerance = Tolerance(float(params['base.position_tolerance_m']),
                              math.radians(float(params['base.yaw_tolerance_deg'])))
        move_base_action = _name(params, 'centaurus.move_base_action')
        base_status_topic = _name(params, 'centaurus.base_status_topic')
        leg_timeout_s = float(params['task.base_step_timeout_s'])
        if args.laps < 1 or args.max_restarts < 0:
            raise ValueError('--laps must be >= 1 and --max-restarts >= 0')
    except (LookupError, OSError, ValueError) as error:  # PackageNotFoundError is a KeyError
        print(f'go_to_station refused to start:\n{error}', file=sys.stderr)
        return 2

    operator = ConsoleOperator()
    if not operator.confirm_start(args.target, route):
        print('Aborted before start.')
        return 1

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C -> KeyboardInterrupt
    node = Node('centaurus_go_to_station')
    driver = RosBaseDriver(node, move_base_action, base_status_topic, leg_timeout_s)
    try:
        problem = driver.wait_until_ready()
        if problem:
            print(f'go_to_station refused to start: {problem}', file=sys.stderr)
            return 2
        odom_frame_id, start = driver.current_pose()
        outcomes = drive_route(driver, operator, SessionFrame(start), odom_frame_id, stations,
                               route, tolerance, args.max_restarts)
    except KeyboardInterrupt:
        driver.cancel_active()
        print('\nInterrupted: active MoveBase goal cancelled.')
        return 130
    except TimeoutError as error:
        driver.cancel_active()
        print(f'go_to_station stopped: {error}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    _print_summary(outcomes, stations)
    return 0 if len(outcomes) == len(route) and all(o.reached for o in outcomes) else 1


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    """
    Parse the command line.

    Parameters
    ----------
    argv
        Arguments without the program name.

    Returns
    -------
    argparse.Namespace
        The parsed options.

    """
    parser = argparse.ArgumentParser(
        description='Drive the Ridgeback to named stations (ADR-009). Start on the loading-zone '
                    'marks; after a stop the tool continues only when you type continue.')
    parser.add_argument('--target', choices=['sim', 'real'], default='sim')
    parser.add_argument('--route', required=True,
                        help='comma-separated station names, e.g. test_zone,loading_zone')
    parser.add_argument('--laps', type=int, default=1, help='repeat the route this many times')
    parser.add_argument('--max-restarts', type=int, default=3,
                        help='operator restarts allowed per station')
    parser.add_argument('--config-dir', type=Path, default=None,
                        help='centaurus_bringup config folder (default: installed share)')
    parser.add_argument('--stations', type=Path, default=None,
                        help='stations file (default: installed centaurus_tests/config)')
    return parser.parse_args(argv)


def _name(params: dict, key: str) -> str:
    """
    Return a non-empty interface name from the config.

    Parameters
    ----------
    params
        Flat parameter dict.
    key
        Dotted key.

    Returns
    -------
    str
        The name.

    Raises
    ------
    ValueError
        If the name is missing or empty.

    """
    name = params.get(key)
    if not isinstance(name, str) or not name:
        raise ValueError(f'{key} is missing or empty in common.yaml')
    return name


def _print_summary(outcomes: list[StationOutcome], stations: dict[str, Pose2D]) -> None:
    """
    Print one line per station attempted (odometry estimate, not an external measurement).

    Parameters
    ----------
    outcomes
        Results of drive_route.
    stations
        Station poses in the session frame.

    """
    print('\nSummary (odometry estimate, NOT an external measurement):')
    for outcome in outcomes:
        goal, final = stations[outcome.station], outcome.final
        if final is None:
            where = 'pose unknown'
        else:
            error_m = math.hypot(final.x - goal.x, final.y - goal.y)
            error_deg = abs(math.degrees(math.remainder(final.yaw - goal.yaw, 2.0 * math.pi)))
            where = (f'x {final.x:.2f} m, y {final.y:.2f} m, yaw {math.degrees(final.yaw):.0f} '
                     f'deg, error {error_m:.3f} m / {error_deg:.1f} deg')
        state = 'reached' if outcome.reached else f'NOT reached ({outcome.reason})'
        print(f'  {outcome.station}: {state}; {where}; restarts {outcome.restarts}')


if __name__ == '__main__':
    sys.exit(main())
