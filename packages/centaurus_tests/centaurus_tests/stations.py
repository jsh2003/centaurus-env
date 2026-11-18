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
Stations: named base poses relative to the loading zone, for the go_to_station tool (ADR-009).

Owner role: verification (Rico).

What it does (pure logic, no ROS):
    - load_parameter_files: merge ROS 2 parameter files ('/**: ros__parameters:') into one dict
      with dotted keys; a later file overrides an earlier one.
    - parse_stations / parse_route: read and check stations.* (config/stations.yaml) for a target.
      On target real the stations must be marked verified (VR-1: driven in the Digital Twin first).
    - SessionFrame: the base pose when the tool starts, with the robot standing on the
      loading-zone floor marks. Stations are expressed in it. It is NOT the task frame (that one
      is fixed again at every ExecuteTask start, CLAUDE.md §6) and has no front-tip offset.
    - plan_legs: straight legs only: turn on the spot to face the station, drive forward, turn to
      the station heading. Drives face forward so that the front LiDAR sees the path (ADR-010).
    - drive_route: drive a route station by station through a BaseDriver. After a failed leg
      (any reason: proximity stop, e-stop, watchdog, time limit) it asks the Operator; only after
      an explicit yes it replans from the MEASURED pose to the same station (SR-4: nothing moves
      after a stop until the operator restarts). The number of restarts per station is limited.

Called by: centaurus_tests.tools.go_to_station, test/test_stations.py.
Calls: math, re, yaml.

Units and frames: m, rad (YAML yaw in deg). Odometry frame = BaseStatus.header.frame_id, the
    frame of every MoveBase goal (ADR-007). Session frame as above. Pose2D and the conversions
    follow centaurus_base.core.geometry and centaurus_coordinator.core.task_frame; they are copied
    because centaurus_tests cannot depend on those packages (both test-depend on centaurus_tests).

Deliberately NOT done here: no path planning or obstacle avoidance (Spec V1.3 §6.3), no arm
    motion (base_interface refuses to drive unless the arm is in the transport posture, SR-6),
    no ROS calls (tools/go_to_station.py is the ROS adapter).
"""

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
import math
from pathlib import Path
import re
from typing import Any, Optional, Protocol

import yaml

LOADING_ZONE = 'loading_zone'
_NAME_PATTERN = re.compile(r'^[a-z][a-z0-9_]*$')


@dataclass(frozen=True)
class Pose2D:
    """
    Planar base pose.

    Attributes
    ----------
    x
        x [m].
    y
        y [m].
    yaw
        Heading [rad], counter-clockwise.

    """

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Tolerance:
    """
    Arrival tolerance used to skip legs that are not needed (FR-4 values from common.yaml).

    Attributes
    ----------
    position_m
        base.position_tolerance_m [m].
    yaw_rad
        base.yaw_tolerance_deg converted to [rad].

    """

    position_m: float
    yaw_rad: float


@dataclass(frozen=True)
class Leg:
    """
    One MoveBase goal of a station drive.

    Attributes
    ----------
    kind
        'turn' (on the spot) or 'drive' (straight, facing the station).
    goal
        Goal pose in the session frame.

    """

    kind: str
    goal: Pose2D


@dataclass(frozen=True)
class LegResult:
    """
    Outcome of one MoveBase goal.

    Attributes
    ----------
    success
        MoveBase result success (FR-4: within 10 cm and 5 deg).
    reason
        MoveBase result reason; empty on success.
    final
        Measured stop pose in the odometry frame, None if unknown (goal not accepted).

    """

    success: bool
    reason: str
    final: Optional[Pose2D]


@dataclass(frozen=True)
class StationOutcome:
    """
    Result of driving to one station of the route.

    Attributes
    ----------
    station
        Station name.
    reached
        True if every leg succeeded.
    restarts
        Number of operator restarts used for this station.
    final
        Measured pose in the session frame where the base stopped, None if unknown.
    reason
        Last failure reason; empty if reached.

    """

    station: str
    reached: bool
    restarts: int
    final: Optional[Pose2D]
    reason: str = ''


class BaseDriver(Protocol):
    """What drive_route needs from the base (ROS adapter: tools/go_to_station.RosBaseDriver)."""

    def current_pose(self) -> tuple[str, Pose2D]:
        """
        Return the odometry frame name and the latest measured base pose in it.

        Returns
        -------
        tuple
            (BaseStatus.header.frame_id, pose in that frame).

        """

    def move(self, frame_id: str, goal: Pose2D) -> LegResult:
        """
        Send one MoveBase goal and wait for its result.

        Parameters
        ----------
        frame_id
            Odometry frame of the goal.
        goal
            Goal pose in frame_id.

        Returns
        -------
        LegResult
            The MoveBase outcome.

        """


class Operator(Protocol):
    """The human at the keyboard (ROS tool: tools/go_to_station.ConsoleOperator)."""

    def report(self, text: str) -> None:
        """
        Show a progress line.

        Parameters
        ----------
        text
            The line to show.

        """

    def continue_after_failure(self, station: str, reason: str) -> bool:
        """
        Ask whether to restart and continue to the same station after a failed leg.

        Parameters
        ----------
        station
            Station the base was driving to.
        reason
            Failure reason from MoveBase.

        Returns
        -------
        bool
            True only after the operator explicitly confirmed the restart.

        """


class SessionFrame:
    """Base pose at tool start (loading-zone marks), expressed in the odometry frame."""

    def __init__(self, origin: Pose2D) -> None:
        """
        Fix the session frame.

        Parameters
        ----------
        origin
            Measured base pose in the odometry frame when the tool starts.

        """
        self.origin = origin
        self._cos, self._sin = math.cos(origin.yaw), math.sin(origin.yaw)

    def to_odom(self, pose: Pose2D) -> Pose2D:
        """
        Express a session-frame pose in the odometry frame.

        Parameters
        ----------
        pose
            Pose in the session frame.

        Returns
        -------
        Pose2D
            The pose in the odometry frame, yaw wrapped to (-pi, pi].

        """
        return Pose2D(self.origin.x + self._cos * pose.x - self._sin * pose.y,
                      self.origin.y + self._sin * pose.x + self._cos * pose.y,
                      wrap_angle(pose.yaw + self.origin.yaw))

    def from_odom(self, pose: Pose2D) -> Pose2D:
        """
        Express an odometry-frame pose in the session frame.

        Parameters
        ----------
        pose
            Pose in the odometry frame.

        Returns
        -------
        Pose2D
            The pose in the session frame, yaw wrapped to (-pi, pi].

        """
        dx, dy = pose.x - self.origin.x, pose.y - self.origin.y
        return Pose2D(self._cos * dx + self._sin * dy, -self._sin * dx + self._cos * dy,
                      wrap_angle(pose.yaw - self.origin.yaw))


def wrap_angle(angle: float) -> float:
    """
    Wrap an angle to (-pi, pi].

    Parameters
    ----------
    angle
        Angle [rad].

    Returns
    -------
    float
        The same direction in (-pi, pi] [rad].

    """
    wrapped = math.remainder(angle, 2.0 * math.pi)
    return math.pi if wrapped == -math.pi else wrapped


def load_parameter_files(paths: Iterable[Path]) -> dict[str, Any]:
    """
    Merge ROS 2 parameter files into one dict with dotted keys.

    Parameters
    ----------
    paths
        Parameter files in load order; later files override earlier keys.

    Returns
    -------
    dict
        Dotted key -> value, e.g. {'stations.names': ['loading_zone', 'test_zone']}.

    Raises
    ------
    OSError
        If a file cannot be read.
    ValueError
        If a file has no '/**: ros__parameters:' section.

    """
    merged: dict[str, Any] = {}
    for path in paths:
        content = yaml.safe_load(Path(path).read_text())
        section = content.get('/**', {}) if isinstance(content, dict) else {}
        parameters = section.get('ros__parameters') if isinstance(section, dict) else None
        if not isinstance(parameters, dict):
            raise ValueError(f"{path}: no '/**: ros__parameters:' section")
        merged.update(_flatten(parameters, ''))
    return merged


def parse_stations(params: Mapping[str, Any], target: str) -> dict[str, Pose2D]:
    """
    Read and check the stations (stations.* keys) for a target.

    Parameters
    ----------
    params
        Flat parameter dict (load_parameter_files).
    target
        'sim' or 'real'.

    Returns
    -------
    dict
        Station name -> pose in the session frame, in the order of stations.names.

    Raises
    ------
    ValueError
        Listing every problem, one per line.

    """
    problems = []
    if target not in ('sim', 'real'):
        problems.append(f"target {target!r} must be 'sim' or 'real'")
    names = params.get('stations.names')
    if not isinstance(names, Sequence) or isinstance(names, str) or not names:
        raise ValueError('stations.names must be a non-empty list of station names')
    max_distance = params.get('stations.max_distance_m')
    if not _is_number(max_distance) or not max_distance > 0.0:
        problems.append(f'stations.max_distance_m = {max_distance!r} must be > 0')
        max_distance = math.inf
    stations: dict[str, Pose2D] = {}
    for name in names:
        if not isinstance(name, str) or not _NAME_PATTERN.match(name):
            problems.append(f'station name {name!r} must match [a-z][a-z0-9_]*')
            continue
        if name in stations:
            problems.append(f'station {name!r} is listed twice in stations.names')
            continue
        values = []
        for field in ('x_m', 'y_m', 'yaw_deg'):
            key = f'stations.{name}.{field}'
            value = params.get(key)
            if value is None:
                problems.append(f'{key} is missing')
            elif not _is_number(value):
                problems.append(f'{key} = {value!r} is not a finite number')
            else:
                values.append(float(value))
        if len(values) < 3:
            continue
        pose = Pose2D(values[0], values[1], math.radians(values[2]))
        distance = math.hypot(pose.x, pose.y)
        if distance > max_distance:
            problems.append(f'station {name!r} is {distance:.2f} m from the loading zone > '
                            f'stations.max_distance_m = {max_distance:.2f} m')
        stations[name] = pose
    if LOADING_ZONE not in names:
        problems.append(f'stations.names must contain {LOADING_ZONE!r} (start and end of a '
                        'session)')
    elif LOADING_ZONE in stations and stations[LOADING_ZONE] != Pose2D(0.0, 0.0, 0.0):
        problems.append(f'{LOADING_ZONE} must be the origin (0, 0, 0) of the session frame')
    if target == 'real' and params.get('stations.verified') is not True:
        problems.append('stations.verified is not true: drive every station in the Digital Twin '
                        'first and mark it on the lab floor inside the safety zone (VR-1)')
    if problems:
        raise ValueError('\n'.join(problems))
    return stations


def parse_route(text: str, stations: Mapping[str, Pose2D]) -> list[str]:
    """
    Parse a comma-separated route such as 'test_zone,loading_zone'.

    Parameters
    ----------
    text
        Station names separated by commas.
    stations
        Known stations (parse_stations).

    Returns
    -------
    list
        The station names in driving order.

    Raises
    ------
    ValueError
        If the route is empty or names an unknown station.

    """
    route = [name.strip() for name in text.split(',') if name.strip()]
    if not route:
        raise ValueError('route is empty')
    unknown = ', '.join(name for name in route if name not in stations)
    if unknown:
        known = ', '.join(stations)
        raise ValueError(f'unknown station(s) {unknown}; known: {known}')
    return route


def plan_legs(current: Pose2D, goal: Pose2D, tolerance: Tolerance) -> list[Leg]:
    """
    Plan the straight legs from the current pose to a station (both in the session frame).

    Parameters
    ----------
    current
        Measured base pose.
    goal
        Station pose.
    tolerance
        Legs whose goal lies within this tolerance of the pose before them are left out.

    Returns
    -------
    list
        Up to three legs: turn to face the station, drive to it facing it, turn to its heading.
        Empty if the base already stands at the station.

    """
    legs = []
    x, y, heading = current.x, current.y, current.yaw
    if math.hypot(goal.x - x, goal.y - y) > tolerance.position_m:
        facing = math.atan2(goal.y - y, goal.x - x)
        if abs(wrap_angle(facing - heading)) > tolerance.yaw_rad:
            legs.append(Leg('turn', Pose2D(x, y, facing)))
        legs.append(Leg('drive', Pose2D(goal.x, goal.y, facing)))
        x, y, heading = goal.x, goal.y, facing
    if abs(wrap_angle(goal.yaw - heading)) > tolerance.yaw_rad:
        legs.append(Leg('turn', Pose2D(x, y, wrap_angle(goal.yaw))))
    return legs


def drive_route(driver: BaseDriver, operator: Operator, frame: SessionFrame, odom_frame_id: str,
                stations: Mapping[str, Pose2D], route: Sequence[str], tolerance: Tolerance,
                max_restarts: int) -> list[StationOutcome]:
    """
    Drive to each station of the route in turn; restart only on the operator's answer.

    Parameters
    ----------
    driver
        Access to the base (MoveBase, BaseStatus).
    operator
        The human who confirms every restart.
    frame
        Session frame fixed at tool start.
    odom_frame_id
        Odometry frame name at tool start; a different frame later ends the route.
    stations
        Station poses in the session frame.
    route
        Station names in driving order.
    tolerance
        Arrival tolerance (FR-4) used to skip unnecessary legs.
    max_restarts
        Restarts allowed per station; after that the route ends without asking.

    Returns
    -------
    list
        One StationOutcome per station attempted; the route ends at the first station that is
        not reached.

    """
    outcomes = []
    for name in route:
        restarts = 0
        while True:
            frame_id, pose = driver.current_pose()
            if frame_id != odom_frame_id:
                outcomes.append(StationOutcome(
                    name, False, restarts, None,
                    f'odometry frame changed from {odom_frame_id!r} to {frame_id!r}: the session '
                    'frame is no longer valid; put the robot on the loading-zone marks and start '
                    'the tool again'))
                return outcomes
            final = frame.from_odom(pose)
            failure = ''
            for leg in plan_legs(final, stations[name], tolerance):
                operator.report(f'{name}: {leg.kind} to x {leg.goal.x:.2f} m, y {leg.goal.y:.2f} '
                                f'm, yaw {math.degrees(leg.goal.yaw):.0f} deg')
                result = driver.move(odom_frame_id, frame.to_odom(leg.goal))
                final = frame.from_odom(result.final) if result.final is not None else None
                if not result.success:
                    failure = result.reason or 'MoveBase failed without a reason'
                    break
            if not failure:
                outcomes.append(StationOutcome(name, True, restarts, final))
                operator.report(f'{name}: reached ({_pose_text(final)}, odometry estimate)')
                break
            operator.report(f'{name}: stopped: {failure}')
            if restarts >= max_restarts or not operator.continue_after_failure(name, failure):
                outcomes.append(StationOutcome(name, False, restarts, final, failure))
                return outcomes
            restarts += 1
    return outcomes


def _pose_text(pose: Optional[Pose2D]) -> str:
    """
    Format a pose for the operator.

    Parameters
    ----------
    pose
        Pose in the session frame, or None.

    Returns
    -------
    str
        For example 'x 1.00 m, y 0.00 m, yaw 0 deg', or 'pose unknown'.

    """
    if pose is None:
        return 'pose unknown'
    return f'x {pose.x:.2f} m, y {pose.y:.2f} m, yaw {math.degrees(pose.yaw):.0f} deg'


def _is_number(value: Any) -> bool:
    """
    Return True for a finite int or float (bool excluded).

    Parameters
    ----------
    value
        Value to test.

    Returns
    -------
    bool
        True if value is a finite number.

    """
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _flatten(tree: Mapping[str, Any], prefix: str) -> dict[str, Any]:
    """
    Flatten nested parameter dicts to dotted keys.

    Parameters
    ----------
    tree
        Nested dict.
    prefix
        Key prefix ('' at the top).

    Returns
    -------
    dict
        Dotted key -> leaf value.

    """
    flat: dict[str, Any] = {}
    for key, value in tree.items():
        dotted = f'{prefix}.{key}' if prefix else str(key)
        if isinstance(value, dict):
            flat.update(_flatten(value, dotted))
        else:
            flat[dotted] = value
    return flat
