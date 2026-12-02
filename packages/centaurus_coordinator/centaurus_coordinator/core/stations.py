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
Stations: home, named places and routes inside the marked zone, as ExecuteTask goals (ADR-015).

Owner role: verification / safety (Rico), with the coordinator owners (Hof, Lartey) as reviewers.

What it does (pure logic, no ROS):
    - parse_stations: read stations.* (config/stations.yaml) into a StationsConfig and refuse
      anything incomplete with a reason. 'home' is reserved: the base pose stored by `home-set`.
    - Home frame: the base pose (odometry) stored by `home-set` while the robot stands on the home
      floor marks.
      It is a TaskFrame fixed once (task_frame.fix_task_frame), whereas the ExecuteTask task frame
      is fixed again at every task start (ADR-013). Stations are expressed in the home frame.
    - plan_goal: convert one station into the task frame of the moment the goal is sent.
      A 'base' station (and home) becomes an ExecuteTask base_only goal; a 'reach' station a full
      task. It predicts the base goal with the same splitter as task_server and refuses goals whose
      base pose leaves the base area (the taped zone minus the arm margin of the guidelines).
    - check_unmoved: refuse when the robot moved, or the odometry was reset, since the last command
      (then the stored home is no longer valid: re-home on the floor marks).
    - check_task_ready: refuse unless TaskStatus is fresh, IDLE and no reset is required (SR-4).
      This module NEVER resets anything.
    - run_route: send the stations one by one through a StationDriver; stop at the first failure.

Called by: centaurus_coordinator.stations_tool (ROS adapter), test/test_stations.py.
Calls: task_frame, target_splitter, result.

Frames and units: m, rad (YAML angles in deg). Odometry frame = BaseStatus.header.frame_id. Home
    frame = base_link at `home-set`, z = floor. Task frame = ADR-013 (fixed at each goal).

Deliberately NOT done here: no path planning or obstacle avoidance (Spec V1.4 §6.3: the base drives
    a straight line between two base poses), no localisation (odometry only, drift accumulates),
    no reset, no operator heartbeat (the laptop's operator_heartbeat node is the only source).
"""

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
import math
import re
from typing import Any, Optional, Protocol

from centaurus_coordinator.core import task_frame
from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.target_splitter import (compute_base_goal, MODE_BASE_ONLY,
                                                        MODE_FULL, SplitterConfig, TaskTarget)
from centaurus_coordinator.core.task_frame import Pose2D

HOME = 'home'  # reserved station name: the base pose stored by `home-set`
KINDS = ('base', 'reach')
_NAME_PATTERN = re.compile(r'^[a-z][a-z0-9_]*$')
AXIS_UNIT_TOLERANCE = 1e-3  # allowed | |axis| - 1 | of a reach station tool axis


@dataclass(frozen=True)
class Station:
    """
    One named place, in the home frame.

    Attributes
    ----------
    name
        Station name (lower case, digits, underscores).
    kind
        'base': base_link pose (arm stays in transport); 'reach': end-effector target.
    pose
        kind 'base': base_link goal (x, y [m], heading [rad]). kind 'reach': unused (None).
    position_m
        kind 'reach': end-effector target (x, y, z) [m], z above the floor. Else None.
    tool_axis
        kind 'reach': tool axis, unit vector, home frame. Else None.

    """

    name: str
    kind: str
    pose: Optional[Pose2D] = None
    position_m: Optional[tuple[float, float, float]] = None
    tool_axis: Optional[tuple[float, float, float]] = None


@dataclass(frozen=True)
class BaseArea:
    """
    Rectangle in the home frame that every base_link goal must stay inside [m].

    The base drives straight lines; a straight line between two points of a rectangle stays inside
    it, so checking the goal (and the start) is enough. Fill it from the taped zone minus the arm
    margin of the extended guidelines v1.0 (about 1.65 m around every base_link position).

    Attributes
    ----------
    x_min_m, x_max_m, y_min_m, y_max_m
        Bounds [m], inclusive.

    """

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float

    def contains(self, x: float, y: float) -> bool:
        """
        Return True if (x, y) lies inside the rectangle (NaN is never inside).

        Parameters
        ----------
        x, y
            Point in the home frame [m].

        Returns
        -------
        bool
            True inside or on the border.

        """
        return self.x_min_m <= x <= self.x_max_m and self.y_min_m <= y <= self.y_max_m


@dataclass(frozen=True)
class StationsConfig:
    """
    Everything parse_stations read from stations.*.

    Attributes
    ----------
    stations
        Name -> Station, including 'home' (base pose (0, 0, 0)).
    base_area
        Allowed base_link area in the home frame.
    verified
        True only after the stations ran in the Digital Twin and were marked inside the taped zone
        (VR-1); the real robot is refused while False.
    unmoved_tolerance_m
        Allowed base displacement between two commands [m] (check_unmoved).
    unmoved_tolerance_deg
        Allowed heading change between two commands [deg].

    """

    stations: dict[str, Station]
    base_area: BaseArea
    verified: bool
    unmoved_tolerance_m: float
    unmoved_tolerance_deg: float


@dataclass
class Session:
    """
    State kept between two commands of the tool (saved to a file by the ROS adapter).

    Attributes
    ----------
    target
        'sim' or 'real'.
    frame_id
        Odometry frame of BaseStatus when home was set.
    home
        base_link pose at `home-set`, odometry frame.
    last
        base_link pose after the last command (odometry frame), for check_unmoved.

    """

    target: str
    frame_id: str
    home: Pose2D
    last: Pose2D

    def to_dict(self) -> dict[str, Any]:
        """
        Return a YAML-friendly dict.

        Returns
        -------
        dict[str, Any]
            Plain types only.

        """
        return {'target': self.target, 'frame_id': self.frame_id,
                'home': [self.home.x, self.home.y, self.home.yaw],
                'last': [self.last.x, self.last.y, self.last.yaw]}

    @staticmethod
    def from_dict(data: Mapping[str, Any]) -> Result:
        """
        Rebuild a Session from to_dict() output; refuse anything incomplete.

        Parameters
        ----------
        data
            Loaded session file content.

        Returns
        -------
            Ok(Session) or Refused(reason).

        """
        try:
            home = Pose2D(*(float(v) for v in data['home']))
            last = Pose2D(*(float(v) for v in data['last']))
            return Ok(Session(str(data['target']), str(data['frame_id']), home, last))
        except (KeyError, TypeError, ValueError) as error:
            return Refused(f'session file unusable ({error!r}): run `home-set` again')


@dataclass(frozen=True)
class GoalPlan:
    """
    One ExecuteTask goal ready to send, plus what the operator is shown.

    Attributes
    ----------
    station
        The station.
    mode
        ExecuteTask.mode (MODE_BASE_ONLY or MODE_FULL).
    position_m
        Target position in the CURRENT task frame (base_only: z = 0).
    tool_axis
        Full task: tool axis in the current task frame. Base_only: None.
    yaw
        Base_only: heading in the current task frame [rad]. Full task: None.
    base_goal_home
        Predicted base_link goal in the home frame (the one the zone check used).
    start_home
        Base pose in the home frame when the plan was made.

    """

    station: Station
    mode: str
    position_m: tuple[float, float, float]
    tool_axis: Optional[tuple[float, float, float]]
    yaw: Optional[float]
    base_goal_home: Pose2D
    start_home: Pose2D

    def describe(self) -> str:
        """
        Return one line for the operator: what moves, where, how far.

        Returns
        -------
        str
            E.g. "go table_a (reach: end effector (1.20, 0.00, 0.60) m from home, arm moves at
            the end); base from (0.00, 0.00) to about (0.49, 0.00) m, 0.49 m".

        """
        s = self.station
        g, a = self.base_goal_home, self.start_home
        distance = math.hypot(g.x - a.x, g.y - a.y)
        if s.kind == 'reach':
            what = (f'reach: end effector ({_num(s.position_m[0])}, {_num(s.position_m[1])}, '
                    f'{_num(s.position_m[2])}) m from home, arm moves at the end')
        else:
            what = 'base only: arm stays in transport'
        return (f'go {s.name} ({what}); base from ({_num(a.x)}, {_num(a.y)}) to about '
                f'({_num(g.x)}, {_num(g.y)}) m, heading {_num(math.degrees(g.yaw), 0)} deg, '
                f'{_num(distance)} m')


def _num(value: float, digits: int = 2) -> str:
    """Format a number without printing '-0.00' for tiny negative values."""
    return f'{round(value, digits) + 0.0:.{digits}f}'


@dataclass(frozen=True)
class TaskReadiness:
    """
    What check_task_ready needs from the latest TaskStatus.

    Attributes
    ----------
    age_s
        Age of the latest TaskStatus [s] (inf if none).
    state
        TaskStatus.state.
    reset_required
        TaskStatus.reset_required.
    message
        TaskStatus.message (shown with a refusal).

    """

    age_s: float
    state: str
    reset_required: bool
    message: str = ''


@dataclass(frozen=True)
class GoalOutcome:
    """
    Result of one ExecuteTask goal as the driver saw it.

    Attributes
    ----------
    success
        ExecuteTask result success.
    reason
        ExecuteTask result reason (or why the goal never ran).
    final_state
        TaskStatus.state after the goal ('DONE', 'FAILED', 'STOP', ...).
    position_error_m, orientation_error_deg
        Logged self-estimates of the result (NaN = none).

    """

    success: bool
    reason: str
    final_state: str = ''
    position_error_m: float = math.nan
    orientation_error_deg: float = math.nan


class StationDriver(Protocol):
    """What run_route needs from the robot side (ROS adapter or a test fake)."""

    def base_pose(self) -> tuple[str, Pose2D]:
        """Return (odometry frame_id, base_link pose) of the latest BaseStatus."""

    def task_readiness(self) -> TaskReadiness:
        """Return the latest TaskStatus as a TaskReadiness."""

    def execute(self, plan: GoalPlan) -> GoalOutcome:
        """Send the plan as ExecuteTask, wait for the result (cancel on operator interrupt)."""


@dataclass
class RouteOutcome:
    """
    Outcome of run_route.

    Attributes
    ----------
    completed
        Station names reached, in order.
    stopped_at
        Name of the station where the route stopped ('' if it completed).
    reason
        Why it stopped ('' if completed).
    remaining
        Names not reached yet, starting with the one that stopped (for a restart command).
    outcomes
        GoalOutcome per sent goal.

    """

    completed: list[str] = field(default_factory=list)
    stopped_at: str = ''
    reason: str = ''
    remaining: list[str] = field(default_factory=list)
    outcomes: list[GoalOutcome] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """
        Return True if every station was reached.

        Returns
        -------
        bool
            True if the route completed.

        """
        return not self.stopped_at


# ---------------------------------------------------------------------------- parsing


def _number(params: Mapping[str, Any], key: str, problems: list[str]) -> float:
    """Return params[key] as a finite float, or NaN after appending a problem."""
    value = params.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(float(value)):
        problems.append(f'{key}: finite number required, got {value!r}')
        return math.nan
    return float(value)


def parse_stations(params: Mapping[str, Any]) -> Result:
    """
    Read stations.* (flat dotted keys) into a StationsConfig, or refuse with every problem.

    Parameters
    ----------
    params
        Flat parameters, e.g. config_schema.flatten of stations.yaml's ros__parameters.

    Returns
    -------
        Ok(StationsConfig) or Refused('stations.yaml: <problem>; <problem>; ...').

    """
    problems: list[str] = []
    verified = params.get('stations.verified')
    if not isinstance(verified, bool):
        problems.append(f'stations.verified: true or false required, got {verified!r}')
    area = BaseArea(*(_number(params, f'stations.base_area.{k}', problems)
                      for k in ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m')))
    if area.x_min_m > area.x_max_m or area.y_min_m > area.y_max_m:
        problems.append('stations.base_area: min above max')
    if not area.contains(0.0, 0.0):
        problems.append('stations.base_area must contain home (0, 0)')
    tol_m = _number(params, 'stations.unmoved_tolerance_m', problems)
    tol_deg = _number(params, 'stations.unmoved_tolerance_deg', problems)
    names = params.get('stations.names')
    stations = {HOME: Station(HOME, 'base', pose=Pose2D(0.0, 0.0, 0.0))}
    if not isinstance(names, (list, tuple)):
        problems.append(f'stations.names: list required, got {names!r}')
        names = []
    for name in names:
        prefix = f'stations.{name}'
        if not isinstance(name, str) or not _NAME_PATTERN.match(name):
            problems.append(f'station name {name!r}: lower case letters, digits, _ only')
            continue
        if name == HOME or name in stations:
            problems.append(f'station {name!r}: reserved or listed twice')
            continue
        kind = params.get(f'{prefix}.kind')
        if kind not in KINDS:
            problems.append(f'{prefix}.kind: one of {KINDS}, got {kind!r}')
            continue
        x = _number(params, f'{prefix}.x_m', problems)
        y = _number(params, f'{prefix}.y_m', problems)
        if kind == 'base':
            yaw = math.radians(_number(params, f'{prefix}.yaw_deg', problems))
            stations[name] = Station(name, kind, pose=Pose2D(x, y, yaw))
            if not area.contains(x, y):
                problems.append(f'{prefix}: ({x:.2f}, {y:.2f}) m outside stations.base_area')
            continue
        z = _number(params, f'{prefix}.z_m', problems)
        axis = params.get(f'{prefix}.tool_axis')
        if (not isinstance(axis, (list, tuple)) or len(axis) != 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in axis)):
            problems.append(f'{prefix}.tool_axis: [x, y, z] required, got {axis!r}')
            continue
        norm = math.sqrt(sum(float(v) ** 2 for v in axis))
        if not abs(norm - 1.0) <= AXIS_UNIT_TOLERANCE:
            problems.append(f'{prefix}.tool_axis: unit vector required, |axis| = {norm:.3f}')
            continue
        stations[name] = Station(name, kind, position_m=(x, y, z),
                                 tool_axis=tuple(float(v) for v in axis))
    if problems:
        return Refused('stations.yaml: ' + '; '.join(problems))
    return Ok(StationsConfig(stations, area, verified, tol_m, tol_deg))


def parse_route(text: str, config: StationsConfig) -> Result:
    """
    Turn 'a,b,home' into ['a', 'b', 'home']; refuse unknown names and empty routes.

    Parameters
    ----------
    text
        Comma-separated station names.
    config
        Parsed stations.

    Returns
    -------
        Ok(list of names) or Refused(reason naming the known stations).

    """
    names = [n.strip() for n in text.split(',') if n.strip()]
    if not names:
        return Refused('empty route')
    unknown = [n for n in names if n not in config.stations]
    if unknown:
        return Refused(f'unknown station(s) {unknown}; known: {sorted(config.stations)}')
    return Ok(names)


# ---------------------------------------------------------------------------- checks


def check_target_allowed(config: StationsConfig, target: str) -> Result:
    """
    Refuse the real robot while the stations are not verified in the Digital Twin (VR-1).

    Parameters
    ----------
    config
        Parsed stations.
    target
        'sim' or 'real'.

    Returns
    -------
        Ok() or Refused(reason).

    """
    if target == 'real' and not config.verified:
        return Refused('stations.verified is false: run every station and route in the Digital '
                       'Twin with this file first, mark them inside the taped zone, then set it '
                       'true (VR-1)')
    return Ok()


def check_task_ready(status: TaskReadiness, status_timeout_s: float) -> Result:
    """
    Refuse unless TaskStatus is fresh, IDLE and no reset is required. Never resets (SR-4).

    Parameters
    ----------
    status
        Latest TaskStatus.
    status_timeout_s
        Maximum age of TaskStatus [s] (task.status_timeout_s).

    Returns
    -------
        Ok() or Refused(reason).

    """
    if not status.age_s <= status_timeout_s:
        return Refused(f'no fresh TaskStatus (age {status.age_s:.1f} s): is task_server running? '
                       '(SR-5)')
    if status.reset_required:
        return Refused(f'reset required after STOP ({status.message!r}): check the robot, then '
                       'the operator calls /centaurus/reset; this tool never resets (SR-4)')
    if status.state not in ('IDLE', 'DONE', 'FAILED'):
        return Refused(f'task_server is busy (state {status.state})')
    return Ok()


def check_unmoved(session: Session, frame_id: str, current: Pose2D,
                  config: StationsConfig) -> Result:
    """
    Refuse when the robot moved or the odometry was reset since the last command.

    Both make the stored home wrong. The only way back is to stand the robot on the home floor
    marks and run `home-set` again.

    Parameters
    ----------
    session
        Saved session (home and last pose).
    frame_id
        Odometry frame of the current BaseStatus.
    current
        Current base pose (odometry frame).
    config
        Parsed stations (tolerances).

    Returns
    -------
        Ok() or Refused(reason).

    """
    if frame_id != session.frame_id:
        return Refused(f"odometry frame is '{frame_id}', home was set in '{session.frame_id}': "
                       'run `home-set` again on the floor marks')
    moved = math.hypot(current.x - session.last.x, current.y - session.last.y)
    turned = abs(math.degrees(math.remainder(current.yaw - session.last.yaw, 2.0 * math.pi)))
    if not (moved <= config.unmoved_tolerance_m and turned <= config.unmoved_tolerance_deg):
        return Refused(f'the base moved {moved:.2f} m / {turned:.1f} deg since the last command '
                       '(pushed, driven by hand, or odometry reset): home is no longer valid. '
                       'Stand the robot on the home floor marks and run `home-set` again')
    return Ok()


# ---------------------------------------------------------------------------- planning


def _rotate(vector: tuple[float, float, float], angle: float) -> tuple[float, float, float]:
    """Rotate a 3D vector about z by angle [rad]."""
    c, s = math.cos(angle), math.sin(angle)
    return (c * vector[0] - s * vector[1], s * vector[0] + c * vector[1], vector[2])


def plan_goal(station: Station, session: Session, current: Pose2D, config: StationsConfig,
              splitter: SplitterConfig) -> Result:
    """
    Convert a station into an ExecuteTask goal in the task frame fixed at `current` (ADR-013).

    Parameters
    ----------
    station
        Station to go to (home frame).
    session
        Saved session (home pose).
    current
        Current base pose, odometry frame (= the task frame origin when the goal starts).
    config
        Parsed stations (base area).
    splitter
        Same geometry parameters as task_server, to predict the base goal of a reach station.

    Returns
    -------
        Ok(GoalPlan) or Refused(reason): unreachable for the splitter (FR-3) or base goal outside
        the base area.

    """
    home = task_frame.fix_task_frame(session.home)
    now = task_frame.fix_task_frame(current)
    start_home = task_frame.odom_to_task(current, home)
    if station.kind == 'base':
        goal_task = task_frame.odom_to_task(task_frame.task_to_odom(station.pose, home), now)
        base_goal_home = station.pose
        plan = GoalPlan(station, MODE_BASE_ONLY, (goal_task.x, goal_task.y, 0.0), None,
                        goal_task.yaw, base_goal_home, start_home)
    else:
        x, y, z = station.position_m
        point = task_frame.odom_to_task(task_frame.task_to_odom(Pose2D(x, y, 0.0), home), now)
        axis = _rotate(station.tool_axis, home.origin.yaw - now.origin.yaw)
        target = TaskTarget((point.x, point.y, z), axis)
        predicted = compute_base_goal(target, Pose2D(0.0, 0.0, 0.0), splitter)
        if not predicted.ok:
            return Refused(f'{station.name}: {predicted.reason}')
        base_goal_home = task_frame.odom_to_task(task_frame.task_to_odom(predicted.value, now),
                                                 home)
        plan = GoalPlan(station, MODE_FULL, target.position_m, axis, None, base_goal_home,
                        start_home)
    if not config.base_area.contains(base_goal_home.x, base_goal_home.y):
        a = config.base_area
        return Refused(f'{station.name}: base goal ({base_goal_home.x:.2f}, '
                       f'{base_goal_home.y:.2f}) m (home frame) outside the base area '
                       f'x {a.x_min_m:.2f} .. {a.x_max_m:.2f}, y {a.y_min_m:.2f} .. '
                       f'{a.y_max_m:.2f} m (taped zone minus the arm margin)')
    return Ok(plan)


# ---------------------------------------------------------------------------- route


def run_route(names: Sequence[str], config: StationsConfig, session: Session,
              splitter: SplitterConfig, driver: StationDriver, status_timeout_s: float,
              confirm: Callable[[GoalPlan], bool],
              on_stopped: Callable[[Pose2D], None]) -> RouteOutcome:
    """
    Send the stations one by one; each starts only after the previous one is DONE.

    Before every goal: same odometry frame and an unmoved base since the last command
    (check_unmoved), task_server ready (check_task_ready), plan inside the base area (plan_goal),
    then confirm(plan). After every goal, on_stopped(measured pose) is called whatever the result,
    so the next command starts from where the robot really stands. The first failure, refusal or
    missing confirmation stops the route; nothing is retried and nothing is reset (SR-4).

    Parameters
    ----------
    names
        Station names in order.
    config
        Parsed stations.
    session
        Saved session; session.last is updated after every goal.
    splitter
        Geometry for plan_goal.
    driver
        Robot side.
    status_timeout_s
        Maximum TaskStatus age [s].
    confirm
        Operator confirmation per goal (always True in the Digital Twin).
    on_stopped
        Called with the measured base pose (odometry) after every goal (saves the session).

    Returns
    -------
    RouteOutcome
        Completed names, or where and why it stopped and what remains.

    """
    outcome = RouteOutcome()
    for index, name in enumerate(names):
        frame_id, current = driver.base_pose()
        plan = check_unmoved(session, frame_id, current, config)
        if plan.ok:
            plan = check_task_ready(driver.task_readiness(), status_timeout_s)
        if plan.ok:
            plan = plan_goal(config.stations[name], session, current, config, splitter)
        if plan.ok and not confirm(plan.value):
            plan = Refused('not confirmed by the operator')
        if not plan.ok:
            return _stopped(outcome, names, index, plan.reason)
        result = driver.execute(plan.value)
        outcome.outcomes.append(result)
        _, stopped = driver.base_pose()
        session.last = stopped
        on_stopped(stopped)
        if not result.success:
            return _stopped(outcome, names, index,
                            f'{result.final_state or "failed"}: {result.reason}')
        outcome.completed.append(name)
    return outcome


def _stopped(outcome: RouteOutcome, names: Sequence[str], index: int,
             reason: str) -> RouteOutcome:
    """Mark the route as stopped at names[index] with reason; the rest is remaining."""
    outcome.stopped_at = names[index]
    outcome.reason = reason
    outcome.remaining = list(names[index:])
    return outcome
