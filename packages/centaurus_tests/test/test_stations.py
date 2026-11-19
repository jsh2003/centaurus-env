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
L1 tests for centaurus_tests.stations, the logic of the go_to_station lab tool (ADR-009).

The module is implemented, so these tests are active (no xfail). The route tests use a fake
BaseDriver (pose jumps to the goal, or stops part of the way with a reason) and a fake Operator
(scripted answers), so the restart behaviour is tested without ROS.
Edge cases: shipped stations.yaml refused on real while unverified, loading zone not at the
origin, station too far, bad names, station behind the robot, already there, odometry frame
change, operator abort, restart limit.

Called by: pytest (colcon test). Calls: centaurus_tests.stations, config/stations.yaml.
Units and frames: m, rad (YAML yaw in deg); odometry frame vs session frame.
Deliberately NOT done here: no ROS (L1); the ROS adapter in tools/go_to_station.py is run by
    humans only.

Owner role: verification (Rico) (module under test), reviewed by the base owner (Lartey).
"""

import math
from pathlib import Path

from centaurus_tests.stations import (drive_route, LegResult, load_parameter_files,
                                      LOADING_ZONE, parse_route, parse_stations, plan_legs,
                                      Pose2D, SessionFrame, Tolerance)
import pytest

STATIONS_YAML = Path(__file__).resolve().parents[1] / 'config' / 'stations.yaml'
TOLERANCE = Tolerance(position_m=0.10, yaw_rad=math.radians(5.0))
ODOM = 'odom'


def station_params(**changes) -> dict:
    """Return a valid flat stations.* dict with some keys replaced (None removes a key)."""
    params = {
        'stations.verified': True,
        'stations.names': [LOADING_ZONE, 'test_zone'],
        'stations.max_distance_m': 5.0,
        'stations.loading_zone.x_m': 0.0, 'stations.loading_zone.y_m': 0.0,
        'stations.loading_zone.yaw_deg': 0.0,
        'stations.test_zone.x_m': 2.0, 'stations.test_zone.y_m': 1.0,
        'stations.test_zone.yaw_deg': 90.0}
    for key, value in changes.items():
        key = 'stations.' + key.replace('__', '.')
        if value is None:
            params.pop(key)
        else:
            params[key] = value
    return params


class FakeDriver:
    """BaseDriver double: each move either reaches the goal or stops part of the way."""

    def __init__(self, start: Pose2D, script=()):
        self.pose = start
        self.frame_id = ODOM
        self.script = list(script)  # per move: None = success, (reason, fraction) = failure
        self.goals = []

    def current_pose(self):
        return self.frame_id, self.pose

    def move(self, frame_id, goal):
        assert frame_id == ODOM
        self.goals.append(goal)
        outcome = self.script.pop(0) if self.script else None
        if outcome is None:
            self.pose = goal
            return LegResult(True, '', goal)
        reason, fraction = outcome
        self.pose = Pose2D(self.pose.x + fraction * (goal.x - self.pose.x),
                           self.pose.y + fraction * (goal.y - self.pose.y), self.pose.yaw)
        return LegResult(False, reason, self.pose)


class FakeOperator:
    """Operator double with scripted answers after a failure."""

    def __init__(self, answers=()):
        self.answers = list(answers)
        self.asked = []
        self.lines = []

    def report(self, text):
        self.lines.append(text)

    def continue_after_failure(self, station, reason):
        self.asked.append((station, reason))
        return self.answers.pop(0) if self.answers else False


def test_parameter_files_are_merged_and_flattened(tmp_path):
    """Merge ROS 2 parameter files into dotted keys; a later file overrides an earlier one."""
    first, second = tmp_path / 'a.yaml', tmp_path / 'b.yaml'
    first.write_text('/**:\n  ros__parameters:\n    base:\n      a: 1\n      b: 2\n')
    second.write_text('/**:\n  ros__parameters:\n    base:\n      b: 3\n')
    assert load_parameter_files([first, second]) == {'base.a': 1, 'base.b': 3}


def test_parameter_file_without_wildcard_section_is_refused(tmp_path):
    """Refuse a file that is not a '/**: ros__parameters:' parameter file."""
    path = tmp_path / 'bad.yaml'
    path.write_text('stations:\n  names: [loading_zone]\n')
    with pytest.raises(ValueError, match='ros__parameters'):
        load_parameter_files([path])


def test_shipped_stations_file_works_in_sim_and_is_refused_on_real():
    """
    Accept the shipped stations.yaml in sim and refuse it on real while unverified.

    Requirement: VR-1 (every station driven in the Digital Twin first).
    """
    params = load_parameter_files([STATIONS_YAML])
    stations = parse_stations(params, 'sim')
    assert stations[LOADING_ZONE] == Pose2D(0.0, 0.0, 0.0)
    assert params['stations.verified'] is False
    with pytest.raises(ValueError, match='VR-1'):
        parse_stations(params, 'real')


def test_verified_stations_are_accepted_on_real():
    """Accept verified stations on real and convert the yaw from deg to rad."""
    stations = parse_stations(station_params(), 'real')
    assert stations['test_zone'].x == pytest.approx(2.0)
    assert stations['test_zone'].yaw == pytest.approx(math.pi / 2)


@pytest.mark.parametrize('changes, word', [
    ({'names': ['test_zone']}, LOADING_ZONE),
    ({'loading_zone__x_m': 0.2}, 'origin'),
    ({'test_zone__x_m': 6.0}, 'max_distance_m'),
    ({'test_zone__y_m': math.nan}, 'stations.test_zone.y_m'),
    ({'test_zone__yaw_deg': None}, 'stations.test_zone.yaw_deg'),
    ({'names': [LOADING_ZONE, 'Test Zone']}, 'must match'),
    ({'names': [LOADING_ZONE, LOADING_ZONE]}, 'twice'),
    ({'max_distance_m': 0.0}, 'max_distance_m')])
def test_invalid_stations_are_refused(changes, word):
    """Refuse invalid stations with a reason that names the problem."""
    with pytest.raises(ValueError, match=word):
        parse_stations(station_params(**changes), 'sim')


def test_unknown_target_is_refused():
    """Refuse a target other than sim or real."""
    with pytest.raises(ValueError, match='target'):
        parse_stations(station_params(), 'lab')


def test_route_names_must_be_stations():
    """Parse a comma-separated route and refuse unknown or missing names."""
    stations = parse_stations(station_params(), 'sim')
    assert parse_route('test_zone, loading_zone', stations) == ['test_zone', LOADING_ZONE]
    with pytest.raises(ValueError, match='kitchen'):
        parse_route('test_zone,kitchen', stations)
    with pytest.raises(ValueError, match='empty'):
        parse_route(' , ', stations)


def test_session_frame_round_trip():
    """Convert between session and odometry frame (origin at (1, 2) facing +y)."""
    frame = SessionFrame(Pose2D(1.0, 2.0, math.pi / 2))
    odom = frame.to_odom(Pose2D(1.0, 0.0, 0.0))
    assert (odom.x, odom.y, odom.yaw) == pytest.approx((1.0, 3.0, math.pi / 2))
    back = frame.from_odom(odom)
    assert (back.x, back.y, back.yaw) == pytest.approx((1.0, 0.0, 0.0))


def test_station_straight_ahead_needs_one_drive():
    """Drive straight to a station ahead with the same heading: one drive leg, no turn."""
    legs = plan_legs(Pose2D(0.0, 0.0, 0.0), Pose2D(1.5, 0.0, 0.0), TOLERANCE)
    assert [leg.kind for leg in legs] == ['drive']
    assert legs[0].goal == Pose2D(1.5, 0.0, 0.0)


def test_station_behind_turns_first_so_the_drive_faces_forward():
    """
    Turn to face a station behind the robot, drive forward, then turn to the station heading.

    Requirement: ADR-010 (blind sectors are refused, so drives must face forward).
    """
    legs = plan_legs(Pose2D(1.5, 0.0, 0.0), Pose2D(0.0, 0.0, 0.0), TOLERANCE)
    assert [leg.kind for leg in legs] == ['turn', 'drive', 'turn']
    assert legs[0].goal.yaw == pytest.approx(math.pi)
    assert (legs[0].goal.x, legs[0].goal.y) == (1.5, 0.0)
    assert (legs[1].goal.x, legs[1].goal.y, legs[1].goal.yaw) == pytest.approx((0, 0, math.pi))
    assert legs[2].goal.yaw == pytest.approx(0.0)


def test_station_within_tolerance_needs_no_leg():
    """Send nothing when the base already stands within 10 cm and 5 deg of the station."""
    assert plan_legs(Pose2D(0.05, 0.0, 0.05), Pose2D(0.0, 0.0, 0.0), TOLERANCE) == []


def test_heading_only_needs_one_turn():
    """Turn on the spot when only the heading differs."""
    legs = plan_legs(Pose2D(0.0, 0.0, 0.0), Pose2D(0.0, 0.0, math.pi / 2), TOLERANCE)
    assert [leg.kind for leg in legs] == ['turn']


def test_route_sends_goals_in_the_odometry_frame():
    """
    Express every leg goal in the odometry frame of the session start pose (ADR-007).

    Requirement: FR-4.
    """
    start = Pose2D(10.0, 5.0, math.pi / 2)  # odometry pose at the loading zone
    stations = parse_stations(station_params(**{'test_zone__x_m': 1.0, 'test_zone__y_m': 0.0,
                                                'test_zone__yaw_deg': 0.0}), 'sim')
    driver, operator = FakeDriver(start), FakeOperator()
    outcomes = drive_route(driver, operator, SessionFrame(start), ODOM, stations, ['test_zone'],
                           TOLERANCE, max_restarts=3)
    assert [o.reached for o in outcomes] == [True]
    goal = driver.goals[0]
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((10.0, 6.0, math.pi / 2))


def test_stop_then_operator_continue_replans_from_the_measured_pose():
    """
    After a stop, continue only on the operator's answer, from where the base really stopped.

    Requirement: SR-4 (nothing moves after a stop until the operator restarts); team decision
    18 Nov (after the restart the robot continues to the same station).
    """
    start = Pose2D(0.0, 0.0, 0.0)
    stations = parse_stations(station_params(**{'test_zone__x_m': 2.0, 'test_zone__y_m': 0.0,
                                                'test_zone__yaw_deg': 0.0}), 'sim')
    driver = FakeDriver(start, script=[('LiDAR proximity stop: 11 points', 0.5)])
    operator = FakeOperator(answers=[True])
    outcomes = drive_route(driver, operator, SessionFrame(start), ODOM, stations, ['test_zone'],
                           TOLERANCE, max_restarts=3)
    assert operator.asked == [('test_zone', 'LiDAR proximity stop: 11 points')]
    assert outcomes[0].reached and outcomes[0].restarts == 1
    assert len(driver.goals) == 2  # the stopped drive, then one new drive from x = 1.0
    assert driver.goals[1] == Pose2D(2.0, 0.0, 0.0)


def test_operator_abort_sends_nothing_more():
    """Send no further goal when the operator does not type continue (SR-4)."""
    start = Pose2D(0.0, 0.0, 0.0)
    stations = parse_stations(station_params(), 'sim')
    driver = FakeDriver(start, script=[('e-stop active', 0.0)])
    operator = FakeOperator(answers=[False])
    outcomes = drive_route(driver, operator, SessionFrame(start), ODOM, stations,
                           ['test_zone', LOADING_ZONE], TOLERANCE, max_restarts=3)
    assert len(driver.goals) == 1
    assert [o.station for o in outcomes] == ['test_zone']
    assert not outcomes[0].reached and outcomes[0].reason == 'e-stop active'


def test_restart_limit_ends_the_route_without_asking_again():
    """Stop asking after max_restarts restarts and end the route with the last reason."""
    start = Pose2D(0.0, 0.0, 0.0)
    stations = parse_stations(station_params(), 'sim')
    driver = FakeDriver(start, script=[('blocked', 0.0)] * 5)
    operator = FakeOperator(answers=[True] * 5)
    outcomes = drive_route(driver, operator, SessionFrame(start), ODOM, stations, ['test_zone'],
                           TOLERANCE, max_restarts=1)
    assert len(operator.asked) == 1
    assert not outcomes[0].reached and 'blocked' in outcomes[0].reason


def test_changed_odometry_frame_ends_the_route_before_moving():
    """Refuse to drive when the odometry frame differs from the one of the session start."""
    start = Pose2D(0.0, 0.0, 0.0)
    stations = parse_stations(station_params(), 'sim')
    driver = FakeDriver(start)
    driver.frame_id = 'map'
    outcomes = drive_route(driver, FakeOperator(), SessionFrame(start), ODOM, stations,
                           ['test_zone'], TOLERANCE, max_restarts=3)
    assert driver.goals == []
    assert 'odometry frame changed' in outcomes[0].reason
