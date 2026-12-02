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
L1 tests for centaurus_coordinator.core.stations: home, stations, routes (ADR-015).

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.stations with a fake driver.
Units and frames: m, rad (YAML angles in deg); home frame = base pose at `home set`; odometry
    frame 'odom'; task frame fixed at every goal (ADR-013).
Deliberately NOT done here: no ROS (L1); the ROS adapter runs against task_server in
    test_stations_tool.py (L2).

Owner role: verification (Rico) (module under test), reviewed by the coordinator owners.
"""

import math

from centaurus_coordinator.core import stations
from centaurus_coordinator.core.target_splitter import (compute_base_goal, MODE_BASE_ONLY,
                                                        MODE_FULL, TaskTarget)
from centaurus_coordinator.core.task_frame import Pose2D
import pytest

PARAMS = {
    'stations.verified': False,
    'stations.unmoved_tolerance_m': 0.05,
    'stations.unmoved_tolerance_deg': 3.0,
    'stations.base_area.x_min_m': -0.3,
    'stations.base_area.x_max_m': 1.0,
    'stations.base_area.y_min_m': -0.3,
    'stations.base_area.y_max_m': 0.8,
    'stations.names': ['table_a', 'side'],
    'stations.table_a.kind': 'reach',
    'stations.table_a.x_m': 1.2,
    'stations.table_a.y_m': 0.0,
    'stations.table_a.z_m': 0.6,
    'stations.table_a.tool_axis': [0.0, 0.0, -1.0],
    'stations.side.kind': 'base',
    'stations.side.x_m': 0.5,
    'stations.side.y_m': 0.5,
    'stations.side.yaw_deg': 90.0,
}
HOME_ODOM = Pose2D(2.0, 1.0, math.pi / 2)  # home stored in odometry: (2, 1), facing odom +y
READY = stations.TaskReadiness(0.1, 'IDLE', False)


def config(**changes):
    """Return a parsed StationsConfig with some keys changed."""
    params = dict(PARAMS)
    params.update(changes)
    parsed = stations.parse_stations(params)
    assert parsed.ok, parsed.reason
    return parsed.value


def session(last=HOME_ODOM):
    """Return a session with home at HOME_ODOM."""
    return stations.Session('sim', 'odom', HOME_ODOM, last)


class FakeDriver:
    """Robot side: every goal ends where the plan's base goal is (odometry) unless scripted."""

    def __init__(self, pose=HOME_ODOM, fail_at=None, final_state='FAILED', readiness=READY):
        """Start at pose; goal number fail_at (0-based) fails with final_state."""
        self.pose = pose
        self.fail_at = fail_at
        self.final_state = final_state
        self.readiness = readiness
        self.plans = []

    def base_pose(self):
        """Return the current odometry pose."""
        return 'odom', self.pose

    def task_readiness(self):
        """Return the scripted readiness."""
        return self.readiness

    def execute(self, plan):
        """Record the plan and move to its base goal (home frame -> odometry)."""
        self.plans.append(plan)
        if self.fail_at == len(self.plans) - 1:
            self.readiness = stations.TaskReadiness(0.1, 'STOP' if self.final_state == 'STOP'
                                                    else 'IDLE', self.final_state == 'STOP',
                                                    'scripted')
            return stations.GoalOutcome(False, 'scripted failure', self.final_state)
        home = stations.task_frame.fix_task_frame(HOME_ODOM)
        self.pose = stations.task_frame.task_to_odom(plan.base_goal_home, home)
        return stations.GoalOutcome(True, '', 'DONE', 0.0, 0.0)


def run(names, driver, cfg=None, sess=None, splitter=None, confirm=lambda plan: True):
    """Run a route and return (outcome, session, saved poses)."""
    saved = []
    sess = sess or session(driver.pose)
    outcome = stations.run_route(names, cfg or config(), sess, splitter, driver, 1.0, confirm,
                                 saved.append)
    return outcome, sess, saved


# ---------------------------------------------------------------- parsing


def test_parse_reads_home_base_and_reach_stations():
    """Read both kinds and add 'home' at the origin. Requirement: ADR-015."""
    cfg = config()
    assert set(cfg.stations) == {'home', 'table_a', 'side'}
    assert cfg.stations['home'].pose == Pose2D(0.0, 0.0, 0.0)
    side = cfg.stations['side']
    assert side.kind == 'base' and side.pose.yaw == pytest.approx(math.pi / 2)
    assert cfg.stations['table_a'].tool_axis == (0.0, 0.0, -1.0)
    assert not cfg.verified


@pytest.mark.parametrize('change, words', [
    ({'stations.names': ['home']}, 'reserved'),
    ({'stations.names': ['Table']}, 'lower case'),
    ({'stations.side.kind': 'fly'}, 'kind'),
    ({'stations.table_a.tool_axis': [0.0, 0.0, -2.0]}, 'unit vector'),
    ({'stations.side.x_m': 3.0}, 'outside stations.base_area'),
    ({'stations.base_area.x_min_m': 0.2}, 'contain home'),
    ({'stations.verified': 'yes'}, 'stations.verified'),
    ({'stations.side.yaw_deg': math.nan}, 'finite'),
])
def test_parse_refuses_unusable_files_with_a_reason(change, words):
    """Refuse an unusable stations file and name the problem (FR-3 spirit, ADR-015)."""
    params = dict(PARAMS)
    params.update(change)
    parsed = stations.parse_stations(params)
    assert not parsed.ok and words in parsed.reason


def test_parse_route_refuses_unknown_names():
    """Refuse a route with an unknown station and list the known ones. Requirement: ADR-015."""
    assert stations.parse_route('table_a, home', config()).value == ['table_a', 'home']
    refused = stations.parse_route('table_a,kitchen', config())
    assert not refused.ok and 'kitchen' in refused.reason and 'side' in refused.reason


# ---------------------------------------------------------------- checks


def test_real_robot_refused_until_the_stations_are_verified():
    """Refuse target real while stations.verified is false; sim always allowed (VR-1)."""
    assert stations.check_target_allowed(config(), 'sim').ok
    refused = stations.check_target_allowed(config(), 'real')
    assert not refused.ok and 'VR-1' in refused.reason
    assert stations.check_target_allowed(config(**{'stations.verified': True}), 'real').ok


@pytest.mark.parametrize('status, words', [
    (stations.TaskReadiness(5.0, 'IDLE', False), 'fresh'),
    (stations.TaskReadiness(0.1, 'STOP', True, 'emergency stop'), 'SR-4'),
    (stations.TaskReadiness(0.1, 'BASE_MOVE', False), 'busy'),
])
def test_task_must_be_fresh_idle_and_without_pending_reset(status, words):
    """Never send a goal into a stale, busy or stopped task_server; never reset (SR-4, SR-5)."""
    refused = stations.check_task_ready(status, 1.0)
    assert not refused.ok and words in refused.reason
    assert stations.check_task_ready(READY, 1.0).ok


def test_moved_robot_or_reset_odometry_invalidates_home():
    """
    Refuse after the base moved > 5 cm / 3 deg, or the odometry frame changed, since last time.

    Requirement: ADR-015 (home only valid while odometry is continuous).
    """
    cfg, sess = config(), session()
    assert stations.check_unmoved(sess, 'odom', HOME_ODOM, cfg).ok
    pushed = Pose2D(HOME_ODOM.x + 0.08, HOME_ODOM.y, HOME_ODOM.yaw)
    refused = stations.check_unmoved(sess, 'odom', pushed, cfg)
    assert not refused.ok and 'home-set' in refused.reason
    reset = Pose2D(0.0, 0.0, 0.0)  # odometry restarted with the robot software
    assert not stations.check_unmoved(sess, 'odom', reset, cfg).ok
    assert not stations.check_unmoved(sess, 'odom_new', HOME_ODOM, cfg).ok


# ---------------------------------------------------------------- planning


def test_base_station_becomes_a_base_only_goal_in_the_current_task_frame(splitter_config):
    """
    Convert a home-frame base pose into the task frame of the moment (ADR-013, ADR-015).

    Home odom (2, 1, 90 deg); station side = home (0.5, 0.5, 90 deg) = odom (1.5, 1.5, 180 deg).
    The robot now stands at odom (2, 1.5, 180 deg): the goal is 0.5 m straight ahead, heading 0.
    """
    now = Pose2D(2.0, 1.5, math.pi)
    plan = stations.plan_goal(config().stations['side'], session(now), now, config(),
                              splitter_config)
    assert plan.ok, plan.reason
    p = plan.value
    assert p.mode == MODE_BASE_ONLY and p.tool_axis is None
    assert p.position_m == pytest.approx((0.5, 0.0, 0.0), abs=1e-9)
    assert math.remainder(p.yaw, 2 * math.pi) == pytest.approx(0.0, abs=1e-9)
    assert (p.start_home.x, p.start_home.y) == pytest.approx((0.5, 0.0), abs=1e-9)


def test_reach_station_is_rotated_into_the_task_frame(splitter_config):
    """
    Turn the target point and the tool axis with the heading difference home -> now.

    Robot at home but turned by -90 deg (facing odom +x): table_a (1.2, 0, 0.6) in the home frame
    is 1.2 m to the LEFT of the robot; a forward tool axis becomes a left one.
    Requirement: FR-3, ADR-013, ADR-015.
    """
    now = Pose2D(HOME_ODOM.x, HOME_ODOM.y, 0.0)
    cfg = config(**{'stations.table_a.tool_axis': [1.0, 0.0, 0.0]})
    plan = stations.plan_goal(cfg.stations['table_a'], session(now), now, cfg, splitter_config)
    assert plan.ok, plan.reason
    p = plan.value
    assert p.mode == MODE_FULL and p.yaw is None
    assert p.position_m == pytest.approx((0.0, 1.2, 0.6), abs=1e-9)
    assert p.tool_axis == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)


def test_reach_station_predicts_the_task_server_base_goal(splitter_config):
    """
    Predict the base goal with the task_server splitter; from home it is 0.5 m before table_a.

    Requirement: FR-3 (same splitter), ADR-015 (zone check on the predicted goal).
    """
    plan = stations.plan_goal(config().stations['table_a'], session(), HOME_ODOM, config(),
                              splitter_config).value
    expected = compute_base_goal(TaskTarget((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)),
                                 Pose2D(0.0, 0.0, 0.0), splitter_config).value
    assert (plan.base_goal_home.x, plan.base_goal_home.y) == pytest.approx(
        (expected.x, expected.y), abs=1e-9)
    assert 'table_a' in plan.describe() and 'reach' in plan.describe()


def test_goal_outside_the_base_area_is_refused(splitter_config):
    """
    Refuse a reach station whose predicted base goal leaves the taped zone minus the margin.

    Requirement: ADR-015, SR-1 (marked zone), extended guidelines v1.0.
    """
    cfg = config(**{'stations.table_a.x_m': 2.0})  # base would stop at x 1.5 > 1.0
    refused = stations.plan_goal(cfg.stations['table_a'], session(), HOME_ODOM, cfg,
                                 splitter_config)
    assert not refused.ok and 'outside the base area' in refused.reason


def test_unreachable_reach_station_is_refused_with_the_splitter_reason(splitter_config):
    """Refuse a target the splitter refuses (FR-3), before anything is sent."""
    cfg = config(**{'stations.table_a.z_m': 1.6})
    refused = stations.plan_goal(cfg.stations['table_a'], session(), HOME_ODOM, cfg,
                                 splitter_config)
    assert not refused.ok and 'FR-3' in refused.reason


# ---------------------------------------------------------------- routes


def test_route_runs_in_order_and_saves_every_stop_pose(splitter_config):
    """
    Send table_a, side, home one after the other; save the measured pose after each.

    Requirement: FR-7 (one goal after the other), ADR-015.
    """
    driver = FakeDriver()
    outcome, sess, saved = run(['table_a', 'side', 'home'], driver, splitter=splitter_config)
    assert outcome.ok and outcome.completed == ['table_a', 'side', 'home']
    assert [p.mode for p in driver.plans] == [MODE_FULL, MODE_BASE_ONLY, MODE_BASE_ONLY]
    assert len(saved) == 3 and sess.last == driver.pose
    assert (driver.pose.x, driver.pose.y) == pytest.approx((HOME_ODOM.x, HOME_ODOM.y))


@pytest.mark.parametrize('final_state', ['FAILED', 'STOP'])
def test_route_stops_at_the_first_failure_and_reports_the_rest(splitter_config, final_state):
    """
    Stop at the failing station, send nothing more, keep the rest for a restart (SR-4).

    After a STOP the next command is refused until the operator reset (check_task_ready).
    """
    driver = FakeDriver(fail_at=1, final_state=final_state)
    outcome, sess, saved = run(['table_a', 'side', 'home'], driver, splitter=splitter_config)
    assert not outcome.ok and outcome.stopped_at == 'side'
    assert outcome.remaining == ['side', 'home'] and outcome.completed == ['table_a']
    assert final_state in outcome.reason and len(driver.plans) == 2 and len(saved) == 2
    again, _, _ = run(['side', 'home'], driver, sess=sess, splitter=splitter_config)
    if final_state == 'STOP':
        assert not again.ok and 'SR-4' in again.reason and len(driver.plans) == 2
    else:
        assert again.ok


def test_route_refuses_without_operator_confirmation(splitter_config):
    """Send nothing when the operator does not confirm (real robot: typed yes)."""
    driver = FakeDriver()
    outcome, _, _ = run(['side'], driver, splitter=splitter_config, confirm=lambda plan: False)
    assert not outcome.ok and 'confirmed' in outcome.reason and driver.plans == []


def test_route_refuses_after_the_robot_was_moved_by_hand(splitter_config):
    """Refuse the first goal when the base moved since the last command; send nothing."""
    driver = FakeDriver()
    moved = Pose2D(HOME_ODOM.x + 0.3, HOME_ODOM.y, HOME_ODOM.yaw)
    outcome, _, _ = run(['side'], driver, sess=session(moved), splitter=splitter_config)
    assert not outcome.ok and 'moved' in outcome.reason and driver.plans == []


def test_session_round_trip_and_unusable_file():
    """Save and load the session; refuse an incomplete file with a reason."""
    sess = session(Pose2D(1.0, 2.0, 0.5))
    assert stations.Session.from_dict(sess.to_dict()).value == sess
    assert not stations.Session.from_dict({'target': 'sim'}).ok
