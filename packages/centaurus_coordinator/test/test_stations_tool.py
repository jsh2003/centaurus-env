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
L2 tests: the stations tool drives task_server (with mock arm and base) through a route (ADR-015).

Called by: pytest (colcon test). Calls: centaurus_coordinator.stations_tool, task_server_node,
    centaurus_tests mock servers (via the Rig of test_task_server_node.py).
Units and frames: m, rad; home frame = base pose at home-set; mocks report the odometry frame
    'odom' and stop exactly on the goal.
Deliberately NOT done here: no Gazebo (L3) and no robot (L4).

Owner role: verification (Rico) (module under test), reviewed by the coordinator owners.
"""

from centaurus_coordinator.core.config_schema import flatten
from centaurus_coordinator.stations_tool import RosStationDriver, StationsCommands
import pytest
from test_task_server_node import Rig

STATIONS = {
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


def make_tool(ros, coordinator_params, tmp_path, target='sim', answers=(), **changes):
    """Start task_server + mocks and the stations tool on the same prefixed names."""
    rig = Rig(ros, coordinator_params)
    params = flatten(coordinator_params(rig.prefix))
    params.update(STATIONS)
    params.update(changes)
    lines = []
    driver = ros.add(RosStationDriver(params, echo=lines.append, context=ros.context))
    assert driver.wait_for_status()
    replies = iter(answers)
    commands = StationsCommands(driver, params, target, tmp_path / 'session.yaml',
                                echo=lines.append, read=lambda _q: next(replies, ''))
    return rig, commands, lines


def test_home_route_through_task_server(ros, coordinator_params, tmp_path):
    """
    Set home, run table_a -> side -> home: one ExecuteTask per station, through task_server.

    Expected: a full task for the reach station (transport, base, IK, reach) and base_only tasks
    for side and home (transport, base). The tool sends no MoveArm / MoveBase itself.

    Requirement: ADR-015, FR-7, SR-4/SR-5 (stop chain of task_server covers the route).
    """
    rig, commands, lines = make_tool(ros, coordinator_params, tmp_path)
    assert commands.home_set() == 0, lines
    assert commands.route(['table_a', 'side', 'home']) == 0, lines
    named = [g.named_pose for g in rig.arm.move_goals]
    assert named == ['transport', '', 'transport', 'transport']
    assert len(rig.arm.ik_requests) == 1 and len(rig.base.move_goals) == 3
    assert all(g.frame_id == 'odom' for g in rig.base.move_goals)
    home = rig.base.move_goals[-1]
    assert (home.x, home.y, home.yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
    assert commands.where() == 0, lines


def test_real_robot_refused_while_stations_not_verified(ros, coordinator_params, tmp_path):
    """Send nothing to the real robot before the Digital Twin run (stations.verified, VR-1)."""
    rig, commands, lines = make_tool(ros, coordinator_params, tmp_path, target='real',
                                     answers=['yes'])
    assert commands.home_set() == 0, lines
    assert commands.route(['side']) == 1
    assert any('VR-1' in line for line in lines)
    assert rig.arm.move_goals == [] and rig.base.move_goals == []


def test_real_robot_goal_needs_a_typed_yes(ros, coordinator_params, tmp_path):
    """Send nothing on the robot unless the operator types 'yes' for the goal (SR-1)."""
    rig, commands, lines = make_tool(ros, coordinator_params, tmp_path, target='real',
                                     answers=['yes', 'y'], **{'stations.verified': True})
    assert commands.home_set() == 0, lines
    assert commands.route(['side']) == 1
    assert any('not confirmed' in line for line in lines)
    assert rig.arm.move_goals == [] and rig.base.move_goals == []


def test_route_refused_without_home(ros, coordinator_params, tmp_path):
    """Refuse every goal until home was set on the floor marks (ADR-015)."""
    rig, commands, lines = make_tool(ros, coordinator_params, tmp_path)
    assert commands.route(['side']) == 1
    assert any('home' in line for line in lines)
    assert rig.base.move_goals == []
