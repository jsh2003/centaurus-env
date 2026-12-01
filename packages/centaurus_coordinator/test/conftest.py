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
Pytest fixtures for centaurus_coordinator tests (SD5.4, SD5.5).

Provides fake_clock, stub_arm, stub_base (test/doubles.py), splitter_config and runner_config with
the common.yaml values, valid_params (flat config dict like the merged YAML for target sim), ros
(RosHarness) and coordinator_params (factory of a complete task_server parameter dict for a unique
name prefix).

Also sets the multiprocessing start method to 'spawn' so the flake8 linter does not fork a
process that still runs DDS threads from the node tests (fork after threads can deadlock).

Deliberately NOT done here: no construction of stubs under test (TaskRunner, nodes) — that happens
inside the tests so NotImplementedError becomes an xfail.

Owner role: coordinator / sequencer (Hof).
Called by: pytest (colcon test). Calls: test/doubles.py, centaurus_tests.doubles.harness,
    multiprocessing.
Units and frames: m, rad, s, Hz (values of common.yaml).
"""

import math
import multiprocessing

from centaurus_coordinator.core.target_splitter import SplitterConfig
from centaurus_coordinator.core.task_runner import RunnerConfig
from centaurus_tests.doubles.harness import RosHarness

from doubles import FakeClock, StubArmClient, StubBaseClient

import pytest

multiprocessing.set_start_method('spawn', force=True)


@pytest.fixture
def fake_clock():
    """Return a FakeClock starting at 1000 s."""
    return FakeClock()


@pytest.fixture
def stub_arm(fake_clock):
    """Return a StubArmClient that succeeds after one poll."""
    return StubArmClient(fake_clock)


@pytest.fixture
def stub_base(fake_clock):
    """Return a StubBaseClient that succeeds after one poll and stops exactly on the goal."""
    return StubBaseClient(fake_clock)


@pytest.fixture
def splitter_config():
    """Return splitter parameters (values of common.yaml; arm base offset still open = 0)."""
    return SplitterConfig(standoff_m=0.5, arm_base_x_m=0.0, arm_base_y_m=0.0,
                          arm_base_height_m=0.40, reach_m=0.902, z_min_m=0.20, z_max_m=1.10)


@pytest.fixture
def runner_config():
    """Return runner settings with a 60 s arm and a 120 s base fallback timeout."""
    return RunnerConfig(arm_transport_duration_s=10.0, arm_reach_duration_s=10.0,
                        arm_step_timeout_s=60.0, base_step_timeout_s=120.0)


@pytest.fixture
def valid_params():
    """Return a flat, valid parameter dict (target sim, test values for TODO VERIFY names)."""
    return {
        'centaurus.task_frame_id': 'centaurus_task',
        'centaurus.execute_task_action': '/centaurus/execute_task',
        'centaurus.task_status_topic': '/centaurus/task_status',
        'centaurus.reset_service': '/centaurus/reset',
        'centaurus.move_arm_action': '/centaurus/arm/move_arm',
        'centaurus.compute_arm_goal_service': '/centaurus/arm/compute_arm_goal',
        'centaurus.arm_status_topic': '/centaurus/arm/status',
        'centaurus.move_base_action': '/centaurus/base/move_base',
        'centaurus.base_status_topic': '/centaurus/base/status',
        'centaurus.base_reset_service': '/centaurus/base/reset',
        'centaurus.heartbeat_topic': '/centaurus/heartbeat',
        'centaurus.operator_heartbeat_topic': '/centaurus/operator_heartbeat',
        'task.operator_heartbeat_timeout_s': 0.5,
        'arm.trajectory_action': '/r100_0000/arm_0_joint_trajectory_controller/'
                                 'follow_joint_trajectory',
        'arm.joint_prefix': 'arm_0_',
        'arm.joint_prefix_verified': True,
        'arm.joint_states_topic': '/r100_0000/platform/joint_states',
        'arm.base_frame': 'arm_0_base_link',
        'arm.robot_description_topic': '/r100_0000/robot_description',
        'arm.min_move_duration_s': 8.0,
        'arm.soft_joint_lower_deg': [-math.inf, -120.0, -math.inf, -145.0, -math.inf, -120.0,
                                     -math.inf],
        'arm.soft_joint_upper_deg': [math.inf, 120.0, math.inf, 145.0, math.inf, 120.0, math.inf],
        'base.cmd_vel_topic': '/r100_0000/centaurus/cmd_vel',
        'base.odom_topic': '/r100_0000/platform/odom/filtered',
        'base.estop_topic': '',
        'base.max_linear_speed_mps': 0.1,
        'base.max_angular_speed_radps': 0.1,
        'splitter.arm_base_x_m': 0.0,
        'splitter.arm_base_y_m': 0.0,
        'splitter.reach_m': 0.902,
        'base.control_rate_hz': 20.0,
        'base.arm_status_timeout_s': 0.5,
        'arm.joint_state_timeout_s': 0.3,
        'splitter.ridgeback_top_height_m': 0.375,
    }


@pytest.fixture
def ros():
    """Provide a running RosHarness and shut it down afterwards."""
    harness = RosHarness()
    yield harness
    harness.shutdown()


@pytest.fixture
def coordinator_params(valid_params):
    """Return a factory prefix -> nested parameter dict for task_server (names prefixed)."""
    def make(prefix: str) -> dict:
        nested: dict = {'target': 'sim'}
        for key, value in valid_params.items():
            if key.startswith('centaurus.') and isinstance(value, str) and value.startswith('/'):
                value = prefix + value
            section, name = key.split('.', 1)
            nested.setdefault(section, {})[name] = value
        nested['task'] = {'status_rate_hz': 2.0, 'heartbeat_rate_hz': 10.0,
                          'operator_heartbeat_timeout_s': 0.5,
                          'status_timeout_s': 1.0, 'arm_transport_duration_s': 8.0,
                          'arm_reach_duration_s': 8.0, 'arm_step_timeout_s': 30.0,
                          'base_step_timeout_s': 60.0}
        nested['splitter'].update({'standoff_m': 0.5, 'arm_base_x_m': 0.0, 'arm_base_y_m': 0.0,
                                   't_mount_m': 0.025, 'reach_m': 0.902, 'z_min_m': 0.2,
                                   'z_max_m': 1.1})
        return nested
    return make
