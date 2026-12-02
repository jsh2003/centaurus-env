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
Pytest fixtures for centaurus_arm tests (SD5.2).

Provides:
    fake_ik      — FakeIkBackend with the default solution (test/doubles.py).
    raw_poses    — named-pose parameter block like named_poses.yaml (values are test values only).
    ros          — running in-process RosHarness (centaurus_tests.doubles.harness).
    arm_params   — factory: complete arm_interface parameter dict for a unique name prefix.

Called by: pytest. Calls: test/doubles.py, centaurus_tests.doubles.harness.
Also sets the multiprocessing start method to 'spawn' so the flake8 linter does not fork a
process that still runs DDS threads from the node tests (fork after threads can deadlock).

Deliberately NOT done here: no node construction — nodes under test are created inside the test
body so a NotImplementedError of a stub becomes an xfail instead of a fixture error.

Owner role: arm motion layer (Lartey).
Units and frames: joint angles [rad], durations [s].
"""

import math
import multiprocessing

from centaurus_tests.doubles.harness import RosHarness
from doubles import FakeIkBackend, TEST_HOME, TEST_TRANSPORT
import pytest

multiprocessing.set_start_method('spawn', force=True)


@pytest.fixture
def fake_ik():
    """Return a FakeIkBackend with the default scripted solution."""
    return FakeIkBackend()


@pytest.fixture
def raw_poses():
    """Return a valid raw named-pose mapping (transport + home)."""
    return {'transport': list(TEST_TRANSPORT), 'home': list(TEST_HOME)}


@pytest.fixture
def ros():
    """Provide a running RosHarness and shut it down afterwards."""
    harness = RosHarness()
    yield harness
    harness.shutdown()


@pytest.fixture
def arm_params():
    """Return a factory prefix -> nested parameter dict for arm_interface."""
    def make(prefix: str, poses_verified: bool = True) -> dict:
        return {
            'centaurus': {
                'move_arm_action': f'{prefix}/arm/move_arm',
                'compute_arm_goal_service': f'{prefix}/arm/compute_arm_goal',
                'arm_status_topic': f'{prefix}/arm/status',
            },
            'arm': {
                'trajectory_action': f'{prefix}/fjt',
                'joint_states_topic': f'{prefix}/joint_states',
                'joint_prefix': 'arm_0_',
                'joint_prefix_verified': True,
                'base_frame': 'arm_base_test',
                'tip_link': 'arm_0_end_effector_link',
                'reach_m': 0.902,
                'min_move_duration_s': 8.0,
                'transport_tolerance_rad': 0.05,
                'arrival_tolerance_rad': 0.035,
                'arrival_timeout_s': 1.0,
                'status_rate_hz': 10.0,
                'ik_backend': 'numeric',
                'named_poses_verified': poses_verified,
                'joint_state_timeout_s': 0.3,
                'half_turn_margin_rad': 0.1,
                'robot_description_topic': f'{prefix}/robot_description',
                'soft_joint_lower_deg': [-math.inf, -120.0, -math.inf, -145.0, -math.inf,
                                         -120.0, -math.inf],
                'soft_joint_upper_deg': [math.inf, 120.0, math.inf, 145.0, math.inf, 120.0,
                                         math.inf],
                'named_pose_names': ['transport', 'home'],
                'named_poses': {'transport': list(TEST_TRANSPORT), 'home': list(TEST_HOME)},
            },
        }
    return make
