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
Pytest fixtures for centaurus_base tests (SD5.3).

Provides fake_clock, fake_pose_source, recording_backend, recording_publisher (test/doubles.py),
limits / gains / tolerance with the common.yaml values, ros (RosHarness) and base_params (factory
of a complete base_interface parameter dict for a unique name prefix).

Also sets the multiprocessing start method to 'spawn' so the flake8 linter does not fork a
process that still runs DDS threads from the node tests (fork after threads can deadlock).

Deliberately NOT done here: no node or stub construction — stubs are called inside the tests so
NotImplementedError becomes an xfail, not a fixture error.

Owner role: base motion layer (Lartey; system identification with Hof).
Called by: pytest (colcon test). Calls: test/doubles.py, centaurus_tests.doubles.harness,
    multiprocessing.
Units and frames: m/s, rad/s, m, deg, s (values of common.yaml).
"""

import multiprocessing

from centaurus_base.core.controller import ControllerGains, VelocityLimits
from centaurus_base.core.goal_check import GoalTolerance
from centaurus_tests.doubles.harness import RosHarness
from doubles import FakeClock, FakePoseSource, RecordingMotionBackend, RecordingPublisher
import pytest

multiprocessing.set_start_method('spawn', force=True)


@pytest.fixture
def fake_clock():
    """Return a FakeClock starting at 1000 s."""
    return FakeClock()


@pytest.fixture
def fake_pose_source(fake_clock):
    """Return an empty FakePoseSource on the fake clock."""
    return FakePoseSource(fake_clock)


@pytest.fixture
def recording_backend():
    """Return a RecordingMotionBackend that keeps RUNNING."""
    return RecordingMotionBackend()


@pytest.fixture
def recording_publisher():
    """Return a RecordingPublisher."""
    return RecordingPublisher()


@pytest.fixture
def limits():
    """Return the SR-3 limits from common.yaml (0.1 m/s, 0.1 rad/s)."""
    return VelocityLimits(max_linear_mps=0.1, max_angular_radps=0.1)


@pytest.fixture
def gains():
    """Return the proposal gains from common.yaml."""
    return ControllerGains(k_p=0.5, k_theta=0.5)


@pytest.fixture
def tolerance():
    """Return the FR-4 arrival tolerance of 10 cm and 5 deg."""
    return GoalTolerance(position_m=0.10, yaw_deg=5.0)


@pytest.fixture
def ros():
    """Provide a running RosHarness and shut it down afterwards."""
    harness = RosHarness()
    yield harness
    harness.shutdown()


@pytest.fixture
def base_params():
    """Return a factory prefix -> nested parameter dict for base_interface."""
    def make(prefix: str) -> dict:
        return {
            'centaurus': {
                'move_base_action': f'{prefix}/base/move_base',
                'base_status_topic': f'{prefix}/base/status',
                'heartbeat_topic': f'{prefix}/heartbeat',
                'arm_status_topic': f'{prefix}/arm/status',
                'base_reset_service': f'{prefix}/base/reset',
                'operator_heartbeat_topic': '',
            },
            'task': {
                'operator_heartbeat_timeout_s': 0.5,
            },
            'base': {
                'cmd_vel_topic': f'{prefix}/cmd_vel',
                'cmd_frame_id': 'base_link',
                'odom_topic': f'{prefix}/odom',
                'estop_topic': f'{prefix}/estop',
                'wifi_topic': '',
                'max_linear_speed_mps': 0.1,
                'max_angular_speed_radps': 0.1,
                'position_tolerance_m': 0.10,
                'yaw_tolerance_deg': 5.0,
                'k_p_linear': 0.5,
                'k_theta': 0.5,
                'control_rate_hz': 20.0,
                'heartbeat_timeout_s': 0.5,
                'odom_timeout_s': 0.5,
                'arm_status_timeout_s': 0.5,
                'time_limit_factor': 2.0,
                'time_limit_margin_s': 10.0,
                'status_rate_hz': 10.0,
            },
        }
    return make
