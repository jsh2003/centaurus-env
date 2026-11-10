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
L1 TDD tests for centaurus_base.motion_backend.CmdVelBackend (SD5.3, FR-4, SR-3, FR-8).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor). Uses the
RecordingPublisher double instead of a ROS publisher (constructor injection).

Called by: pytest (colcon test). Calls: centaurus_base.motion_backend (CmdVelBackend).
Units and frames: m, rad, m/s, rad/s.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

import math

from centaurus_base.core.geometry import Pose2D
from centaurus_base.motion_backend import BackendStatus, CmdVelBackend
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: CmdVelBackend not implemented')


@tdd_red
def test_running_publishes_limited_command(recording_publisher, gains, limits, tolerance,
                                           fake_pose_source):
    """
    Publish a command <= 0.1 m/s towards a far goal and report RUNNING.

    Requirement: FR-4, SR-3.
    """
    backend = CmdVelBackend(recording_publisher, gains, limits, tolerance)
    fake_pose_source.set_pose(0.0, 0.0, 0.0)
    backend.start(Pose2D(3.0, 1.0, 0.0))
    update = backend.update(fake_pose_source.latest(), 0.0)
    assert update.status is BackendStatus.RUNNING
    sent = recording_publisher.sent[-1]
    assert math.hypot(sent.vx, sent.vy) <= 0.1 + 1e-12


@tdd_red
def test_arrival_publishes_zero(recording_publisher, gains, limits, tolerance, fake_pose_source):
    """Report ARRIVED and publish zero once within 10 cm / 5 deg (FR-4)."""
    backend = CmdVelBackend(recording_publisher, gains, limits, tolerance)
    fake_pose_source.set_pose(0.95, 0.0, math.radians(3.0))
    backend.start(Pose2D(1.0, 0.0, 0.0))
    assert backend.update(fake_pose_source.latest(), 0.0).status is BackendStatus.ARRIVED
    assert recording_publisher.sent[-1].is_zero()


@tdd_red
@pytest.mark.parametrize('goal', [Pose2D(3.0, 3.0, 2.5), Pose2D(-2.0, 0.5, -3.0),
                                  Pose2D(0.0, -4.0, 0.0)])
def test_published_commands_never_exceed_limits(recording_publisher, gains, limits, tolerance,
                                                fake_pose_source, goal):
    """Keep every published command within 0.1 m/s (norm) and 0.1 rad/s (SR-3)."""
    backend = CmdVelBackend(recording_publisher, gains, limits, tolerance)
    fake_pose_source.set_pose(0.0, 0.0, 0.0)
    backend.start(goal)
    backend.update(fake_pose_source.latest(), 0.0)
    for sent in recording_publisher.sent:
        assert math.hypot(sent.vx, sent.vy) <= 0.1 + 1e-12
        assert abs(sent.wz) <= 0.1 + 1e-12


@tdd_red
def test_stop_publishes_zero_immediately(recording_publisher, gains, limits, tolerance,
                                         fake_pose_source):
    """Publish zero in stop() itself and drop the goal (FR-8)."""
    backend = CmdVelBackend(recording_publisher, gains, limits, tolerance)
    fake_pose_source.set_pose(0.0, 0.0, 0.0)
    backend.start(Pose2D(3.0, 0.0, 0.0))
    backend.update(fake_pose_source.latest(), 0.0)
    backend.stop()
    assert recording_publisher.sent[-1].is_zero()
    assert backend.goal is None
    assert backend.update(fake_pose_source.latest(), 0.1).status is BackendStatus.IDLE
