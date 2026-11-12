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
Self-tests of the L1 doubles of centaurus_base (implemented, must pass — no xfail) (SD5.3).

File name *_test.py on purpose: test_*.py files hold the TDD logic tests (xfail until implemented).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: test/doubles.py, centaurus_base.motion_backend.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

from centaurus_base.core.controller import Twist2D, ZERO_TWIST
from centaurus_base.core.geometry import Pose2D
from centaurus_base.motion_backend import BackendStatus, CmdVelBackend, MotionBackend, Nav2Backend
from centaurus_base.pose_source import PoseSource
from doubles import FakeClock, FakePoseSource, RecordingMotionBackend, RecordingPublisher
import pytest


def test_fake_clock_advances():
    """
    Advance the fake time only when asked.

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    clock = FakeClock(10.0)
    assert clock() == 10.0
    assert clock.advance(0.25) == 10.25 and clock() == 10.25


def test_fake_pose_source_is_a_pose_source_and_goes_stale(fake_clock):
    """
    Implement PoseSource; the stamp stays fixed while the clock advances (stale odometry).

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    source = FakePoseSource(fake_clock)
    assert isinstance(source, PoseSource)
    assert source.latest() is None
    source.set_pose(1.0, 2.0, 0.5)
    stamp = source.latest().stamp_s
    fake_clock.advance(2.0)
    assert source.latest().stamp_s == stamp
    assert source.latest().pose == Pose2D(1.0, 2.0, 0.5)
    source.clear()
    assert source.latest() is None


def test_recording_backend_records_and_reports_zero(fake_pose_source):
    """
    Record goals, updates and stops; stop() sends a zero command.

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    backend = RecordingMotionBackend()
    assert isinstance(backend, MotionBackend)
    fake_pose_source.set_pose(0.0, 0.0, 0.0)
    assert backend.update(fake_pose_source.latest(), 0.0).status is BackendStatus.IDLE
    backend.start(Pose2D(1.0, 0.0, 0.0))
    assert backend.update(fake_pose_source.latest(), 0.1).status is BackendStatus.RUNNING
    with pytest.raises(AssertionError):
        backend.assert_zero_velocity_sent()
    backend.stop()
    backend.assert_zero_velocity_sent()
    assert backend.stop_calls == 1 and backend.goals == [Pose2D(1.0, 0.0, 0.0)]


def test_recording_backend_scripted_arrival(fake_pose_source):
    """
    Return the scripted ARRIVED status once and send zero.

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    backend = RecordingMotionBackend(status=BackendStatus.ARRIVED)
    fake_pose_source.set_pose(0.0, 0.0, 0.0)
    backend.start(Pose2D(0.0, 0.0, 0.0))
    assert backend.update(fake_pose_source.latest(), 0.0).status is BackendStatus.ARRIVED
    backend.assert_zero_velocity_sent()


def test_recording_publisher_records():
    """
    Record every command passed to the publisher.

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    publisher = RecordingPublisher()
    publisher(Twist2D(0.1, 0.0, 0.0))
    publisher(ZERO_TWIST)
    assert publisher.sent == [Twist2D(0.1, 0.0, 0.0), ZERO_TWIST]


def test_cmd_vel_backend_accepts_injected_publisher(recording_publisher, gains, limits, tolerance):
    """
    Construct the real backend with the recording publisher (constructor injection).

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    backend = CmdVelBackend(recording_publisher, gains, limits, tolerance)
    assert isinstance(backend, MotionBackend) and backend.goal is None


def test_nav2_backend_is_refused():
    """
    Refuse the Nav2 backend: Nav2 is out of scope (§6.3).

    Requirement: Specification §6.3 (Nav2 out of scope).
    """
    with pytest.raises(NotImplementedError, match='out of scope'):
        Nav2Backend()


def test_twist_zero_flag():
    """
    Report is_zero only for the all-zero command.

    Requirement: VR-1 (L1 test doubles for the SD5.3 tests).
    """
    assert ZERO_TWIST.is_zero() and not Twist2D(0.0, 0.0, 0.01).is_zero()
