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
Self-tests of the L1 doubles of centaurus_coordinator (implemented, must pass, no xfail).

File name *_test.py on purpose: test_*.py files hold the TDD logic tests (xfail until implemented).
Also checks the implemented data part of the state machine (the agreed TRANSITIONS table).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
Requirements: VR-1 (test infrastructure), FR-7 / SR-4 (transition table).
Called by: pytest (colcon test). Calls: test/doubles.py, centaurus_coordinator.core.state_machine.
Units and frames: m, rad; base stub poses and goals in its odometry frame ('odom').
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

from centaurus_coordinator.core.clients import ArmClient, BaseClient, StepStatus
from centaurus_coordinator.core.state_machine import Event, MOVING_STATES, State, TRANSITIONS
from centaurus_coordinator.core.task_frame import Pose2D
from doubles import HANG, StubArmClient, StubBaseClient
import pytest


def poll_until_done(handle, limit=10):
    """Poll a handle until it leaves PENDING (or limit polls) and return the last result."""
    result = handle.poll()
    for _ in range(limit):
        if result.status is not StepStatus.PENDING:
            break
        result = handle.poll()
    return result


def test_stubs_are_substitutable(fake_clock):
    """
    Use the stubs wherever the ArmClient / BaseClient seams are expected.

    Requirement: VR-1 (L1 test doubles for the SD5.5 tests).
    """
    assert isinstance(StubArmClient(fake_clock), ArmClient)
    assert isinstance(StubBaseClient(fake_clock), BaseClient)


def test_stub_arm_transport_sets_flag_and_records(stub_arm):
    """
    Set in_transport_posture after a successful 'transport' move and record the call.

    Requirement: VR-1 (L1 test doubles for the SD5.5 tests).
    """
    handle = stub_arm.move_named('transport', 10.0)
    assert handle.poll().status is StepStatus.PENDING
    assert stub_arm.snapshot().moving
    assert poll_until_done(handle).status is StepStatus.SUCCEEDED
    assert stub_arm.snapshot().in_transport_posture and not stub_arm.snapshot().moving
    assert stub_arm.calls == [('move_named', 'transport', 10.0)]
    stub_arm.move_joints((0.0,) * 7, 10.0)
    assert not stub_arm.snapshot().in_transport_posture


def test_stub_arm_ik_and_failures(fake_clock):
    """
    Return scripted IK joints or refusals, and scripted move failures.

    Requirement: VR-1 (L1 test doubles for the SD5.5 tests).
    """
    arm = StubArmClient(fake_clock, ik_joints=(0.2,) * 7)
    assert poll_until_done(arm.compute_arm_goal((0.4, 0, 0.1), (0, 0, -1))).payload == (0.2,) * 7
    refusing = StubArmClient(fake_clock, ik_joints=None, ik_reason='no solution',
                             move_fails='controller error')
    result = poll_until_done(refusing.compute_arm_goal((2.0, 0, 0), (0, 0, -1)))
    assert result.status is StepStatus.FAILED and result.reason == 'no solution'
    assert poll_until_done(refusing.move_named('home', 8.0)).reason == 'controller error'
    hanging = StubArmClient(fake_clock, polls_until_done=HANG)
    hanging.move_named('transport', 8.0)
    assert hanging.snapshot().moving
    hanging.moving_override = False
    assert not hanging.snapshot().moving


def test_stub_base_stop_offset_hang_and_cancel(fake_clock):
    """
    Report goal + stop_offset as the measured pose; hang forever; record cancel.

    Requirement: VR-1 (stub for the FR-7 measured-pose tests).
    """
    base = StubBaseClient(fake_clock, stop_offset=(0.03, -0.02, 0.01))
    result = poll_until_done(base.move_to(Pose2D(1.0, 0.5, 0.2), 'odom'))
    assert result.status is StepStatus.SUCCEEDED
    stop = result.payload
    assert (stop.x, stop.y, stop.yaw) == pytest.approx((1.03, 0.48, 0.21))
    hanging = StubBaseClient(fake_clock, polls_until_done=HANG)
    handle = hanging.move_to(Pose2D(1.0, 0.0, 0.0), 'odom')
    assert poll_until_done(handle, limit=50).status is StepStatus.PENDING
    assert hanging.snapshot().moving
    handle.cancel()
    assert handle.cancelled and not hanging.snapshot().moving
    assert handle.poll().status is StepStatus.FAILED
    still = StubBaseClient(fake_clock, polls_until_done=HANG)
    still.moving_override = False
    still.move_to(Pose2D(1.0, 0.0, 0.0), 'odom')
    assert not still.snapshot().moving


def test_stub_base_reports_frame_and_refuses_other_frames(fake_clock):
    """
    Report the odometry frame in the snapshot and fail goals sent in another frame.

    Requirement: VR-1 (stub behaves like base_interface, ADR-007 / FR-7).
    """
    base = StubBaseClient(fake_clock, start_pose=Pose2D(1.0, 2.0, 0.5))
    assert base.snapshot().frame_id == 'odom'
    result = poll_until_done(base.move_to(Pose2D(1.0, 0.0, 0.0), 'centaurus_task'))
    assert result.status is StepStatus.FAILED
    assert 'centaurus_task' in result.reason and 'odom' in result.reason
    assert not base.snapshot().moving
    assert StubBaseClient(fake_clock, frame_id='').snapshot().frame_id == ''


def test_stub_status_flags_are_scriptable(stub_arm, stub_base):
    """
    Script e-stop, watchdog and status age (connection loss) in the snapshots.

    Requirement: VR-1 (L1 test doubles for the SD5.5 tests).
    """
    stub_base.estop = True
    stub_base.watchdog_tripped = True
    stub_base.status_age_s = 2.5
    stub_arm.status_age_s = float('inf')
    snap = stub_base.snapshot()
    assert snap.estop and snap.watchdog_tripped and snap.age_s == 2.5
    assert stub_arm.snapshot().age_s == float('inf')


def test_transition_table_matches_agreed_state_machine():
    """
    Contain exactly the agreed transitions (Intermediate Review slide 25, CLAUDE.md §5).

    Requirement: FR-7, SR-4.
    """
    expected = {'IDLE', 'VALIDATE', 'ARM_TRANSPORT', 'BASE_MOVE', 'ARM_REACH', 'DONE', 'FAILED',
                'STOP'}
    assert {s.value for s in State} == expected
    stop_sources = {s for (s, e), new in TRANSITIONS.items() if new is State.STOP}
    assert stop_sources == MOVING_STATES
    assert [s for (s, e) in TRANSITIONS if s is State.STOP] == [State.STOP]
    assert TRANSITIONS[(State.STOP, Event.RESET)] is State.IDLE
    assert TRANSITIONS[(State.FAILED, Event.ACKNOWLEDGED)] is State.IDLE
