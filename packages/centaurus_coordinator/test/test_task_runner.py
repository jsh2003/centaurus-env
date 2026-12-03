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
L1 TDD tests for centaurus_coordinator.core.task_runner with stub clients (SD5.5, FR-7, FR-8).

TDD: written before the implementation (red); the xfail markers were removed once
TaskRunner was implemented (green, 18 Nov 2026). The
StubArmClient / StubBaseClient doubles replace the ROS clients (constructor injection) and the
FakeClock drives the fallback step timeouts.

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.task_runner, test/doubles.py.
Units and frames: m, rad; targets in the task frame, StubBaseClient goals and poses in its
    odometry frame ('odom', ADR-007); time in s (FakeClock).
Deliberately NOT done here: no ROS (L1).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

import math

from centaurus_coordinator.core.clients import ArmSnapshot, EndEffectorPose
from centaurus_coordinator.core.safety_supervisor import SafetySupervisor
from centaurus_coordinator.core.state_machine import State
from centaurus_coordinator.core.target_splitter import BaseOnlyTarget, TaskTarget
from centaurus_coordinator.core.task_frame import Pose2D
from centaurus_coordinator.core.task_runner import TaskRunner
from doubles import HANG, StubArmClient, StubBaseClient
import pytest

TARGET = TaskTarget((2.0, 0.0, 0.5), (0.0, 0.0, -1.0))


def make_runner(arm, base, splitter_config, runner_config, clock,
                operator_age=lambda: 0.0):
    """Build a TaskRunner with the given doubles (operator heartbeat fresh unless given)."""
    return TaskRunner(arm, base, splitter_config, SafetySupervisor(1.0, 0.5), runner_config,
                      clock, operator_heartbeat_age=operator_age)


def run_until(runner, predicate, max_ticks=200, clock=None, dt_s=0.05):
    """Tick (advancing the fake clock) until predicate(snapshot) holds; return the snapshot."""
    snapshot = runner.snapshot()
    for _ in range(max_ticks):
        if predicate(snapshot):
            return snapshot
        if clock is not None:
            clock.advance(dt_s)
        snapshot = runner.tick()
    raise AssertionError(f'condition not reached, last state {snapshot.state}')


def test_steps_run_in_order_and_each_waits_for_the_previous(stub_arm, stub_base,
                                                            splitter_config, runner_config,
                                                            fake_clock):
    """Run arm transport, then base, then IK + arm reach; nothing starts early (FR-7)."""
    runner = make_runner(stub_arm, stub_base, splitter_config, runner_config, fake_clock)
    assert runner.submit(TARGET).ok
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success and final.state in (State.DONE, State.IDLE)
    kinds = [c[0] for c in stub_arm.calls]
    assert kinds == ['move_named', 'compute_arm_goal', 'move_joints']
    assert stub_arm.calls[0][1] == 'transport' and stub_arm.calls[0][2] >= 8.0
    assert len(stub_base.calls) == 1 and stub_base.calls[0][2] == 'odom'
    assert stub_arm.handles[0].done


def test_arm_goal_recomputed_from_measured_stop_pose(fake_clock, splitter_config,
                                                     runner_config):
    """Send the IK the target as seen from where the base actually stopped (FR-7)."""
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, start_pose=Pose2D(0.0, 0.0, 0.0),
                          stop_offset=(-0.03, 0.04, 0.0))
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.finished, clock=fake_clock)
    ik_call = next(c for c in arm.calls if c[0] == 'compute_arm_goal')
    assert ik_call[1] == pytest.approx((0.53, -0.04, 0.1))


def test_base_goal_and_stop_pose_converted_between_task_and_odometry_frame(
        fake_clock, splitter_config, runner_config):
    """
    Send the base goal in the odometry frame and convert the stop pose back (ADR-007).

    Start pose in odom (1, 2, 90 deg) = task origin (rotation centre, ADR-013), task x = odom
    +y. The base goal task (1.5, 0, 0) is odom (1, 3.5, 90 deg). The base stops at odom
    (0.96, 3.47) = task (1.47, 0.04), so the IK must see (0.53, -0.04, 0.1).

    Requirement: FR-7 (arm goal from the measured stop pose), FR-4.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, start_pose=Pose2D(1.0, 2.0, math.pi / 2),
                          stop_offset=(-0.04, -0.03, 0.0))
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    assert runner.submit(TARGET).ok
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success
    _, goal, frame_id = base.calls[0]
    assert frame_id == 'odom'
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((1.0, 3.5, math.pi / 2))
    ik_call = next(c for c in arm.calls if c[0] == 'compute_arm_goal')
    assert ik_call[1] == pytest.approx((0.53, -0.04, 0.1))


def test_submit_refused_while_base_pose_frame_unknown(fake_clock, splitter_config,
                                                      runner_config):
    """
    Refuse a task with a reason while no BaseStatus frame is known (task frame not fixable).

    Requirement: FR-3 (refuse with a reason), ADR-007.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, frame_id='')
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    refused = runner.submit(TARGET)
    assert not refused.ok and 'frame' in refused.reason
    assert runner.snapshot().state is State.IDLE
    assert arm.calls == [] and base.calls == []


def test_unreachable_target_fails_without_moving(stub_arm, stub_base, splitter_config,
                                                 runner_config, fake_clock):
    """Finish FAILED with the splitter's reason and send nothing to the robots (FR-3)."""
    runner = make_runner(stub_arm, stub_base, splitter_config, runner_config, fake_clock)
    runner.submit(TaskTarget((2.0, 0.0, 1.6), (0.0, 0.0, -1.0)))
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'FR-3' in final.message
    assert stub_arm.calls == [] and stub_base.calls == []
    assert run_until(runner, lambda s: s.state is State.IDLE, clock=fake_clock)


def test_cancel_during_base_move_stops_both_and_requires_reset(fake_clock, splitter_config,
                                                               runner_config):
    """Cancel both active steps in the cancel call itself and enter STOP (FR-8, SR-4)."""
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    runner.cancel('operator cancel')
    assert base.handles[-1].cancelled
    assert runner.snapshot().state is State.STOP and runner.snapshot().reset_required
    assert not runner.submit(TARGET).ok
    assert runner.reset().ok
    assert runner.snapshot().state is State.IDLE


def test_base_time_limit_of_base_interface_fails_task(fake_clock, splitter_config,
                                                      runner_config):
    """
    Fail (not STOP) with the reason of base_interface when its own time limit ends the move.

    base_interface is the only owner of the distance-dependent base time limit; the runner
    passes its reason on unchanged.

    Requirement: FR-4, FR-7 (FAILED, no retry).
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, move_fails='time limit 42.0 s exceeded')
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and final.state in (State.FAILED, State.IDLE)
    assert 'time limit 42.0 s exceeded' in final.message
    assert not final.reset_required
    assert not any(c[0] in ('compute_arm_goal', 'move_joints') for c in arm.calls)


@pytest.mark.parametrize('reason', [
    'ArmStatus stale: 0.51 s > 0.35 s (arm link lost, SR-5)',
    'operator heartbeat lost: 0.52 s > 0.50 s (SR-5)',
    'watchdog: heartbeat stale 0.54 s > 0.50 s',
])
def test_link_loss_in_the_base_step_stops_with_reset(fake_clock, splitter_config, runner_config,
                                                     reason):
    """
    STOP with manual reset (not FAILED) when base_interface ends the move on a lost link.

    Lab 2 Dec, R7b: base_interface stopped on a stale ArmStatus and the task went FAILED -> IDLE
    without a reset. SR-5 asks that an operator must restart the task.

    Requirement: SR-5, SR-4.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, move_fails=reason)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.state is State.STOP and final.reset_required and not final.success
    assert reason in final.message
    assert not any(c[0] in ('compute_arm_goal', 'move_joints') for c in arm.calls)


def test_link_loss_in_an_arm_step_stops_with_reset(fake_clock, splitter_config, runner_config):
    """
    STOP with manual reset when arm_interface ends the transport move on a lost Kinova link.

    Requirement: SR-5, SR-4.
    """
    arm = StubArmClient(fake_clock, move_fails='arm joint states lost (SR-5)')
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.state is State.STOP and final.reset_required
    assert not any(c[0] == 'move_to' for c in base.calls)


def test_base_step_timeout_fails_task(fake_clock, splitter_config, runner_config):
    """
    Fail (not STOP) and cancel the base when it never answers but stands still.

    Fallback only (constant, 120 s here): not before the timeout, and not much later.
    BaseStatus.moving is false at the timeout, so the robot already stands still.

    Requirement: FR-7 (FAILED, no retry).
    """
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    base.moving_override = False
    t_start = fake_clock()
    final = run_until(runner, lambda s: s.finished, max_ticks=2000, clock=fake_clock, dt_s=0.1)
    assert not final.success and final.state in (State.FAILED, State.IDLE)
    assert runner_config.base_step_timeout_s <= fake_clock() - t_start <= 125.0
    assert base.handles[-1].cancelled
    assert not final.reset_required


def test_base_step_timeout_while_moving_stops_task(fake_clock, splitter_config, runner_config):
    """
    Enter STOP (reset required) when the base never answers and still drives.

    BaseStatus.moving is true at the timeout: base_interface does not answer but still
    commands velocity, a software failure (SR-5). The base is cancelled and nothing moves until
    the operator resets (SR-4).

    Requirement: SR-4, SR-5, FR-7.
    """
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    t_start = fake_clock()
    final = run_until(runner, lambda s: s.state is State.STOP, max_ticks=2000,
                      clock=fake_clock, dt_s=0.1)
    assert final.state is State.STOP and final.reset_required
    assert runner_config.base_step_timeout_s <= fake_clock() - t_start <= 125.0
    assert base.handles[-1].cancelled


def test_ik_refusal_fails_with_reason(fake_clock, splitter_config, runner_config):
    """
    Fail with the IK reason when the arm cannot reach from where the base stopped.

    Requirement: FR-3, FR-7.
    """
    arm = StubArmClient(fake_clock, ik_joints=None, ik_reason='no IK solution')
    runner = make_runner(arm, StubBaseClient(fake_clock), splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'no IK solution' in final.message
    assert not any(c[0] == 'move_joints' for c in arm.calls)


def test_lost_base_status_triggers_safety_stop(fake_clock, splitter_config, runner_config):
    """Enter STOP and cancel the base when BaseStatus is older than 1 s (SR-5)."""
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    base.status_age_s = 1.5
    snapshot = runner.tick()
    assert snapshot.state is State.STOP and base.handles[-1].cancelled


def test_reports_remaining_distance_during_base_move(fake_clock, splitter_config,
                                                     runner_config):
    """Report a positive remaining distance while the base drives (feedback, FR-8)."""
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    snapshot = run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    assert snapshot.remaining_distance_m > 0.0


def test_cancel_during_arm_transport_cancels_the_arm_now(fake_clock, splitter_config,
                                                         runner_config):
    """
    Cancel the running arm move in the cancel call itself and enter STOP; no base goal is sent.

    Requirement: FR-8 (stop within 1 s), SR-4.
    """
    arm = StubArmClient(fake_clock, polls_until_done=HANG)
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.ARM_TRANSPORT, clock=fake_clock)
    runner.cancel('operator cancel')
    assert arm.handles[-1].cancelled
    assert runner.snapshot().state is State.STOP and runner.snapshot().reset_required
    runner.tick()
    assert base.calls == []


def test_second_task_refused_while_one_is_running(stub_arm, stub_base, splitter_config,
                                                  runner_config, fake_clock):
    """
    Refuse a second submit with a reason while a task runs; the first one is not disturbed.

    Requirement: FR-7.
    """
    runner = make_runner(stub_arm, stub_base, splitter_config, runner_config, fake_clock)
    assert runner.submit(TARGET).ok
    second = runner.submit(TARGET)
    assert not second.ok and 'already active' in second.reason
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success


def test_arm_step_timeout_while_moving_stops_task(fake_clock, splitter_config, runner_config):
    """
    Enter STOP (reset required) when the arm never answers and still moves.

    Same rule as the base fallback timeout: ArmStatus.moving is read before the cancel.

    Requirement: SR-4, SR-5, FR-7.
    """
    arm = StubArmClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(arm, StubBaseClient(fake_clock), splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.ARM_TRANSPORT, clock=fake_clock)
    t_start = fake_clock()
    final = run_until(runner, lambda s: s.state is State.STOP, max_ticks=2000,
                      clock=fake_clock, dt_s=0.1)
    assert final.reset_required and 'still moves' in final.message
    assert runner_config.arm_step_timeout_s <= fake_clock() - t_start <= 65.0
    assert arm.handles[-1].cancelled


def test_arm_step_timeout_standing_still_fails_task(fake_clock, splitter_config, runner_config):
    """
    Fail (not STOP) and cancel the arm step when the arm never answers but stands still.

    Requirement: FR-7 (FAILED, no retry).
    """
    arm = StubArmClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(arm, StubBaseClient(fake_clock), splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.ARM_TRANSPORT, clock=fake_clock)
    arm.moving_override = False
    final = run_until(runner, lambda s: s.finished, max_ticks=2000, clock=fake_clock, dt_s=0.1)
    assert not final.success and final.state in (State.FAILED, State.IDLE)
    assert not final.reset_required and 'did not answer' in final.message
    assert arm.handles[-1].cancelled


class LateTransportArm(StubArmClient):
    """StubArmClient whose ArmStatus confirms the transport posture only after a delay."""

    def __init__(self, clock, confirm_after_s):
        """Report in_transport_posture only from confirm_after_s after the move succeeded."""
        super().__init__(clock)
        self.confirm_after_s = confirm_after_s
        self.succeeded_at = None

    def snapshot(self):
        """Hide the transport flag until the status 'arrives'."""
        snap = super().snapshot()
        if snap.in_transport_posture and self.succeeded_at is None:
            self.succeeded_at = self.clock()
        late = (self.succeeded_at is None
                or self.clock() - self.succeeded_at < self.confirm_after_s)
        return ArmSnapshot(snap.in_transport_posture and not late, snap.moving, snap.age_s)


def test_base_waits_for_the_transport_posture_to_be_confirmed(fake_clock, splitter_config,
                                                              runner_config):
    """
    Start the base only after ArmStatus confirms the transport posture (status lags the move).

    Requirement: SR-6, FR-7.
    """
    arm = LateTransportArm(fake_clock, confirm_after_s=0.3)
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success
    assert len(base.calls) == 1


def test_base_never_starts_without_the_transport_posture(fake_clock, splitter_config,
                                                         runner_config):
    """
    Fail with the SR-6 reason when ArmStatus never confirms the transport posture; no base goal.

    Requirement: SR-6.
    """
    arm = LateTransportArm(fake_clock, confirm_after_s=float('inf'))
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'SR-6' in final.message
    assert base.calls == []


def _done_with_pose(fake_clock, splitter_config, runner_config, pose):
    """Run a task whose reach move reports pose; the base stops 3 cm short, 4 cm left."""
    arm = StubArmClient(fake_clock, end_effector_pose=pose)
    base = StubBaseClient(fake_clock, stop_offset=(-0.03, 0.04, 0.0))
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    assert runner.submit(TARGET).ok
    return run_until(runner, lambda s: s.finished, clock=fake_clock)


def test_error_estimate_zero_when_the_arm_reaches_the_ik_target(fake_clock, splitter_config,
                                                                runner_config):
    """
    Estimate 0 m / 0 deg when FK reports exactly the arm-base-frame target the IK got.

    The IK target is (0.53, -0.04, 0.1) because the base stopped at (1.47, 0.04) (see
    test_arm_goal_recomputed_from_measured_stop_pose). Requirement: ExecuteTask error estimate.
    """
    final = _done_with_pose(fake_clock, splitter_config, runner_config,
                            EndEffectorPose((0.53, -0.04, 0.1), (0.0, 0.0, -1.0)))
    assert final.success
    assert final.position_error_m == pytest.approx(0.0, abs=1e-9)
    assert final.orientation_error_deg == pytest.approx(0.0, abs=1e-6)


def test_error_estimate_reports_offset_and_tilt(fake_clock, splitter_config, runner_config):
    """Report a 2 cm FK offset and a 5 deg tilt of the tool axis in the task frame."""
    tilt = math.radians(5.0)
    final = _done_with_pose(fake_clock, splitter_config, runner_config,
                            EndEffectorPose((0.55, -0.04, 0.1),
                                            (math.sin(tilt), 0.0, -math.cos(tilt))))
    assert final.position_error_m == pytest.approx(0.02)
    assert final.orientation_error_deg == pytest.approx(5.0)


def test_no_estimate_without_reported_pose(fake_clock, splitter_config, runner_config):
    """Report NaN, not a misleading 0.0, when arm_interface sends no end-effector pose."""
    final = _done_with_pose(fake_clock, splitter_config, runner_config, None)
    assert final.success
    assert math.isnan(final.position_error_m) and math.isnan(final.orientation_error_deg)


def test_no_estimate_for_a_failed_task(fake_clock, splitter_config, runner_config):
    """Report NaN for a task that did not reach DONE."""
    arm = StubArmClient(fake_clock, ik_joints=None,
                        end_effector_pose=EndEffectorPose((0.5, 0.0, 0.1), (0.0, 0.0, -1.0)))
    runner = make_runner(arm, StubBaseClient(fake_clock), splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and math.isnan(final.position_error_m)


def test_vr2_note_gives_target_and_arm_relative_tool_axis_angles(fake_clock, splitter_config,
                                                                 runner_config):
    """
    Log target heading / tilt and the achieved arm-relative heading / tilt at DONE (VR-2).

    Tool axis tilted 5 deg from straight down towards +x: tilt -85 deg, heading 0 deg.
    """
    tilt = math.radians(5.0)
    final = _done_with_pose(fake_clock, splitter_config, runner_config,
                            EndEffectorPose((0.53, -0.04, 0.1),
                                            (math.sin(tilt), 0.0, -math.cos(tilt))))
    assert 'target heading nan deg, tilt -90.0 deg' in final.vr2_note
    assert 'achieved heading 0.0 deg relative to the arm base, tilt -85.0 deg' in final.vr2_note


def test_no_vr2_note_without_reported_pose(fake_clock, splitter_config, runner_config):
    """Leave the VR-2 note empty when no end-effector pose was reported."""
    assert _done_with_pose(fake_clock, splitter_config, runner_config, None).vr2_note == ''


def test_lost_operator_heartbeat_stops_task_and_blocks_new_ones(fake_clock, splitter_config,
                                                                runner_config):
    """
    Enter STOP and cancel the base when the operator heartbeat is lost; refuse a new task.

    Requirement: SR-5 (operator link, ADR-008), SR-4.
    """
    age = {'s': 0.0}
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock, operator_age=lambda: age['s'])
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    age['s'] = 0.7
    snapshot = runner.tick()
    assert snapshot.state is State.STOP and 'operator heartbeat' in snapshot.message
    assert base.handles[-1].cancelled
    assert runner.reset().ok
    refused = runner.submit(TARGET)
    assert not refused.ok and 'operator heartbeat' in refused.reason


# ------------------------------------------------------------ reset clears the base watchdog
# The base watchdog latches at every base_interface start and after every e-stop (SR-4), and
# only a reset clears it. task_server refuses every task while it is latched (SR-5), so the
# operator reset (/centaurus/reset) must clear it too, also in IDLE (lab 25 Nov 2026).

def test_reset_in_idle_clears_tripped_base_watchdog(fake_clock, splitter_config, runner_config):
    """Reset in IDLE asks the base to clear its latched watchdog; then a task is accepted."""
    base = StubBaseClient(fake_clock)
    base.watchdog_tripped = True
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    refused = runner.submit(TARGET)
    assert not refused.ok and 'base watchdog tripped' in refused.reason
    assert runner.reset().ok
    assert base.watchdog_resets == 1 and not base.watchdog_tripped
    assert runner.snapshot().state is State.IDLE
    assert runner.submit(TARGET).ok


def test_reset_in_idle_reports_why_base_watchdog_stays_tripped(fake_clock, splitter_config,
                                                               runner_config):
    """Refuse the reset with the base's own reason when the latch cannot be cleared (SR-5)."""
    base = StubBaseClient(fake_clock)
    base.watchdog_tripped = True
    base.watchdog_reset_refusal = 'watchdog: e-stop active'
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    refused = runner.reset()
    assert not refused.ok and 'e-stop active' in refused.reason
    assert base.watchdog_resets == 1 and base.watchdog_tripped
    assert not runner.submit(TARGET).ok


def test_reset_in_idle_without_tripped_watchdog_is_refused(fake_clock, splitter_config,
                                                           runner_config):
    """Keep refusing a reset in IDLE when there is nothing to reset; the base is not asked."""
    base = StubBaseClient(fake_clock)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    refused = runner.reset()
    assert not refused.ok and 'IDLE' in refused.reason
    assert base.watchdog_resets == 0


def test_reset_after_stop_also_clears_base_watchdog(fake_clock, splitter_config, runner_config):
    """After a STOP with a latched base watchdog one reset returns to IDLE and clears both."""
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    runner.cancel('operator cancel')
    base.watchdog_tripped = True
    assert runner.reset().ok
    assert runner.snapshot().state is State.IDLE
    assert base.watchdog_resets == 1 and not base.watchdog_tripped


def test_reset_never_asks_the_base_while_a_step_runs(fake_clock, splitter_config,
                                                     runner_config):
    """Refuse a reset in a moving state and leave the base watchdog alone (SR-4, SR-5)."""
    arm = StubArmClient(fake_clock, polls_until_done=HANG)
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.ARM_TRANSPORT, clock=fake_clock)
    base.watchdog_tripped = True
    assert not runner.reset().ok
    assert base.watchdog_resets == 0


# ---------------------------------------------------------------- base-only task (ADR-015)

BASE_ONLY = BaseOnlyTarget(Pose2D(1.5, 0.2, 0.0))


def test_base_only_task_runs_transport_then_base_and_ends(fake_clock, splitter_config,
                                                          runner_config):
    """
    Run arm transport, then the base to the given pose (odometry frame), then DONE; no IK/reach.

    Start odom (1, 2, 90 deg) = task origin; task goal (1.5, 0.2, 0) is odom (0.8, 3.5, 90 deg).

    Requirement: FR-7 (step order), SR-6 (transport first), ADR-007, ADR-015.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, start_pose=Pose2D(1.0, 2.0, math.pi / 2))
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    assert runner.submit(BASE_ONLY).ok
    states = []
    final = run_until(runner, lambda s: states.append(s.state) or s.finished, clock=fake_clock)
    assert final.success and final.state in (State.DONE, State.IDLE)
    assert State.ARM_REACH not in states and State.BASE_MOVE in states
    assert [c[0] for c in arm.calls] == ['move_named']
    assert arm.calls[0][1] == 'transport' and arm.calls[0][2] >= 8.0
    _, goal, frame_id = base.calls[0]
    assert len(base.calls) == 1 and frame_id == 'odom'
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((0.8, 3.5, math.pi / 2))
    assert arm.in_transport_posture


def test_base_only_task_reports_the_measured_stop_error(fake_clock, splitter_config,
                                                        runner_config):
    """
    Log the stop pose against the base goal (odometry): 3 cm short, 4 cm left, 0.05 rad.

    Requirement: FR-4 (measured stop pose), ADR-015.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, stop_offset=(-0.03, 0.04, 0.05))
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(BASE_ONLY)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success
    assert final.position_error_m == pytest.approx(0.05)
    assert final.orientation_error_deg == pytest.approx(math.degrees(0.05))
    assert 'base only' in final.vr2_note


def test_base_only_task_fails_with_the_base_reason(fake_clock, splitter_config, runner_config):
    """
    Finish FAILED (robot stands still, no retry) with the reason of base_interface.

    Requirement: FR-4, FR-7, ADR-015.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, move_fails='time limit 42.0 s exceeded')
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(BASE_ONLY)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and '42.0' in final.message
    assert not final.reset_required
    assert [c[0] for c in arm.calls] == ['move_named']


def test_base_only_task_cancel_stops_and_requires_reset(fake_clock, splitter_config,
                                                        runner_config):
    """
    Cancel the base in the cancel call itself, enter STOP, refuse new tasks until the reset.

    Requirement: FR-8, SR-4, ADR-015.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(BASE_ONLY)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    runner.cancel('operator cancel')
    assert base.handles[-1].cancelled
    assert runner.snapshot().state is State.STOP and runner.snapshot().reset_required
    assert not runner.submit(BASE_ONLY).ok
    assert runner.reset().ok and runner.snapshot().state is State.IDLE


def test_base_only_task_never_drives_without_the_transport_posture(fake_clock, splitter_config,
                                                                   runner_config):
    """
    Fail with the SR-6 reason when ArmStatus never confirms the transport posture; no base goal.

    Requirement: SR-6, ADR-015.
    """
    arm = LateTransportArm(fake_clock, confirm_after_s=float('inf'))
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(BASE_ONLY)
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'SR-6' in final.message
    assert base.calls == []


def test_base_only_task_with_nan_goal_fails_without_moving(stub_arm, stub_base, splitter_config,
                                                           runner_config, fake_clock):
    """Finish FAILED with a reason and send nothing to the robots (ADR-015, FR-3)."""
    runner = make_runner(stub_arm, stub_base, splitter_config, runner_config, fake_clock)
    runner.submit(BaseOnlyTarget(Pose2D(math.nan, 0.0, 0.0)))
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'ADR-015' in final.message
    assert stub_arm.calls == [] and stub_base.calls == []


def test_full_task_after_a_base_only_task_runs_all_three_steps(fake_clock, splitter_config,
                                                               runner_config):
    """
    Keep no base-only state between tasks: the next full task still reaches with the arm.

    Requirement: FR-7, ADR-015.
    """
    arm = StubArmClient(fake_clock)
    base = StubBaseClient(fake_clock)
    runner = make_runner(arm, base, splitter_config, runner_config, fake_clock)
    runner.submit(BASE_ONLY)
    run_until(runner, lambda s: s.finished, clock=fake_clock)
    run_until(runner, lambda s: s.state is State.IDLE, clock=fake_clock)
    assert runner.submit(TARGET).ok
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert final.success
    assert [c[0] for c in arm.calls] == ['move_named', 'move_named', 'compute_arm_goal',
                                         'move_joints']
