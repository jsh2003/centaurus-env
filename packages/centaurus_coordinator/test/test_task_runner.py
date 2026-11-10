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

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor). The
StubArmClient / StubBaseClient doubles replace the ROS clients (constructor injection) and the
FakeClock drives time limits.

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.task_runner, test/doubles.py.
Units and frames: m, rad in the task frame; time in s (FakeClock).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

from centaurus_coordinator.core.safety_supervisor import SafetySupervisor
from centaurus_coordinator.core.state_machine import State
from centaurus_coordinator.core.target_splitter import TaskTarget
from centaurus_coordinator.core.task_frame import Pose2D
from centaurus_coordinator.core.task_runner import TaskRunner
from doubles import HANG, StubArmClient, StubBaseClient
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.5: task runner not implemented')

TARGET = TaskTarget((2.0, 0.0, 0.5), (0.0, 0.0, -1.0))


def make_runner(arm, base, splitter_config, runner_config, clock):
    """Build a TaskRunner with the given doubles."""
    return TaskRunner(arm, base, splitter_config, SafetySupervisor(1.0), runner_config, clock)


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


@tdd_red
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
    assert len(stub_base.calls) == 1 and stub_base.calls[0][2] == 'centaurus_task'
    assert stub_arm.handles[0].done


@tdd_red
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


@tdd_red
def test_unreachable_target_fails_without_moving(stub_arm, stub_base, splitter_config,
                                                 runner_config, fake_clock):
    """Finish FAILED with the splitter's reason and send nothing to the robots (FR-3)."""
    runner = make_runner(stub_arm, stub_base, splitter_config, runner_config, fake_clock)
    runner.submit(TaskTarget((2.0, 0.0, 1.6), (0.0, 0.0, -1.0)))
    final = run_until(runner, lambda s: s.finished, clock=fake_clock)
    assert not final.success and 'FR-3' in final.message
    assert stub_arm.calls == [] and stub_base.calls == []
    assert run_until(runner, lambda s: s.state is State.IDLE, clock=fake_clock)


@tdd_red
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


@tdd_red
def test_base_time_limit_fails_task(fake_clock, splitter_config, runner_config):
    """
    Fail (not STOP) and cancel the base when the base step exceeds its time limit.

    Requirement: FR-7 (FAILED, no retry).
    """
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    final = run_until(runner, lambda s: s.finished, max_ticks=2000, clock=fake_clock, dt_s=0.1)
    assert not final.success and final.state in (State.FAILED, State.IDLE)
    assert base.handles[-1].cancelled
    assert not final.reset_required


@tdd_red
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


@tdd_red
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


@tdd_red
def test_reports_remaining_distance_during_base_move(fake_clock, splitter_config,
                                                     runner_config):
    """Report a positive remaining distance while the base drives (feedback, FR-8)."""
    base = StubBaseClient(fake_clock, polls_until_done=HANG)
    runner = make_runner(StubArmClient(fake_clock), base, splitter_config, runner_config,
                         fake_clock)
    runner.submit(TARGET)
    snapshot = run_until(runner, lambda s: s.state is State.BASE_MOVE, clock=fake_clock)
    assert snapshot.remaining_distance_m > 0.0
