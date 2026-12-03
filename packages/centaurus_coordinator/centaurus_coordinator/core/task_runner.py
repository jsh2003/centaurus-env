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
Task runner: drives the state machine through the three steps (SD5.4, SD5.5, FR-7, FR-8).

Owner role: coordinator / sequencer (Hof) with target decomposition (SD5.4).

What it does (one tick() per timer cycle of task_server, e.g. 20 Hz; never blocks):
    VALIDATE       check the target, compute the base goal in the task frame (FR-3); the task
                   frame was fixed in submit() from the base pose at that moment
    ARM_TRANSPORT  arm -> 'transport' named pose (duration task.arm_transport_duration_s >= 8 s)
    BASE_MOVE      only after ARM_TRANSPORT succeeded AND may_start_base_move (SR-6); base -> goal,
                   sent in the odometry frame (task_to_odom, ADR-007)
    ARM_REACH      arm target recomputed from the MEASURED stop pose (odom_to_task, FR-7) ->
                   ComputeArmGoal -> move_joints
    DONE / FAILED  result reported, then ACKNOWLEDGED -> IDLE (no retry)
    Base-only task (BaseOnlyTarget, ExecuteTask mode 'base_only', ADR-015): VALIDATE takes the
    base goal as given (no splitting), ARM_TRANSPORT and BASE_MOVE run exactly as above, and the
    base arrival ends the task (BASE_ONLY_SUCCEEDED -> DONE); the arm stays in transport. The
    logged error estimate is the measured stop pose against the base goal (odometry).
    Every tick the SafetySupervisor is evaluated; stop -> SAFETY_STOP. cancel() -> CANCEL. On STOP
    the active handles are cancelled immediately (both robots stop within 1 s, FR-8) and pending
    goals are discarded (SR-4); only reset() leaves STOP.

Called by: task_server_node (ExecuteTask execute callback, timer, reset service).
Calls: state_machine, target_splitter, task_frame, safety_supervisor, clients (ArmClient,
    BaseClient — constructor-injected).

Frames and units: targets and the computed base goal in the task frame; everything exchanged
    with the BaseClient in the odometry frame of base_interface (this module is the only place
    that converts, ADR-007); seconds from the injected clock.

Time limits: base_interface owns the real base time limit (distance-dependent, FR-4) and
    reports it as a failed step; the runner only keeps constant fallback timeouts per step
    (task.arm_step_timeout_s, task.base_step_timeout_s) in case a layer never answers. At such a
    timeout the runner reads ArmStatus.moving / BaseStatus.moving BEFORE it cancels: still
    moving -> STOP with manual reset (SR-4, SR-5), standing still -> FAILED (ADR-007;
    arm rule added by Hof, 18 Nov).

Link loss inside a step (SR-5, lab 2 Dec R7b): a layer that ends its step because a link or its
    watchdog was lost (reason contains 'SR-5' or starts with 'watchdog') ends the task in STOP
    with manual reset, not in FAILED: base_interface stops the base on a stale ArmStatus 0.35 s
    after the arm link is lost, before the supervisor's own status timeout (1 s) fires.

Deliberately NOT done here: no ROS, no publishing (the node publishes TaskSnapshot as TaskStatus).
"""

from collections.abc import Callable
from dataclasses import dataclass
import math

from centaurus_coordinator.core import target_splitter, task_frame
from centaurus_coordinator.core.clients import (ArmClient, BaseClient, EndEffectorPose, StepHandle,
                                                StepStatus)
from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.safety_supervisor import SafetyInputs, SafetySupervisor
from centaurus_coordinator.core.state_machine import (Event, MOVING_STATES, State,
                                                      TaskStateMachine)
from centaurus_coordinator.core.target_splitter import BaseOnlyTarget, SplitterConfig, TaskTarget


def is_link_loss_failure(reason: str) -> bool:
    """
    Return True if a failed step was ended by a lost link or a tripped watchdog (SR-5).

    Parameters
    ----------
    reason
        Failure reason reported by arm_interface or base_interface, e.g. 'ArmStatus stale:
        0.51 s > 0.35 s (arm link lost, SR-5)' or 'watchdog: heartbeat stale'.

    Returns
    -------
    bool
        True if the reason names SR-5 or starts with 'watchdog'.

    """
    return 'SR-5' in reason or reason.startswith('watchdog')


@dataclass(frozen=True)
class RunnerConfig:
    """
    Timing settings (common.yaml task.*).

    Attributes
    ----------
    arm_transport_duration_s
        Duration of the transport move [s] (>= 8).
    arm_reach_duration_s
        Duration of the reach move [s] (>= 8).
    arm_step_timeout_s
        Time limit of one arm step [s].
    base_step_timeout_s
        Fallback time limit of the base step [s] (task.base_step_timeout_s). Constant and
        larger than any time limit base_interface computes itself; only fires if
        base_interface never finishes the MoveBase goal.

    """

    arm_transport_duration_s: float
    arm_reach_duration_s: float
    arm_step_timeout_s: float
    base_step_timeout_s: float


@dataclass(frozen=True)
class TaskSnapshot:
    """
    Everything the node publishes (TaskStatus / ExecuteTask feedback and result).

    Attributes
    ----------
    state
        Current state.
    step
        Human-readable step text.
    message
        Last reason / event text.
    reset_required
        SR-4 flag.
    remaining_distance_m
        Remaining base distance during BASE_MOVE, else 0.0.
    finished
        True once DONE or FAILED or STOP was reached for the current task.
    success
        True only for DONE.
    position_error_m
        Logged self-estimate of the end-effector error [m] (DONE only): achieved pose from the
        MoveArm result (forward kinematics, arm base frame) moved into the task frame with the
        MEASURED base stop pose. NaN = no estimate (not DONE, or no pose reported). NOT the
        acceptance measurement (external, CLAUDE.md §6). Base-only task (ADR-015): distance
        between the measured stop pose and the base goal (odometry).
    orientation_error_deg
        Logged self-estimate of the tool-axis angle error [deg] (DONE only); NaN = no estimate.
        Base-only task: heading error of the measured stop pose (odometry).
    vr2_note
        One log line for the VR-2 orientation check (DONE only, empty otherwise): target heading
        and tilt of the tool axis in the task frame, achieved heading relative to the arm base
        and tilt from forward kinematics. The tester adds the base heading change measured with a
        phone app to the achieved heading (procedure decided 18 Nov, CLAUDE.md §6).

    """

    state: State
    step: str
    message: str
    reset_required: bool
    remaining_distance_m: float = 0.0
    finished: bool = False
    success: bool = False
    position_error_m: float = math.nan
    orientation_error_deg: float = math.nan
    vr2_note: str = ''


class TaskRunner:
    """Non-blocking orchestration of one task at a time."""

    def __init__(self, arm: ArmClient, base: BaseClient, splitter: SplitterConfig,
                 supervisor: SafetySupervisor, config: RunnerConfig,
                 clock: Callable[[], float], *,
                 operator_heartbeat_age: Callable[[], float]) -> None:
        """
        Store the injected collaborators.

        Parameters
        ----------
        arm
            ArmClient implementation (ROS or stub).
        base
            BaseClient implementation (ROS or stub).
        splitter
            Geometry parameters.
        supervisor
            Safety rules.
        config
            Timing settings.
        clock
            Monotonic time source [s] (FakeClock in tests).
        operator_heartbeat_age
            Returns the age [s] of the latest operator heartbeat (inf if none, ADR-008); required
            so that the SR-5 operator-link check can never be left out by accident.

        """
        self.arm = arm
        self.base = base
        self.splitter = splitter
        self.supervisor = supervisor
        self.config = config
        self.clock = clock
        self.operator_heartbeat_age = operator_heartbeat_age
        self.machine = TaskStateMachine()
        self._step = 'idle'
        self._message = ''
        self._clear_task()

    def submit(self, target: TaskTarget | BaseOnlyTarget) -> Result:
        """
        Accept a new task if allowed; the base pose at this moment fixes the task frame.

        Parameters
        ----------
        target
            End-effector target in the task frame (full task), or a BaseOnlyTarget (base-only
            task, ADR-015).

        Returns
        -------
            Ok() -> state VALIDATE; Refused(reason) if a task is active, reset is required
            (SR-4), the status is stale (SR-5) or the base pose frame is unknown (no
            BaseStatus with a frame_id yet, ADR-007).

        """
        inputs = self._inputs()
        accepted = self.supervisor.may_accept_task(self.machine.reset_required, inputs)
        if not accepted.ok:
            return accepted
        if self.machine.state is not State.IDLE:
            return Refused(f'a task is already active (state {self.machine.state.value})')
        snap = self.base.snapshot()
        if not snap.frame_id:
            return Refused('base pose frame unknown: no BaseStatus with a frame_id yet (ADR-007)')
        try:
            frame = task_frame.fix_task_frame(snap.pose_odom)
        except ValueError as error:
            return Refused(f'task frame not fixable: {error}')
        self._clear_task()
        self._target = target
        self._frame = frame
        self._odom_frame_id = snap.frame_id
        self._start_task = task_frame.odom_to_task(snap.pose_odom, frame)
        self.machine.handle(Event.TASK_ACCEPTED)
        self._step = 'validating target'
        self._message = ''
        return Ok()

    def tick(self) -> TaskSnapshot:
        """
        Advance the task by one cycle and return the snapshot to publish.

        Returns
        -------
            The TaskSnapshot after this tick.

        """
        state = self.machine.state
        if state in MOVING_STATES:
            decision = self.supervisor.evaluate(state, self._inputs())
            if decision.stop:
                self._enter_stop(Event.SAFETY_STOP, decision.reason)
                return self.snapshot()
        if state is State.VALIDATE:
            self._tick_validate()
        elif state is State.ARM_TRANSPORT:
            self._tick_arm_transport()
        elif state is State.BASE_MOVE:
            self._tick_base_move()
        elif state is State.ARM_REACH:
            self._tick_arm_reach()
        elif state in (State.DONE, State.FAILED):
            self.machine.handle(Event.ACKNOWLEDGED)
            self._step = 'idle'
        return self.snapshot()

    def cancel(self, reason: str = 'operator cancel') -> None:
        """
        Cancel the task: cancel both active handles NOW and enter STOP (FR-8).

        Parameters
        ----------
        reason
            Why the task is cancelled; published in TaskStatus.message.

        """
        if self.machine.is_moving:
            self._enter_stop(Event.CANCEL, reason)
        elif self.machine.state is State.VALIDATE:
            self._finish(Event.CANCEL, reason)
        else:
            self._cancel_active()

    def reset(self) -> Result:
        """
        Run the operator reset: first reset_task(), then clear_base_watchdog() (SR-4).

        Returns
        -------
        Result
            Ok() after both, or the first Refused(reason).

        """
        result = self.reset_task()
        return self.clear_base_watchdog() if result.ok else result

    def reset_task(self) -> Result:
        """
        Task part of the operator reset: leave STOP; in IDLE accept only a tripped base watchdog.

        A latched base watchdog (base_interface start, e-stop) makes every task refused, so the
        reset is also allowed in IDLE / DONE / FAILED when it is tripped; the base itself is
        asked in clear_base_watchdog(). Never in VALIDATE or a moving state.

        Returns
        -------
        Result
            Ok() (STOP left, or nothing to do for the task), or Refused(reason): a moving state,
            a robot still moving after STOP, or nothing to reset at all.

        """
        state = self.machine.state
        if state is not State.STOP and (state in MOVING_STATES or state is State.VALIDATE):
            return Refused(f'reset only in STOP (state {state.value})')
        if state is State.STOP:
            if self.arm.snapshot().moving or self.base.snapshot().moving:
                return Refused('reset refused: a robot still reports moving (SR-4)')
            self.machine.handle(Event.RESET)
            self._clear_task()
            self._step = 'idle'
            self._message = 'reset by operator'
            return Ok()
        if not self.base.snapshot().watchdog_tripped:
            return Refused(f'nothing to reset: state {state.value}, base watchdog not tripped '
                           '(reset only in STOP or with a tripped base watchdog)')
        return Ok()

    def clear_base_watchdog(self) -> Result:
        """
        Ask the base to clear its latched watchdog (SR-5); nothing to do if it is not tripped.

        May block on the base (BaseClient.reset_watchdog); task_server calls it without its
        node lock so ticks and heartbeats keep running.

        Returns
        -------
        Result
            Ok(), or Refused('base watchdog still tripped: <reason of the base>').

        """
        if not self.base.snapshot().watchdog_tripped:
            return Ok()
        cleared = self.base.reset_watchdog()
        if not cleared.ok:
            return Refused(f'base watchdog still tripped: {cleared.reason}')
        self._message = 'reset by operator (base watchdog cleared)'
        return Ok()

    def snapshot(self) -> TaskSnapshot:
        """
        Return the current TaskSnapshot without advancing.

        Returns
        -------
        TaskSnapshot
            The current TaskSnapshot.

        """
        return TaskSnapshot(
            state=self.machine.state,
            step=self._step,
            message=self._message,
            reset_required=self.machine.reset_required,
            remaining_distance_m=(self._remaining_m if self.machine.state is State.BASE_MOVE
                                  else 0.0),
            finished=self._finished,
            success=self._success,
            position_error_m=self._position_error_m,
            orientation_error_deg=self._orientation_error_deg,
            vr2_note=self._vr2_note)

    # ------------------------------------------------------------------ step handlers

    def _tick_validate(self) -> None:
        """Compute the base goal; start the transport move or fail with the reason (FR-3)."""
        if isinstance(self._target, BaseOnlyTarget):
            goal = self._target.pose  # base-only: the goal is given, no splitting (ADR-015)
            if not all(math.isfinite(v) for v in (goal.x, goal.y, goal.yaw)):
                self._finish(Event.VALIDATION_FAILED,
                             'base_only goal is not finite (ADR-015)')
                return
            self._base_goal_task = goal
        else:
            goal = target_splitter.compute_base_goal(self._target, self._start_task,
                                                     self.splitter)
            if not goal.ok:
                self._finish(Event.VALIDATION_FAILED, goal.reason)
                return
            self._base_goal_task = goal.value
        self._start_step(self.arm.move_named('transport', self.config.arm_transport_duration_s))
        self.machine.handle(Event.VALIDATION_PASSED)
        self._step = 'arm: moving to transport posture'

    def _tick_arm_transport(self) -> None:
        """
        Wait for the transport move, then for the SR-6 interlock; only then start the base.

        ArmStatus arrives periodically, so right after MoveArm succeeded the latest status may
        not show the transport posture yet. The runner waits up to the supervisor's
        status_timeout_s for may_start_base_move; still refused after that -> FAILED with the
        SR-6 reason. The base never starts without the interlock.
        """
        if self._handle is not None:
            result = self._handle.poll()
            if result.status is StepStatus.FAILED:
                self._handle = None
                self._step_failed(f'arm transport failed: {result.reason}', result.reason)
                return
            if result.status is StepStatus.PENDING:
                if self._step_elapsed() >= self.config.arm_step_timeout_s:
                    self._arm_step_timeout('transport')
                return
            self._handle = None
            self._interlock_since_s = self.clock()
            self._step = 'arm: waiting for the transport posture to be confirmed (SR-6)'
        allowed = self.supervisor.may_start_base_move(self._inputs())
        if not allowed.ok:
            if self.clock() - self._interlock_since_s > self.supervisor.status_timeout_s:
                self._finish(Event.STEP_FAILED, allowed.reason)
            return
        self._goal_odom = task_frame.task_to_odom(self._base_goal_task, self._frame)
        self._start_step(self.base.move_to(self._goal_odom, self._odom_frame_id))
        self.machine.handle(Event.STEP_SUCCEEDED)
        self._step = ('base: driving to goal (base only, arm stays in transport)'
                      if isinstance(self._target, BaseOnlyTarget) else 'base: driving to goal')
        self._update_remaining()

    def _tick_base_move(self) -> None:
        """Wait for the base; recompute the arm goal from the MEASURED stop pose (FR-7)."""
        result = self._handle.poll()
        if result.status is StepStatus.SUCCEEDED:
            self._handle = None
            stop_task = task_frame.odom_to_task(result.payload, self._frame)
            self._stop_task = stop_task
            if isinstance(self._target, BaseOnlyTarget):
                self._estimate_base_error(stop_task)
                self._finish(Event.BASE_ONLY_SUCCEEDED, 'task done (base only)', success=True)
                return
            position, axis = target_splitter.target_in_arm_base_frame(
                self._target, stop_task, self.splitter)
            self._start_step(self.arm.compute_arm_goal(position, axis))
            self._reach_phase = 'ik'
            self.machine.handle(Event.STEP_SUCCEEDED)
            self._step = 'arm: computing goal from the measured stop pose'
        elif result.status is StepStatus.FAILED:
            self._handle = None
            self._step_failed(f'base move failed: {result.reason}', result.reason)
        elif self._step_elapsed() >= self.config.base_step_timeout_s:
            # ADR-007: read BaseStatus.moving BEFORE the cancel; still driving -> STOP (SR-5)
            still_driving = self.base.snapshot().moving
            elapsed = self._step_elapsed()
            if still_driving:
                self._enter_stop(Event.SAFETY_STOP,
                                 f'base step fallback timeout {elapsed:.1f} s while the base '
                                 'still drives (SR-5)')
            else:
                self._finish(Event.STEP_FAILED,
                             f'base step fallback timeout {elapsed:.1f} s: base_interface did '
                             'not answer')
        else:
            self._update_remaining()

    def _tick_arm_reach(self) -> None:
        """Wait for the IK, then for the reach move; DONE only after the controller confirms."""
        result = self._handle.poll()
        if result.status is StepStatus.FAILED:
            self._handle = None
            what = 'arm goal refused' if self._reach_phase == 'ik' else 'arm reach failed'
            self._step_failed(f'{what}: {result.reason}', result.reason)
        elif result.status is StepStatus.SUCCEEDED and self._reach_phase == 'ik':
            self._start_step(self.arm.move_joints(tuple(result.payload),
                                                  self.config.arm_reach_duration_s))
            self._reach_phase = 'reach'
            self._step = 'arm: reaching the target'
        elif result.status is StepStatus.SUCCEEDED:
            self._handle = None
            self._estimate_error(result.payload)
            self._finish(Event.STEP_SUCCEEDED, 'task done', success=True)
        elif self._step_elapsed() >= self.config.arm_step_timeout_s:
            self._arm_step_timeout(self._reach_phase)

    def _estimate_error(self, achieved: EndEffectorPose | None) -> None:
        """
        Store the logged end-effector error estimate (position [m], tool axis [deg]).

        Parameters
        ----------
        achieved
            Payload of the reach move: achieved pose in the arm base frame, or None (no
            estimate; the values stay NaN).

        """
        if not isinstance(achieved, EndEffectorPose) or self._stop_task is None:
            return
        target_heading, target_tilt = target_splitter.tool_axis_angles_deg(self._target.tool_axis)
        arm_heading, arm_tilt = target_splitter.tool_axis_angles_deg(achieved.tool_axis)
        self._vr2_note = (
            f'VR-2 tool axis: target heading {target_heading:.1f} deg, tilt {target_tilt:.1f} deg '
            f'(task frame); achieved heading {arm_heading:.1f} deg relative to the arm base, tilt '
            f'{arm_tilt:.1f} deg (FK); add the measured base heading change to the achieved '
            'heading')
        position, axis = target_splitter.arm_base_to_task(
            achieved.position_m, achieved.tool_axis, self._stop_task, self.splitter)
        self._position_error_m, self._orientation_error_deg = (
            target_splitter.end_effector_error(position, axis, self._target))

    def _estimate_base_error(self, stop_task: task_frame.Pose2D) -> None:
        """
        Store the logged error of a base-only task: measured stop pose vs base goal (ADR-015).

        Odometry only (the same source the base controller closes the loop on), so it shows how
        well the controller stopped, never the real position error (drift, CLAUDE.md §6).

        Parameters
        ----------
        stop_task
            Measured stop pose of base_link in the task frame.

        """
        goal = self._base_goal_task
        self._position_error_m = math.hypot(stop_task.x - goal.x, stop_task.y - goal.y)
        self._orientation_error_deg = abs(math.degrees(
            math.remainder(stop_task.yaw - goal.yaw, 2.0 * math.pi)))
        self._vr2_note = (
            f'base only: stop ({stop_task.x:.3f}, {stop_task.y:.3f}) m, '
            f'{math.degrees(stop_task.yaw):.1f} deg in the task frame (odometry); goal '
            f'({goal.x:.3f}, {goal.y:.3f}) m, {math.degrees(goal.yaw):.1f} deg')

    def _arm_step_timeout(self, step: str) -> None:
        """
        Handle an arm step that did not finish within task.arm_step_timeout_s.

        Same rule as the base fallback timeout (ADR-007): read ArmStatus.moving BEFORE the
        cancel. Still moving -> STOP with manual reset (SR-4, SR-5); standing still -> FAILED.

        Parameters
        ----------
        step
            'transport', 'ik' or 'reach' (for the reason text).

        """
        still_moving = self.arm.snapshot().moving
        elapsed = self._step_elapsed()
        if still_moving:
            self._enter_stop(Event.SAFETY_STOP,
                             f'arm {step} step timeout {elapsed:.1f} s while the arm still '
                             'moves (SR-5)')
        else:
            self._finish(Event.STEP_FAILED,
                         f'arm {step} step timeout {elapsed:.1f} s: arm_interface did not '
                         'answer')

    # ------------------------------------------------------------------ helpers

    def _inputs(self) -> SafetyInputs:
        """
        Build the supervisor inputs from the latest arm and base snapshots.

        Returns
        -------
        SafetyInputs
            Snapshot for the safety supervisor.

        """
        arm = self.arm.snapshot()
        base = self.base.snapshot()
        return SafetyInputs(arm_in_transport=arm.in_transport_posture,
                            arm_status_age_s=arm.age_s, base_status_age_s=base.age_s,
                            base_estop=base.estop, base_watchdog_tripped=base.watchdog_tripped,
                            operator_heartbeat_age_s=self.operator_heartbeat_age())

    def _start_step(self, handle: StepHandle) -> None:
        """
        Remember the started step and its start time.

        Parameters
        ----------
        handle
            The started step.

        """
        self._handle = handle
        self._step_started_s = self.clock()

    def _step_elapsed(self) -> float:
        """
        Return the time since the current step started.

        Returns
        -------
        float
            Elapsed time [s].

        """
        return self.clock() - self._step_started_s

    def _update_remaining(self) -> None:
        """Update the remaining base distance from the latest BaseStatus (odometry frame)."""
        pose = self.base.snapshot().pose_odom
        self._remaining_m = math.hypot(self._goal_odom.x - pose.x, self._goal_odom.y - pose.y)

    def _cancel_active(self) -> None:
        """Cancel the active step now (not on the next tick) and forget it (FR-8, SR-4)."""
        if self._handle is not None:
            self._handle.cancel()
            self._handle = None

    def _finish(self, event: Event, reason: str, success: bool = False) -> None:
        """
        Cancel the active step, apply a finishing event and record the result.

        Parameters
        ----------
        event
            STEP_SUCCEEDED (last step), BASE_ONLY_SUCCEEDED (base-only task), STEP_FAILED,
            VALIDATION_FAILED or CANCEL (in VALIDATE).
        reason
            Result text.
        success
            True only for the completed task.

        """
        self._cancel_active()
        transition = self.machine.handle(event, reason)
        self._message = reason
        self._finished = True
        self._success = success and transition.new is State.DONE
        self._step = 'done' if self._success else 'failed'

    def _step_failed(self, message: str, layer_reason: str) -> None:
        """
        End the task after a failed step: STOP on link loss (SR-5), otherwise FAILED.

        Parameters
        ----------
        message
            Text for TaskStatus.message, e.g. 'base move failed: <reason>'.
        layer_reason
            The reason reported by the layer, checked with is_link_loss_failure.

        """
        if is_link_loss_failure(layer_reason):
            self._enter_stop(Event.SAFETY_STOP, message)
        else:
            self._finish(Event.STEP_FAILED, message)

    def _enter_stop(self, event: Event, reason: str) -> None:
        """
        Cancel the active step now, discard pending goals and enter STOP (FR-8, SR-4).

        Parameters
        ----------
        event
            CANCEL or SAFETY_STOP.
        reason
            Why; published in TaskStatus.message.

        """
        self._cancel_active()
        self.machine.handle(event, reason)
        self._message = reason
        self._finished = True
        self._success = False
        self._step = 'stopped: manual reset required'
        self._target = None
        self._base_goal_task = None
        self._goal_odom = None

    def _clear_task(self) -> None:
        """Forget every per-task value (pending goals are discarded, SR-4)."""
        self._target = None
        self._frame = None
        self._odom_frame_id = ''
        self._start_task = None
        self._base_goal_task = None
        self._goal_odom = None
        self._handle = None
        self._step_started_s = 0.0
        self._interlock_since_s = 0.0
        self._reach_phase = ''
        self._remaining_m = 0.0
        self._finished = False
        self._success = False
        self._stop_task = None
        self._position_error_m = math.nan
        self._orientation_error_deg = math.nan
        self._vr2_note = ''
