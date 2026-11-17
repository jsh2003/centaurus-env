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
    (task.arm_step_timeout_s, task.base_step_timeout_s) in case a layer never answers.

Deliberately NOT done here: no ROS, no publishing (the node publishes TaskSnapshot as TaskStatus).
"""

from collections.abc import Callable
from dataclasses import dataclass

from centaurus_coordinator.core.clients import ArmClient, BaseClient
from centaurus_coordinator.core.result import Result
from centaurus_coordinator.core.safety_supervisor import SafetySupervisor
from centaurus_coordinator.core.state_machine import State, TaskStateMachine
from centaurus_coordinator.core.target_splitter import SplitterConfig, TaskTarget


@dataclass(frozen=True)
class RunnerConfig:
    """
    Timing settings (common.yaml task.* and splitter.front_tip_offset_m).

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
    front_tip_offset_m
        Base reference point -> front tip [m] (TODO VERIFY from the URDF).

    """

    arm_transport_duration_s: float
    arm_reach_duration_s: float
    arm_step_timeout_s: float
    base_step_timeout_s: float
    front_tip_offset_m: float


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
        Logged self-estimate of the end-effector error [m] (DONE only).
    orientation_error_deg
        Logged self-estimate of the tool-axis error [deg] (DONE only).

    """

    state: State
    step: str
    message: str
    reset_required: bool
    remaining_distance_m: float = 0.0
    finished: bool = False
    success: bool = False
    position_error_m: float = 0.0
    orientation_error_deg: float = 0.0


class TaskRunner:
    """Non-blocking orchestration of one task at a time."""

    def __init__(self, arm: ArmClient, base: BaseClient, splitter: SplitterConfig,
                 supervisor: SafetySupervisor, config: RunnerConfig,
                 clock: Callable[[], float]) -> None:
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

        """
        self.arm = arm
        self.base = base
        self.splitter = splitter
        self.supervisor = supervisor
        self.config = config
        self.clock = clock
        self.machine = TaskStateMachine()

    def submit(self, target: TaskTarget) -> Result:
        """
        Accept a new task if allowed; the base pose at this moment fixes the task frame.

        Parameters
        ----------
        target
            End-effector target in the task frame.

        Returns
        -------
            Ok() -> state VALIDATE; Refused(reason) if a task is active, reset is required
            (SR-4), the status is stale (SR-5) or the base pose frame is unknown (no
            BaseStatus with a frame_id yet, ADR-007).

        """
        # TODO(SD5.5): 1. supervisor.may_accept_task(machine.reset_required, inputs) and state IDLE
        # TODO(SD5.5): 2. snap = base.snapshot(); Refused('base pose frame unknown ...') if
        #              snap.frame_id is empty
        # TODO(SD5.5): 3. task frame = task_frame.fix_task_frame(snap.pose_odom,
        #              config.front_tip_offset_m); remember snap.frame_id (odometry frame) and
        #              the start pose in the task frame (odom_to_task) for this task
        # TODO(SD5.5): 4. store target; machine.handle(Event.TASK_ACCEPTED)
        raise NotImplementedError('SD5.5: TaskRunner.submit')

    def tick(self) -> TaskSnapshot:
        """
        Advance the task by one cycle and return the snapshot to publish.

        Returns
        -------
            The TaskSnapshot after this tick.

        """
        # TODO(SD5.5): 1. decision = supervisor.evaluate(state, inputs); stop -> _enter_stop
        # TODO(SD5.5): 2. VALIDATE: splitter.compute_base_goal; Refused -> VALIDATION_FAILED;
        #              else start arm.move_named('transport', ...) and VALIDATION_PASSED
        # TODO(SD5.5): 3. ARM_TRANSPORT: poll; SUCCEEDED -> may_start_base_move (Refused ->
        #              STEP_FAILED) -> base.move_to(task_to_odom(goal, frame), odometry frame
        #              id from submit); FAILED / arm_step_timeout_s -> STEP_FAILED
        # TODO(SD5.5): 4. BASE_MOVE: poll; SUCCEEDED -> payload = measured stop pose (odometry
        #              frame) -> odom_to_task -> target_in_arm_base_frame ->
        #              arm.compute_arm_goal; FAILED -> STEP_FAILED with the reason of
        #              base_interface (e.g. its time limit); still PENDING after
        #              base_step_timeout_s (fallback) -> read base.snapshot().moving BEFORE
        #              cancel, then cancel; moving -> _enter_stop (SAFETY_STOP, SR-5),
        #              standing still -> STEP_FAILED (ADR-007)
        # TODO(SD5.5): 5. ARM_REACH: IK result -> arm.move_joints(...); joints SUCCEEDED -> DONE
        #              with the error estimate; IK refused -> STEP_FAILED with the reason
        # TODO(SD5.5): 6. DONE / FAILED: mark finished, then ACKNOWLEDGED -> IDLE on the next tick
        raise NotImplementedError('SD5.5: TaskRunner.tick')

    def cancel(self, reason: str = 'operator cancel') -> None:
        """
        Cancel the task: cancel both active handles NOW and enter STOP (FR-8).

        Parameters
        ----------
        reason
            Why the task is cancelled; published in TaskStatus.message.

        """
        # TODO(SD5.5): 1. call cancel() on every active handle in this call (not on the next tick)
        # TODO(SD5.5): 2. machine.handle(Event.CANCEL, reason); drop pending goals (SR-4)
        raise NotImplementedError('SD5.5: TaskRunner.cancel')

    def reset(self) -> Result:
        """
        Operator reset after STOP (SR-4); Refused outside STOP or while a robot still moves.

        Returns
        -------
        Result
            Ok() after the reset, or Refused(reason).

        """
        # TODO(SD5.5): 1. Refused unless state is STOP
        # TODO(SD5.5): 2. Refused while arm or base snapshot reports moving
        # TODO(SD5.5): 3. machine.handle(Event.RESET); clear target and handles; Ok()
        raise NotImplementedError('SD5.5: TaskRunner.reset')

    def snapshot(self) -> TaskSnapshot:
        """
        Return the current TaskSnapshot without advancing.

        Returns
        -------
        TaskSnapshot
            The current TaskSnapshot.

        """
        # TODO(SD5.5): 1. build TaskSnapshot from machine.state, step text, last message
        raise NotImplementedError('SD5.5: TaskRunner.snapshot')
