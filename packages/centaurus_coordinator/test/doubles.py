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
L1 test doubles for centaurus_coordinator (pure Python, no ROS) (SD5.5).

FakeClock: controllable monotonic time (time limits, status ages).
StubStepHandle: a scripted step; resolves to SUCCEEDED / FAILED after a number of polls, or
    hangs forever (PENDING); records cancel() calls.
StubArmClient: replaces RosArmClient; scripted move and IK outcomes, scripted ArmStatus snapshot
    (in_transport_posture follows a successful 'transport' move), scripted achieved end-effector
    pose in successful move results (end_effector_pose, None = not reported); records every call.
StubBaseClient: replaces RosBaseClient; scripted outcome and stop offset (measured stop pose =
    goal + offset, to test FR-7), scripted BaseStatus snapshot; records every call.

Called by: test/conftest.py and all centaurus_coordinator L1 tests.
Calls: centaurus_coordinator.core.clients, centaurus_coordinator.core.task_frame.

Deliberately NOT done here: no robot behaviour beyond the scripts, no ROS.

Owner role: coordinator / sequencer (Hof).
Units and frames: m, rad; StubBaseClient poses and goals in its odometry frame (frame_id,
    default 'odom', ADR-007); joint angles [rad]; time [s] (FakeClock).
"""

from centaurus_coordinator.core.clients import (ArmClient, ArmSnapshot, BaseClient, BaseSnapshot,
                                                EndEffectorPose, StepHandle, StepResult,
                                                StepStatus)
from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.task_frame import Pose2D

HANG = -1  # polls_until_done value: the step never finishes


class FakeClock:
    """Controllable monotonic clock (seconds)."""

    def __init__(self, start_s: float = 1000.0) -> None:
        """
        Start at start_s [s].

        Parameters
        ----------
        start_s
            Initial fake time [s]; non-zero so never fed differs from fed at 0.

        """
        self.now_s = start_s

    def __call__(self) -> float:
        """Return the current fake time [s]."""
        return self.now_s

    def advance(self, dt_s: float) -> float:
        """
        Advance by dt_s [s] and return the new time.

        Parameters
        ----------
        dt_s
            Time step [s] to advance.

        Returns
        -------
        float
            The new fake time [s].

        """
        self.now_s += dt_s
        return self.now_s


class StubStepHandle(StepHandle):
    """Step that finishes after polls_until_done polls with a scripted result."""

    def __init__(self, result: StepResult, polls_until_done: int = 1, on_success=None) -> None:
        """
        Create the handle.

        Parameters
        ----------
        result
            Final result (SUCCEEDED or FAILED with reason / payload).
        polls_until_done
            Number of PENDING polls before the result; HANG = never.
        on_success
            Optional callback run once when a SUCCEEDED result is first returned.

        """
        self.result = result
        self.polls_until_done = polls_until_done
        self.on_success = on_success
        self.polls = 0
        self.cancelled = False

    def poll(self) -> StepResult:
        """
        Return PENDING until done (or forever when hanging / cancelled), then the result.

        Returns
        -------
        StepResult
            Current StepResult (PENDING, SUCCEEDED or FAILED).

        """
        self.polls += 1
        if self.cancelled:
            return StepResult(StepStatus.FAILED, 'cancelled')
        if self.polls_until_done == HANG or self.polls <= self.polls_until_done:
            return StepResult(StepStatus.PENDING)
        if self.result.status is StepStatus.SUCCEEDED and self.on_success:
            self.on_success()
            self.on_success = None
        return self.result

    def cancel(self) -> None:
        """Record the cancel request."""
        self.cancelled = True

    @property
    def done(self) -> bool:
        """
        Return True once cancelled or once the scripted result has been returned.

        Returns
        -------
        bool
            True once cancelled or once the scripted result was returned.

        """
        return self.cancelled or (self.polls_until_done != HANG
                                  and self.polls > self.polls_until_done)


class StubArmClient(ArmClient):
    """Scripted ArmClient that records every call."""

    def __init__(self, clock: FakeClock, ik_joints: tuple[float, ...] | None = (0.1,) * 7,
                 ik_reason: str = 'scripted IK refusal', move_fails: str = '',
                 polls_until_done: int = 1,
                 end_effector_pose: EndEffectorPose | None = None) -> None:
        """
        Create the stub.

        Parameters
        ----------
        clock
            Shared fake clock (snapshot ages are 0.0 unless status_age_s is changed).
        ik_joints
            IK solution; None -> IK refused with ik_reason.
        ik_reason
            Reason for IK refusals.
        move_fails
            Non-empty -> every move fails with this reason.
        polls_until_done
            Polls before a step finishes (HANG = never).
        end_effector_pose
            Payload of every successful move (arm base frame); None = no pose reported.

        """
        self.clock = clock
        self.end_effector_pose = end_effector_pose
        self.ik_joints = ik_joints
        self.ik_reason = ik_reason
        self.move_fails = move_fails
        self.polls_until_done = polls_until_done
        self.calls: list[tuple] = []
        self.handles: list[StubStepHandle] = []
        self.in_transport_posture = False
        self.status_age_s = 0.0
        # None = moving while a move handle is not done; True / False = scripted
        # ArmStatus.moving (e.g. a hanging MoveArm while the arm stands still).
        self.moving_override: bool | None = None

    def _handle(self, result: StepResult, on_success=None, is_move=True) -> StubStepHandle:
        handle = StubStepHandle(result, self.polls_until_done, on_success)
        handle.is_move = is_move
        self.handles.append(handle)
        return handle

    def _move_result(self) -> StepResult:
        if self.move_fails:
            return StepResult(StepStatus.FAILED, self.move_fails)
        return StepResult(StepStatus.SUCCEEDED, payload=self.end_effector_pose)

    def move_named(self, name: str, duration_s: float) -> StepHandle:
        """
        Record ('move_named', name, duration_s); success sets the transport flag.

        Parameters
        ----------
        name
            Named pose from named_poses.yaml, e.g. 'transport'.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step.

        """
        self.calls.append(('move_named', name, duration_s))
        self.in_transport_posture = False

        def done():
            """Set the transport flag once the move succeeded."""
            self.in_transport_posture = name == 'transport'
        return self._handle(self._move_result(), done)

    def move_joints(self, joints: tuple[float, ...], duration_s: float) -> StepHandle:
        """
        Record ('move_joints', joints, duration_s).

        Parameters
        ----------
        joints
            7 joint angles [rad], joint order joint_1 .. joint_7.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step.

        """
        self.calls.append(('move_joints', tuple(joints), duration_s))
        self.in_transport_posture = False
        return self._handle(self._move_result())

    def compute_arm_goal(self, position_m: tuple[float, float, float],
                         tool_axis: tuple[float, float, float]) -> StepHandle:
        """
        Record ('compute_arm_goal', position_m, tool_axis); payload = ik_joints.

        Parameters
        ----------
        position_m
            Target end-effector position (x, y, z) [m] in the arm base frame.
        tool_axis
            Desired tool axis, unit vector, arm base frame.

        Returns
        -------
        StepHandle
            Handle of the started IK request; payload = joint tuple on success.

        """
        self.calls.append(('compute_arm_goal', tuple(position_m), tuple(tool_axis)))
        if self.ik_joints is None:
            return self._handle(StepResult(StepStatus.FAILED, self.ik_reason), is_move=False)
        return self._handle(StepResult(StepStatus.SUCCEEDED, payload=tuple(self.ik_joints)),
                            is_move=False)

    def snapshot(self) -> ArmSnapshot:
        """
        Return the scripted ArmStatus snapshot.

        Returns
        -------
        ArmSnapshot
            Latest status snapshot including its age [s].

        """
        moving = any(h.is_move and not h.done for h in self.handles)
        if self.moving_override is not None:
            moving = self.moving_override
        return ArmSnapshot(self.in_transport_posture, moving, self.status_age_s)


class StubBaseClient(BaseClient):
    """Scripted BaseClient that records every call."""

    def __init__(self, clock: FakeClock, start_pose: Pose2D = Pose2D(0.0, 0.0, 0.0),
                 stop_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
                 move_fails: str = '', polls_until_done: int = 1,
                 frame_id: str = 'odom') -> None:
        """
        Create the stub.

        Parameters
        ----------
        clock
            Shared fake clock.
        start_pose
            Pose reported in the snapshot (odometry frame) before any move.
        stop_offset
            (dx, dy, dyaw) added to the goal to form the measured stop pose.
        move_fails
            Non-empty -> every move fails with this reason.
        polls_until_done
            Polls before the move finishes (HANG = never).
        frame_id
            Name of the odometry frame reported in the snapshot ('' = no status yet); goals
            in any other frame fail like in base_interface.

        """
        self.clock = clock
        self.pose = start_pose
        self.frame_id = frame_id
        self.stop_offset = stop_offset
        self.move_fails = move_fails
        self.polls_until_done = polls_until_done
        self.calls: list[tuple] = []
        self.handles: list[StubStepHandle] = []
        self.estop = False
        self.watchdog_tripped = False
        # '' = reset_watchdog() clears the latch; non-empty = it is refused with this reason
        self.watchdog_reset_refusal = ''
        self.watchdog_resets = 0  # number of reset_watchdog() calls
        self.status_age_s = 0.0
        # None = moving while a handle is not done; True / False = scripted BaseStatus.moving
        # (e.g. a hanging MoveBase while the base stands still).
        self.moving_override: bool | None = None

    def move_to(self, goal: Pose2D, frame_id: str) -> StepHandle:
        """
        Record ('move_to', goal, frame_id); payload = goal + stop_offset (odometry frame).

        Parameters
        ----------
        goal
            Base goal in the odometry frame [m, rad].
        frame_id
            Frame of the goal; a frame other than self.frame_id fails at once (ADR-007).

        Returns
        -------
        StepHandle
            Handle of the started MoveBase step; payload = measured stop Pose2D.

        """
        self.calls.append(('move_to', goal, frame_id))
        dx, dy, dyaw = self.stop_offset
        stop = Pose2D(goal.x + dx, goal.y + dy, goal.yaw + dyaw)
        if frame_id != self.frame_id:
            reason = f"goal frame '{frame_id}' is not the base pose frame '{self.frame_id}'"
            result = StepResult(StepStatus.FAILED, reason, self.pose)
            handle = StubStepHandle(result, 1)
            self.handles.append(handle)
            return handle
        if self.move_fails:
            result = StepResult(StepStatus.FAILED, self.move_fails, stop)
        else:
            result = StepResult(StepStatus.SUCCEEDED, payload=stop)
        handle = StubStepHandle(result, self.polls_until_done)
        self.handles.append(handle)
        return handle

    def snapshot(self) -> BaseSnapshot:
        """
        Return the scripted BaseStatus snapshot.

        Returns
        -------
        BaseSnapshot
            Latest status snapshot including its age [s].

        """
        moving = any(not h.done for h in self.handles)
        if self.moving_override is not None:
            moving = self.moving_override
        return BaseSnapshot(self.pose, self.frame_id, moving, self.estop,
                            self.watchdog_tripped, self.status_age_s)

    def reset_watchdog(self) -> Result:
        """
        Count the call; clear watchdog_tripped unless watchdog_reset_refusal is set.

        Returns
        -------
        Result
            Ok() after clearing, or Refused(watchdog_reset_refusal).

        """
        self.watchdog_resets += 1
        if self.watchdog_reset_refusal:
            return Refused(self.watchdog_reset_refusal)
        self.watchdog_tripped = False
        return Ok()
