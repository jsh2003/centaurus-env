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
Seam 2 — MotionBackend: how the base is moved to a goal (SD5.3, FR-4, SR-3, FR-8).

Owner role: base motion layer (SD5.3).

What it does:
    Abstract interface for driving the base to a Pose2D goal, so the own cmd_vel controller
    (CmdVelBackend, first implementation) can later be replaced by a Nav2 action client
    (Nav2Backend, recommendation for the next team — Nav2 is OUT OF SCOPE now, §6.3).
    CmdVelBackend gets the publish function injected, so it is pure Python and unit-testable; the
    node passes a function that publishes geometry_msgs/TwistStamped on base.cmd_vel_topic.

Called by: base_interface_node (control timer at base.control_rate_hz).
Calls: centaurus_base.core.controller, goal_check, limits.

Units: m, rad, m/s, rad/s; commands in the body frame.

Deliberately NOT done here: no watchdog (node + core.watchdog decide to call stop()), no
    publishing on platform/cmd_vel (that bypasses twist_mux and the stop chain — forbidden).
"""

from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum

from centaurus_base.core.controller import (compute_command, ControllerGains, Twist2D,
                                            VelocityLimits, ZERO_TWIST)
from centaurus_base.core.geometry import Pose2D
from centaurus_base.core.goal_check import GoalTolerance, is_goal_reached
from centaurus_base.core.limits import check_command
from centaurus_base.pose_source import TimedPose


class BackendStatus(Enum):
    """State of a backend after an update."""

    IDLE = 'IDLE'          # no goal
    RUNNING = 'RUNNING'    # moving towards the goal
    ARRIVED = 'ARRIVED'    # within tolerance and stopped (FR-4)
    FAILED = 'FAILED'      # refused command or other failure; base stopped


@dataclass(frozen=True)
class BackendUpdate:
    """
    Outcome of one update cycle.

    Attributes
    ----------
    status
        New backend status.
    command
        Command published in this cycle (ZERO when stopped).
    reason
        Failure reason; empty otherwise.

    """

    status: BackendStatus
    command: Twist2D
    reason: str = ''


class MotionBackend(ABC):
    """Interface of every base motion implementation (seam 2)."""

    @abstractmethod
    def start(self, goal: Pose2D) -> None:
        """
        Accept a new goal (same frame as the PoseSource poses).

        Parameters
        ----------
        goal
            Base goal in the same frame as the PoseSource poses [m, rad].

        """

    @abstractmethod
    def update(self, pose: TimedPose, now_s: float) -> BackendUpdate:
        """
        Advance one control cycle with the measured pose and return the outcome.

        Parameters
        ----------
        pose
            Latest measured pose sample from the PoseSource.
        now_s
            Current time [s] (monotonic).

        Returns
        -------
        BackendUpdate
            Outcome of this control cycle.

        """

    @abstractmethod
    def stop(self) -> None:
        """Stop immediately: publish zero velocity NOW and drop the goal (FR-8, SR-5)."""


class CmdVelBackend(MotionBackend):
    """Own P-controller on the twist_mux cmd_vel input (first implementation)."""

    def __init__(self, publish: Callable[[Twist2D], None], gains: ControllerGains,
                 limits: VelocityLimits, tolerance: GoalTolerance) -> None:
        """
        Store the injected publisher and the controller settings.

        Parameters
        ----------
        publish
            Function that sends one body-frame command (node: TwistStamped on
            base.cmd_vel_topic; tests: a RecordingPublisher).
        gains
            P-gains.
        limits
            Velocity limits (<= 0.1 m/s).
        tolerance
            Arrival tolerance (10 cm, 5 deg).

        """
        self._publish = publish
        self.gains = gains
        self.limits = limits
        self.tolerance = tolerance
        self.goal: Pose2D | None = None

    def start(self, goal: Pose2D) -> None:
        """
        Store the goal; the first command is sent on the next update.

        Parameters
        ----------
        goal
            Base goal in the same frame as the PoseSource poses [m, rad].

        """
        self.goal = goal

    def update(self, pose: TimedPose, now_s: float) -> BackendUpdate:
        """
        Compute, check and publish one command, or detect arrival.

        Parameters
        ----------
        pose
            Latest measured pose.
        now_s
            Current time [s] (for future settle logic).

        Returns
        -------
            ARRIVED (zero published) when goal_check.is_goal_reached; FAILED (zero published) if
            limits.check_command refuses the command; RUNNING otherwise; IDLE without a goal.

        """
        if self.goal is None:
            return BackendUpdate(BackendStatus.IDLE, ZERO_TWIST)
        if is_goal_reached(pose.pose, self.goal, self.tolerance):
            self.stop()
            return BackendUpdate(BackendStatus.ARRIVED, ZERO_TWIST)
        command = compute_command(pose.pose, self.goal, self.gains, self.limits)
        checked = check_command(command, self.limits)
        if not checked.ok:
            self.stop()
            return BackendUpdate(BackendStatus.FAILED, ZERO_TWIST, checked.reason)
        self._publish(command)
        return BackendUpdate(BackendStatus.RUNNING, command)

    def stop(self) -> None:
        """Publish ZERO_TWIST immediately and drop the goal."""
        self._publish(ZERO_TWIST)
        self.goal = None


class Nav2Backend(MotionBackend):
    """Placeholder for a Nav2 NavigateToPose client — OUT OF SCOPE (§6.3), for the next team."""

    def __init__(self, *args, **kwargs) -> None:
        """
        Refuse construction: Nav2 is excluded by the specification.

        Parameters
        ----------
        *args
            Ignored (construction is refused).
        **kwargs
            Ignored (construction is refused).

        """
        # TODO(next team): 1. NavigateToPose action client; start() sends the goal, update()
        #              maps feedback/result, stop() cancels the goal and publishes zero
        raise NotImplementedError('SD5.3: Nav2Backend is out of scope (Specification §6.3)')

    def start(self, goal: Pose2D) -> None:
        """
        Not available.

        Parameters
        ----------
        goal
            Base goal in the same frame as the PoseSource poses [m, rad].

        """
        # TODO(SD5.3): 1. send a NavigateToPose goal (next team, out of scope now)
        raise NotImplementedError('SD5.3: Nav2Backend.start')

    def update(self, pose: TimedPose, now_s: float) -> BackendUpdate:
        """
        Not available.

        Parameters
        ----------
        pose
            Latest measured pose sample from the PoseSource.
        now_s
            Current time [s] (monotonic).

        Returns
        -------
        BackendUpdate
            Outcome of this control cycle.

        """
        # TODO(SD5.3): 1. map NavigateToPose feedback / result to BackendUpdate
        raise NotImplementedError('SD5.3: Nav2Backend.update')

    def stop(self) -> None:
        """Not available."""
        # TODO(SD5.3): 1. cancel the NavigateToPose goal and publish zero velocity
        raise NotImplementedError('SD5.3: Nav2Backend.stop')
