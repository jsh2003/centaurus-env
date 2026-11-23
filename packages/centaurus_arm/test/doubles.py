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
L1 test doubles for centaurus_arm (pure Python, no ROS) (SD5.2).

FakeIkBackend replaces a real IkBackend (MoveIt or numeric) and can simulate:
    * a scripted joint solution (Ok) for every request,
    * a scripted refusal with a reason (Refused),
    * a queue of different answers for consecutive calls.
It records every IkRequest it received, so tests can assert what the node asked for.

Called by: test/conftest.py fixtures, test_ik_backend.py, test_arm_interface_node.py.
Calls: centaurus_arm.core.ik_backend, centaurus_arm.core.result.

Deliberately NOT done here: no kinematics.

Owner role: arm motion layer (Lartey).
Units and frames: joint angles [rad]; IK requests in the arm base frame [m].
"""

from collections import deque

from centaurus_arm.core.ik_backend import IkBackend, IkRequest
from centaurus_arm.core.result import Ok, Refused, Result


DEFAULT_SOLUTION = (0.0, 0.26, 3.14, -2.27, 0.0, 0.96, 1.57)  # arbitrary 7 joint angles [rad]
DEFAULT_FK_POSE = ((0.5, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0))  # test pose, tool axis -z
# test values only [rad]; J4 inside +-145 deg and J3 < pi - half_turn_margin from 0 (19 Nov)
TEST_TRANSPORT = [0.0, -0.35, 3.0, -2.51, 0.0, -0.87, 1.57]
TEST_HOME = [0.0, 0.26, 3.0, -2.27, 0.0, 0.96, 1.57]  # test values only [rad]


class FakeIkBackend(IkBackend):
    """IkBackend with scripted answers that records all requests."""

    def __init__(self, solution: tuple[float, ...] | None = DEFAULT_SOLUTION,
                 reason: str = 'scripted IK refusal') -> None:
        """
        Create the fake.

        Parameters
        ----------
        solution
            Joint angles [rad] returned as Ok; None -> always Refused(reason).
        reason
            Reason used for refusals.

        """
        self.solution = solution
        self.reason = reason
        self.requests: list[IkRequest] = []
        self.fk_pose = DEFAULT_FK_POSE
        self.fk_requests: list[tuple[float, ...]] = []
        self._queue: deque[Result] = deque()

    @property
    def name(self) -> str:
        """
        Return 'fake'.

        Returns
        -------
        str
            Short backend name used in logs.

        """
        return 'fake'

    def queue(self, *answers: Result) -> None:
        """
        Queue answers returned (in order) before the default behaviour applies again.

        Parameters
        ----------
        *answers
            Results (Ok / Refused) returned in order by the next solve() calls.

        """
        self._queue.extend(answers)

    def solve(self, request: IkRequest) -> Result:
        """
        Record the request and return the next queued or the default answer.

        Parameters
        ----------
        request
            IK query in the arm base frame.

        Returns
        -------
        Result
            The next queued answer, or Ok(solution) / Refused(reason).

        """
        self.requests.append(request)
        if self._queue:
            return self._queue.popleft()
        if self.solution is None:
            return Refused(self.reason)
        return Ok(tuple(self.solution))

    def end_effector_pose(self, joints) -> Result:
        """
        Record the joints and return the scripted pose (fk_pose) or Refused.

        Parameters
        ----------
        joints
            7 joint angles [rad].

        Returns
        -------
        Result
            Ok(fk_pose) with fk_pose = ((x, y, z), (qx, qy, qz, qw)), or Refused if fk_pose is
            None.

        """
        self.fk_requests.append(tuple(joints))
        if self.fk_pose is None:
            return Refused('scripted FK refusal')
        return Ok(self.fk_pose)
