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
MoveIt IK backend: IkBackend via the move_group GetPositionIK service (SD5.2, FR-3, FR-6).

Owner role: arm motion layer (Lartey).

What it does:
    Implements centaurus_arm.core.ik_backend.IkBackend by calling MoveIt's IK service with
    collision checking enabled (avoid_collisions = true), so solutions that hit the platform or the
    mounting plate are refused (FR-6, SR-6). Selected with arm.ik_backend = moveit. MoveIt gate
    passed in the sim on 17 Nov (docs/2026-11-17_moveit_gate.md): move_group from
    clearpath_manipulators/moveit.launch.py, KDL solver.
    The task fixes only the tool axis, so the backend tries arm.ik_roll_samples roll angles about
    it (core.tool_axis) and returns the first collision-free solution.

Called by: arm_interface_node (constructor injection).
Calls: service <arm.ik_service> (moveit_msgs/srv/GetPositionIK), centaurus_arm.core.tool_axis.
    Service name, planning group, tip link and base frame come from the target YAML (sim
    verified 17 Nov: /r100_0000/compute_ik, arm_0, arm_0_end_effector_link, arm_0_base_link;
    real: TODO VERIFY).

Frames and units: request in arm.base_frame [m]; joint angles [rad].

Deliberately NOT done here: no planning or execution (only IK), no fallback logic (the node chooses
    the backend once at start-up). avoid_collisions checks the GOAL state only, not the path to it
    (path check: open item of the gate document).
"""

import math
import threading

from centaurus_arm.core.ik_backend import HALF_TURN, IkBackend, IkRequest, OUTSIDE_LIMITS
from centaurus_arm.core.result import Ok, Refused, Result
from centaurus_arm.core.tool_axis import quaternion_for_tool_axis, roll_candidates
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node

_ROUND_TRIP_MARGIN_S = 1.0  # service wait = solver timeout + this margin [s]
ERROR_CODE_NAMES = {value: name for name, value in vars(MoveItErrorCodes).items()
                    if name.isupper() and isinstance(value, int)}


def error_code_name(code: int) -> str:
    """
    Return the MoveItErrorCodes constant name for a code value.

    Parameters
    ----------
    code
        MoveItErrorCodes.val, e.g. -31.

    Returns
    -------
    str
        Constant name, e.g. 'NO_IK_SOLUTION', or 'error code <n>' if unknown.

    """
    return ERROR_CODE_NAMES.get(code, f'error code {code}')


class MoveItIkBackend(IkBackend):
    """Collision-aware IK through move_group."""

    def __init__(self, node: Node, service_name: str, group_name: str, tip_link: str,
                 base_frame: str, joint_names: tuple[str, ...], roll_samples: int = 8,
                 timeout_s: float = 1.0, fk_service_name: str = '',
                 fallback_roll_samples: int = 0) -> None:
        """
        Create the service client.

        Parameters
        ----------
        node
            Node that owns the client (arm_interface).
        service_name
            GetPositionIK service (arm.ik_service).
        group_name
            MoveIt planning group (arm.moveit_group).
        tip_link
            Link whose pose is solved; its +z axis is the tool axis (arm.tip_link).
        base_frame
            Frame of the request (arm.base_frame).
        joint_names
            The 7 arm joint names in order joint_1 .. joint_7 (prefix applied); used for the
            seed and to pick the arm joints out of the solution (it also lists wheel joints).
        roll_samples
            Roll angles tried about the tool axis (arm.ik_roll_samples, >= 1).
        timeout_s
            Solver timeout and service wait per roll angle [s] (arm.ik_timeout_s, > 0).
        fk_service_name
            GetPositionFK service (arm.fk_service); '' = no end-effector pose (end_effector_pose
            is then refused; the MoveArm result leaves it empty).
        fallback_roll_samples
            arm.ik_fallback_roll_samples: a finer roll grid tried only after every one of the
            roll_samples angles failed (0 = none). With 8 coarse angles a reachable target was
            missed in the sim gate of 19 Nov; 36 (10 degree steps) found it.

        Raises
        ------
        ValueError
            On an empty name, not exactly 7 joint names, roll_samples < 1 or timeout_s <= 0.

        """
        for label, value in (('service_name', service_name), ('group_name', group_name),
                             ('tip_link', tip_link), ('base_frame', base_frame)):
            if not value:
                raise ValueError(f'MoveItIkBackend: {label} is empty (TODO VERIFY)')
        if len(joint_names) != 7:
            raise ValueError(f'MoveItIkBackend: need 7 joint names, got {len(joint_names)}')
        if timeout_s <= 0.0:
            raise ValueError(f'MoveItIkBackend: timeout_s must be > 0, got {timeout_s}')
        self._node = node
        self._service_name = service_name
        self._group_name = group_name
        self._tip_link = tip_link
        self._base_frame = base_frame
        self._joint_names = tuple(joint_names)
        self._rolls = roll_candidates(roll_samples)
        self._fallback_rolls = tuple(
            roll for roll in (roll_candidates(fallback_roll_samples) if fallback_roll_samples > 0
                              else ())
            if all(abs(math.remainder(roll - coarse, 2.0 * math.pi)) > 1e-9
                   for coarse in self._rolls))
        self._timeout_s = timeout_s
        # own group: solve() blocks in another callback while the response is processed here
        self._client = node.create_client(GetPositionIK, service_name,
                                          callback_group=MutuallyExclusiveCallbackGroup())
        self._fk_service_name = fk_service_name
        self._fk_client = (node.create_client(GetPositionFK, fk_service_name,
                                              callback_group=MutuallyExclusiveCallbackGroup())
                           if fk_service_name else None)

    @property
    def name(self) -> str:
        """
        Return 'moveit'.

        Returns
        -------
        str
            Short backend name used in logs.

        """
        return 'moveit'

    def solve(self, request: IkRequest) -> Result:
        """
        Try each roll angle about the tool axis and return the first collision-free solution.

        If every roll fails, the rolls are tried once more without collision checking only to
        name the cause in the reason (collision vs out of reach); such a solution is never
        returned.

        Must not be called from a callback of the client's own callback group; the owning node
        must be spun by an executor in another thread (arm_interface: MultiThreadedExecutor).

        Parameters
        ----------
        request
            Target in the arm base frame.

        Returns
        -------
            Ok(7 joint angles [rad]) or Refused with the MoveIt error code name in the reason.

        """
        if request.seed is not None and len(request.seed) != 7:
            return Refused(f'IK seed needs 7 joint angles, got {len(request.seed)}')
        try:
            orientations = [quaternion_for_tool_axis(request.tool_axis, roll)
                            for roll in self._rolls]
            fine = [quaternion_for_tool_axis(request.tool_axis, roll)
                    for roll in self._fallback_rolls]
        except ValueError as error:
            return Refused(f'invalid tool axis: {error}')
        if not self._client.wait_for_service(timeout_sec=self._timeout_s):
            return Refused(f'MoveIt IK service {self._service_name} not available')
        codes = []
        for quaternion in orientations + fine:  # the fine grid only after every coarse angle
            response = self._call(self._build(request, quaternion))
            if response is None:
                return Refused(f'IK service {self._service_name} gave no answer within '
                               f'{self._timeout_s + _ROUND_TRIP_MARGIN_S:.1f} s')
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                picked = self._pick_joints(response)
                if not picked.ok or self.joint_limits is None:
                    return picked
                problem = self.solution_problem(picked.value, request.seed)
                if problem is None:
                    return picked
                codes.append(problem)  # limits (18 Nov) or half turn (19 Nov): next roll angle
                continue
            codes.append(error_code_name(response.error_code.val))
        summary = ', '.join(sorted(set(codes)))
        skipped = [code for code in (OUTSIDE_LIMITS, HALF_TURN) if code in codes]
        cause = (f"{' / '.join(skipped)} for some rolls" if skipped
                 else self._diagnose(request, orientations))
        return Refused(f'IK failed for all {len(self._rolls) + len(self._fallback_rolls)} roll '
                       f'angles about the tool axis: {summary}; {cause}')

    def _diagnose(self, request: IkRequest,
                  orientations: list[tuple[float, float, float, float]]) -> str:
        """Tell 'collides' from 'out of reach' by solving again without collision checking."""
        for quaternion in orientations:
            response = self._call(self._build(request, quaternion, avoid_collisions=False))
            if response is None:
                break
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                return ('reachable without collision checking, so every solution collides with '
                        'the robot, the plate or the planning scene (FR-6)')
        return 'no solution without collision checking either: out of reach for this tool axis'

    def _build(self, request: IkRequest, quaternion: tuple[float, float, float, float],
               avoid_collisions: bool = True) -> GetPositionIK.Request:
        """Build one GetPositionIK request (avoid_collisions = True except for _diagnose)."""
        msg = GetPositionIK.Request()
        ik = msg.ik_request
        ik.group_name = self._group_name
        ik.ik_link_name = self._tip_link
        ik.avoid_collisions = avoid_collisions
        ik.timeout = Duration(seconds=self._timeout_s).to_msg()
        if request.seed is not None:
            ik.robot_state = RobotState()
            ik.robot_state.joint_state.name = list(self._joint_names)
            ik.robot_state.joint_state.position = [float(q) for q in request.seed]
        pose = PoseStamped()
        pose.header.frame_id = self._base_frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(c) for c in request.position_m)
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = quaternion
        ik.pose_stamped = pose
        return msg

    def end_effector_pose(self, joints) -> Result:
        """
        Return the pose of tip_link in base_frame for 7 joint angles via MoveIt's GetPositionFK.

        Parameters
        ----------
        joints
            7 measured joint angles [rad], joint order joint_1 .. joint_7.

        Returns
        -------
            Ok((position_m, quaternion_xyzw)) or Refused with the reason (not configured, service
            missing, timeout, MoveIt error code).

        """
        if self._fk_client is None:
            return Refused('FK service not configured (arm.fk_service is empty)')
        if len(joints) != 7:
            return Refused(f'FK needs 7 joint angles, got {len(joints)}')
        if not self._fk_client.wait_for_service(timeout_sec=self._timeout_s):
            return Refused(f'MoveIt FK service {self._fk_service_name} not available')
        msg = GetPositionFK.Request()
        msg.header.frame_id = self._base_frame
        msg.fk_link_names = [self._tip_link]
        msg.robot_state = RobotState()
        msg.robot_state.joint_state.name = list(self._joint_names)
        msg.robot_state.joint_state.position = [float(q) for q in joints]
        response = self._call(msg, self._fk_client)
        if response is None:
            return Refused(f'FK service {self._fk_service_name} gave no answer within '
                           f'{self._timeout_s + _ROUND_TRIP_MARGIN_S:.1f} s')
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            return Refused(f'FK failed: {error_code_name(response.error_code.val)}')
        if len(response.pose_stamped) != 1:
            return Refused(f'FK returned {len(response.pose_stamped)} poses, expected 1')
        pose = response.pose_stamped[0]
        if pose.header.frame_id and pose.header.frame_id != self._base_frame:
            return Refused(f"FK pose in frame '{pose.header.frame_id}', expected "
                           f"'{self._base_frame}'")
        p, q = pose.pose.position, pose.pose.orientation
        return Ok(((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    def _call(self, msg, client=None):
        """Call the service (IK by default) and wait for the response; None on timeout."""
        done = threading.Event()
        future = (client or self._client).call_async(msg)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self._timeout_s + _ROUND_TRIP_MARGIN_S):
            future.cancel()
            return None
        return future.result()

    def _pick_joints(self, response: GetPositionIK.Response) -> Result:
        """Return Ok(7 arm joint angles) from the solution, Refused if one is missing."""
        state = dict(zip(response.solution.joint_state.name,
                         response.solution.joint_state.position))
        missing = [n for n in self._joint_names if n not in state]
        if missing:
            return Refused(f'IK solution lacks joints {missing}')
        return Ok(tuple(float(state[n]) for n in self._joint_names))
