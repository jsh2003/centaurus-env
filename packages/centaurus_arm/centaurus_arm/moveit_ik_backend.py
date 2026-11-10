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
    mounting plate are refused (FR-6, SR-6). Selected with arm.ik_backend = moveit. Gate:
    move_group must run by 13 Nov, otherwise the numeric fallback is used.

Called by: arm_interface_node (constructor injection).
Calls: service <arm.ik_service> (moveit_msgs/srv/GetPositionIK). Its name, the planning group, the
    tip link and the base frame come from the target YAML and are still TODO VERIFY (move_group
    does not run yet).

Frames and units: request in arm.base_frame [m]; joint angles [rad].

Deliberately NOT done here: no planning or execution (only IK), no fallback logic (the node chooses
    the backend once at start-up).
"""

from centaurus_arm.core.ik_backend import IkBackend, IkRequest
from centaurus_arm.core.result import Result
from rclpy.node import Node


class MoveItIkBackend(IkBackend):
    """Collision-aware IK through move_group."""

    def __init__(self, node: Node, service_name: str, group_name: str, tip_link: str,
                 base_frame: str, timeout_s: float = 1.0) -> None:
        """
        Create the service client.

        Parameters
        ----------
        node
            Node that owns the client (arm_interface).
        service_name
            GetPositionIK service (arm.ik_service, TODO VERIFY).
        group_name
            MoveIt planning group (arm.moveit_group, TODO VERIFY).
        tip_link
            Link whose pose is solved (arm.tip_link, TODO VERIFY).
        base_frame
            Frame of the request (arm.base_frame, TODO VERIFY).
        timeout_s
            Service call timeout [s].

        """
        # TODO(SD5.2): 1. store the arguments
        # TODO(SD5.2): 2. create the client node.create_client(GetPositionIK, service_name) in its
        #              own MutuallyExclusiveCallbackGroup so solve() may wait for the response
        raise NotImplementedError('SD5.2: MoveItIkBackend.__init__')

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
        Call GetPositionIK and map the answer to Ok / Refused.

        Parameters
        ----------
        request
            Target in the arm base frame.

        Returns
        -------
            Ok(7 joint angles [rad]) or Refused with the MoveIt error code name in the reason.

        """
        # TODO(SD5.2): 1. Refused('MoveIt IK service not available') if not wait_for_service
        # TODO(SD5.2): 2. build GetPositionIK.Request: group_name, ik_link_name = tip_link,
        #              pose_stamped in base_frame, orientation = any quaternion whose z axis is
        #              request.tool_axis (rotation about it free), avoid_collisions = True (FR-6),
        #              robot_state seeded with request.seed, timeout
        # TODO(SD5.2): 3. call_async, wait up to timeout_s, Refused('IK timeout') on timeout
        # TODO(SD5.2): 4. error_code.val != SUCCESS -> Refused('IK failed: <code name>')
        # TODO(SD5.2): 5. pick the 7 arm joints from solution.joint_state by name, return Ok
        raise NotImplementedError('SD5.2: MoveItIkBackend.solve')
