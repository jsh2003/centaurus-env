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
L2 tests: MoveItIkBackend against a fake GetPositionIK server (SD5.2, FR-3, FR-6).

Runs in-process with centaurus_tests.doubles.harness.RosHarness. The fake answers like move_group
(KDL): NO_IK_SOLUTION until the n-th request, then a solution that also lists wheel joints, as the
shared joint-state topic of the Clearpath model does.

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.moveit_ik_backend, centaurus_tests.doubles.
Units and frames: positions [m] in the arm base frame, joint angles [rad], waits [s].
Deliberately NOT done here: no move_group (the real service is covered by the sim gate,
    docs/2026-11-17_moveit_gate.md).
"""

import math
import time

from centaurus_arm.core.ik_backend import IkRequest
from centaurus_arm.core.result import Ok, Refused
from centaurus_arm.core.tool_axis import angle_between_deg, z_axis
from centaurus_arm.moveit_ik_backend import MoveItIkBackend
from centaurus_tests.doubles.harness import unique_prefix
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import pytest
from rclpy.node import Node


JOINTS = tuple(f'arm_0_joint_{i}' for i in range(1, 8))
WHEELS = ('front_left_wheel_joint', 'rear_right_wheel_joint')
SOLUTION = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7)
TARGET = IkRequest(position_m=(0.4, 0.1, 0.3), tool_axis=(1.0, 0.0, -1.0))


class FakeIkServer(Node):
    """GetPositionIK server: NO_IK_SOLUTION until request number succeed_on, then SOLUTION."""

    def __init__(self, service: str, succeed_on: int | None, delay_s: float = 0.0,
                 joints: tuple[str, ...] = JOINTS, solves_unchecked: bool = False,
                 **kwargs) -> None:
        """
        Create the server.

        Parameters
        ----------
        service
            Service name.
        succeed_on
            1-based request number that succeeds; None = never.
        delay_s
            Answer delay [s] (simulates a hanging move_group).
        joints
            Arm joint names put into the solution (before the wheel joints).
        solves_unchecked
            Answer SUCCESS to requests with avoid_collisions = False (target reachable, but
            every solution collides).
        **kwargs
            Passed to Node (context).

        """
        super().__init__('fake_ik_server', **kwargs)
        self.requests: list[GetPositionIK.Request] = []
        self._succeed_on = succeed_on
        self._delay_s = delay_s
        self._joints = joints
        self._solves_unchecked = solves_unchecked
        self.create_service(GetPositionIK, service, self._on_request)

    def _on_request(self, request, response):
        """Record the request and answer per script."""
        self.requests.append(request)
        time.sleep(self._delay_s)
        unchecked = not request.ik_request.avoid_collisions and self._solves_unchecked
        if unchecked or (self._succeed_on is not None and len(self.requests) >= self._succeed_on):
            response.error_code.val = MoveItErrorCodes.SUCCESS
            response.solution.joint_state.name = list(WHEELS) + list(self._joints)
            response.solution.joint_state.position = [9.0, 9.0] + list(SOLUTION)
        else:
            response.error_code.val = MoveItErrorCodes.NO_IK_SOLUTION
        return response


def make(ros, succeed_on, roll_samples=8, timeout_s=0.5, delay_s=0.0, server=True,
         joints=JOINTS, solves_unchecked=False, fallback_roll_samples=0):
    """Start the fake server (optional) and the backend; return (backend, fake)."""
    service = f'{unique_prefix()}/compute_ik'
    fake = None
    if server:
        fake = ros.add(FakeIkServer(service, succeed_on, delay_s, joints, solves_unchecked,
                                    context=ros.context))
    owner = ros.make_node('arm_interface_stand_in')
    backend = MoveItIkBackend(owner, service, 'arm_0', 'arm_0_end_effector_link',
                              'arm_0_base_link', JOINTS, roll_samples, timeout_s,
                              fallback_roll_samples=fallback_roll_samples)
    return backend, fake


def test_first_success_returns_arm_joints_only(ros):
    """Return the 7 arm joints in order and skip the wheel joints of the solution (FR-3)."""
    backend, fake = make(ros, succeed_on=1)
    result = backend.solve(TARGET)
    assert isinstance(result, Ok) and result.value == SOLUTION
    assert len(fake.requests) == 1


def test_request_is_collision_aware_and_in_the_arm_base_frame(ros):
    """Send group, tip link, base frame and avoid_collisions = True (FR-6)."""
    backend, fake = make(ros, succeed_on=1)
    backend.solve(IkRequest(TARGET.position_m, TARGET.tool_axis, seed=SOLUTION))
    ik = fake.requests[0].ik_request
    assert ik.avoid_collisions is True
    assert (ik.group_name, ik.ik_link_name) == ('arm_0', 'arm_0_end_effector_link')
    assert ik.pose_stamped.header.frame_id == 'arm_0_base_link'
    p = ik.pose_stamped.pose.position
    assert (p.x, p.y, p.z) == pytest.approx(TARGET.position_m)
    assert list(ik.robot_state.joint_state.name) == list(JOINTS)
    assert tuple(ik.robot_state.joint_state.position) == pytest.approx(SOLUTION)


def test_tries_other_rolls_about_the_same_tool_axis(ros):
    """Try further roll angles after NO_IK_SOLUTION, each with the same tool axis (gate 17 Nov)."""
    backend, fake = make(ros, succeed_on=3)
    assert backend.solve(TARGET).ok
    assert len(fake.requests) == 3
    quats = []
    for request in fake.requests:
        o = request.ik_request.pose_stamped.pose.orientation
        quats.append((o.x, o.y, o.z, o.w))
        assert angle_between_deg(z_axis(quats[-1]), TARGET.tool_axis) < 1e-6
    assert len({tuple(round(c, 6) for c in q) for q in quats}) == 3


def test_refuses_out_of_reach_with_moveit_code(ros):
    """Refuse with the MoveIt error name and 'out of reach' (FR-3: reject with a reason)."""
    backend, fake = make(ros, succeed_on=None, roll_samples=4)
    result = backend.solve(TARGET)
    assert isinstance(result, Refused)
    assert 'NO_IK_SOLUTION' in result.reason and '4 roll' in result.reason
    assert 'out of reach' in result.reason
    checked = [r for r in fake.requests if r.ik_request.avoid_collisions]
    assert len(checked) == 4 and len(fake.requests) == 8


def test_refuses_colliding_target_and_names_the_cause(ros):
    """Never return a colliding solution; say that the target collides (FR-6, FR-3)."""
    backend, fake = make(ros, succeed_on=None, roll_samples=4, solves_unchecked=True)
    result = backend.solve(TARGET)
    assert isinstance(result, Refused) and 'collides' in result.reason
    assert len(fake.requests) == 5  # 4 checked rolls, then the first unchecked one succeeds


def test_refuses_when_service_missing(ros):
    """Refuse with the service name instead of hanging when move_group does not run."""
    backend, _ = make(ros, succeed_on=1, timeout_s=0.3, server=False)
    start = time.monotonic()
    result = backend.solve(TARGET)
    assert isinstance(result, Refused) and 'not available' in result.reason
    assert time.monotonic() - start < 2.0


def test_refuses_on_timeout(ros):
    """Refuse when move_group does not answer in time."""
    backend, _ = make(ros, succeed_on=1, timeout_s=0.2, delay_s=2.0)
    result = backend.solve(TARGET)
    assert isinstance(result, Refused) and 'no answer' in result.reason


def test_refuses_solution_without_arm_joints(ros):
    """Refuse a solution that lacks an arm joint instead of returning wrong angles."""
    backend, _ = make(ros, succeed_on=1, joints=tuple(f'joint_{i}' for i in range(1, 8)))
    result = backend.solve(TARGET)
    assert isinstance(result, Refused) and 'lacks joints' in result.reason


def test_refuses_invalid_request_without_calling(ros):
    """Refuse a zero tool axis or a short seed before any service call."""
    backend, fake = make(ros, succeed_on=1)
    assert not backend.solve(IkRequest((0.4, 0.0, 0.3), (0.0, 0.0, 0.0))).ok
    assert not backend.solve(IkRequest((0.4, 0.0, 0.3), (0.0, 0.0, 1.0), seed=(0.0,) * 6)).ok
    assert fake.requests == []


@pytest.mark.parametrize('kwargs', [{'service_name': ''}, {'joint_names': JOINTS[:6]},
                                    {'roll_samples': 0}, {'timeout_s': 0.0}])
def test_constructor_refuses_bad_configuration(ros, kwargs):
    """Refuse an empty name, wrong joint count, no roll angle or a zero timeout at start-up."""
    args = {'service_name': '/x/compute_ik', 'group_name': 'arm_0', 'tip_link': 'tip',
            'base_frame': 'base', 'joint_names': JOINTS, 'roll_samples': 8, 'timeout_s': 1.0}
    args.update(kwargs)
    with pytest.raises(ValueError):
        MoveItIkBackend(ros.make_node('bad_config'), **args)


def test_backend_name(ros):
    """Report 'moveit' for logs (FR-6 backend selection)."""
    backend, _ = make(ros, succeed_on=1)
    assert backend.name == 'moveit'


class FakeFkServer(Node):
    """GetPositionFK server returning one scripted pose (or an error code)."""

    def __init__(self, service: str, frame: str = 'arm_0_base_link',
                 code: int = MoveItErrorCodes.SUCCESS, **kwargs) -> None:
        """
        Create the server.

        Parameters
        ----------
        service
            Service name.
        frame
            frame_id of the returned pose.
        code
            MoveItErrorCodes value to answer with.
        **kwargs
            Passed to Node (context).

        """
        super().__init__('fake_fk_server', **kwargs)
        self.requests: list[GetPositionFK.Request] = []
        self._frame = frame
        self._code = code
        self.create_service(GetPositionFK, service, self._on_request)

    def _on_request(self, request, response):
        """Record the request and answer with a pose 0.4 m in front, tool axis -z."""
        self.requests.append(request)
        response.error_code.val = self._code
        if self._code == MoveItErrorCodes.SUCCESS:
            pose = PoseStamped()
            pose.header.frame_id = self._frame
            pose.pose.position.x, pose.pose.position.z = 0.4, 0.3
            pose.pose.orientation.x, pose.pose.orientation.w = 1.0, 0.0  # msg default w = 1
            response.pose_stamped = [pose]
            response.fk_link_names = list(request.fk_link_names)
        return response


def make_fk(ros, frame='arm_0_base_link', code=MoveItErrorCodes.SUCCESS, server=True):
    """Start the fake FK server (optional) and a backend that uses it; return (backend, fake)."""
    fk_service = f'{unique_prefix()}/compute_fk'
    fake = None
    if server:
        fake = ros.add(FakeFkServer(fk_service, frame, code, context=ros.context))
    owner = ros.make_node('arm_interface_fk_stand_in')
    backend = MoveItIkBackend(owner, f'{unique_prefix()}/compute_ik', 'arm_0',
                              'arm_0_end_effector_link', 'arm_0_base_link', JOINTS,
                              timeout_s=0.3, fk_service_name=fk_service)
    return backend, fake


def test_end_effector_pose_from_fk(ros):
    """Return position and quaternion of the tip in the arm base frame (MoveArm result)."""
    backend, fake = make_fk(ros)
    result = backend.end_effector_pose(SOLUTION)
    assert isinstance(result, Ok)
    assert result.value == ((0.4, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0))
    request = fake.requests[0]
    assert request.header.frame_id == 'arm_0_base_link'
    assert list(request.fk_link_names) == ['arm_0_end_effector_link']
    assert list(request.robot_state.joint_state.name) == list(JOINTS)
    assert tuple(request.robot_state.joint_state.position) == pytest.approx(SOLUTION)


@pytest.mark.parametrize('kwargs, words', [
    ({'frame': 'odom'}, "frame 'odom'"),
    ({'code': MoveItErrorCodes.INVALID_LINK_NAME}, 'INVALID_LINK_NAME'),
    ({'server': False}, 'not available'),
])
def test_end_effector_pose_refusals(ros, kwargs, words):
    """Refuse a foreign frame, a MoveIt error and a missing service with the reason."""
    backend, _ = make_fk(ros, **kwargs)
    result = backend.end_effector_pose(SOLUTION)
    assert isinstance(result, Refused) and words in result.reason


def test_end_effector_pose_not_configured(ros):
    """Refuse without a call when arm.fk_service is empty."""
    backend, _ = make(ros, succeed_on=1)
    result = backend.end_effector_pose(SOLUTION)
    assert isinstance(result, Refused) and 'not configured' in result.reason


def test_skips_solutions_outside_the_software_limits(ros):
    """Try the next roll when a solution lies in the margin band; refuse if all do (18 Nov)."""
    backend, fake = make(ros, succeed_on=1, roll_samples=4)
    lower = (-math.inf, -2.36, -math.inf, -0.3, -math.inf, -2.18, -math.inf)  # joint 4 >= -0.3
    upper = (math.inf, 2.36, math.inf, 2.61, math.inf, 2.18, math.inf)
    backend.set_joint_limits(lower, upper)  # SOLUTION has joint 4 = -0.4: outside
    result = backend.solve(TARGET)
    assert isinstance(result, Refused)
    assert 'outside the software joint limits' in result.reason
    assert len(fake.requests) == 4  # every roll tried, no unchecked diagnose call


def test_solution_inside_the_software_limits_is_returned(ros):
    """Return the first solution when it respects the software limits."""
    backend, _ = make(ros, succeed_on=1)
    backend.set_joint_limits((-math.inf,) * 7, (math.inf,) * 7)
    assert backend.solve(TARGET).value == SOLUTION


def test_finer_roll_grid_only_after_every_coarse_angle_failed(ros):
    """
    Try the fallback grid (new angles only) after all coarse rolls failed (sim gate 19 Nov).

    4 coarse rolls (90 deg) fail, the fallback grid of 8 adds the 4 angles at 45 deg + k 90 deg;
    the second of them succeeds: 6 requests, no unchecked diagnose call.
    """
    backend, fake = make(ros, succeed_on=6, roll_samples=4, fallback_roll_samples=8)
    assert backend.solve(IkRequest((0.4, 0.0, 0.3), (0.0, 0.0, -1.0))).ok
    assert len(fake.requests) == 6
    unique = make(ros, succeed_on=None, roll_samples=4, fallback_roll_samples=8)[0]
    result = unique.solve(IkRequest((0.4, 0.0, 0.3), (0.0, 0.0, -1.0)))
    assert not result.ok and '8 roll' in result.reason


def test_skips_solutions_with_a_half_turn_from_the_seed(ros):
    """
    Skip a solution whose joint 5 is about pi from the seed and try the next roll (soak 19 Nov).

    arm_interface would refuse that move (ADR-011); returning it made a reachable task fail.
    """
    backend, fake = make(ros, succeed_on=1, roll_samples=4)
    lower = (-math.inf, -2.36, -math.inf, -2.61, -math.inf, -2.18, -math.inf)
    upper = (math.inf, 2.36, math.inf, 2.61, math.inf, 2.18, math.inf)
    backend.set_joint_limits(lower, upper)
    backend.set_half_turn_margin(0.1)
    seed = list(SOLUTION)
    seed[4] = SOLUTION[4] - math.pi + 0.02  # joint 5 would turn 3.12 rad
    result = backend.solve(IkRequest(TARGET.position_m, TARGET.tool_axis, tuple(seed)))
    assert isinstance(result, Refused) and 'half turn' in result.reason
    assert len(fake.requests) == 4
    near = backend.solve(IkRequest(TARGET.position_m, TARGET.tool_axis, SOLUTION))
    assert near.ok
