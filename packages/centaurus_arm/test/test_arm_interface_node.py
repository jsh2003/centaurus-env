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
L2 TDD node tests: arm_interface against the fake trajectory controller (SD5.2, FR-5, SR-3, SR-6).

Runs in-process with centaurus_tests.doubles.harness.RosHarness (no launch file, unique names per
test). The node is created INSIDE each test so the stub's NotImplementedError makes the test xfail.
xfail(raises=NotImplementedError, strict=True) until implemented (see test_limits.py docstring).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.arm_interface_node, centaurus_tests.doubles.
Units and frames: durations [s], joint angles [rad], wall-clock waits [s].
Deliberately NOT done here: no robot, no simulator, no launch files (in-process doubles only).
"""

import time

from centaurus_arm.arm_interface_node import ArmInterfaceNode
from centaurus_interfaces.action import MoveArm
from centaurus_interfaces.msg import ArmStatus
from centaurus_interfaces.srv import ComputeArmGoal
from centaurus_tests.doubles.fake_trajectory_server import FakeTrajectoryServer
from centaurus_tests.doubles.harness import flatten_parameters, unique_prefix
from control_msgs.action import FollowJointTrajectory
from doubles import TEST_TRANSPORT
import pytest
from rclpy.action import ActionClient

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.2: arm_interface node not implemented')


def start(ros, arm_params, fake_ik, delay_s=0.2, succeed=True):
    """Start the fake controller and the node under test; return (node, fake, client, prefix)."""
    prefix = unique_prefix()
    fake = ros.add(FakeTrajectoryServer(
        action_name=f'{prefix}/fjt', joint_states_topic=f'{prefix}/joint_states',
        delay_s=delay_s, succeed=succeed, context=ros.context))
    node = ros.add(ArmInterfaceNode(
        ik_backend=fake_ik, context=ros.context,
        parameter_overrides=flatten_parameters(arm_params(prefix))))
    client = ActionClient(ros.make_node('arm_test_client'), MoveArm, f'{prefix}/arm/move_arm')
    assert client.wait_for_server(timeout_sec=5.0)
    return node, fake, client, prefix


def run_goal(ros, client, goal, timeout_s=10.0):
    """Send a MoveArm goal and return its result message."""
    handle = ros.wait_future(client.send_goal_async(goal), 5.0)
    assert handle.accepted
    return ros.wait_future(handle.get_result_async(), timeout_s).result


@tdd_red
def test_node_refuses_arm_move_shorter_than_8s(ros, arm_params, fake_ik):
    """Refuse a 5 s MoveArm goal with a reason and send nothing to the controller (SR-3)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=5.0))
    assert not result.success and '8' in result.reason
    assert fake.goals == []


@tdd_red
def test_reports_success_only_after_controller_confirms(ros, arm_params, fake_ik):
    """Report success only after the controller result arrives (FR-5)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik, delay_s=0.5)
    start_time = time.monotonic()
    result = run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0))
    assert result.success
    assert time.monotonic() - start_time >= 0.5
    trajectory = fake.goals[0].trajectory
    assert list(trajectory.joint_names) == [f'arm_0_joint_{i}' for i in range(1, 8)]
    assert list(trajectory.points[-1].positions) == pytest.approx(TEST_TRANSPORT)
    assert trajectory.points[-1].time_from_start.sec == 8


@tdd_red
def test_controller_failure_is_reported_with_reason(ros, arm_params, fake_ik):
    """Report failure with the controller's error string when the controller aborts (FR-5)."""
    _, _, client, _ = start(ros, arm_params, fake_ik, succeed=False)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert not result.success and 'scripted failure' in result.reason


@tdd_red
def test_unverified_poses_are_refused(ros, arm_params, fake_ik):
    """Refuse named poses while arm.named_poses_verified is false (VR-1)."""
    prefix = unique_prefix()
    ros.add(FakeTrajectoryServer(action_name=f'{prefix}/fjt', context=ros.context))
    ros.add(ArmInterfaceNode(ik_backend=fake_ik, context=ros.context,
                             parameter_overrides=flatten_parameters(
                                 arm_params(prefix, poses_verified=False))))
    client = ActionClient(ros.make_node('arm_test_client'), MoveArm, f'{prefix}/arm/move_arm')
    assert client.wait_for_server(timeout_sec=5.0)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0))
    assert not result.success and 'VR-1' in result.reason


@tdd_red
def test_cancel_forwards_to_controller(ros, arm_params, fake_ik):
    """Cancel the controller goal when the MoveArm goal is cancelled (FR-8)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik, delay_s=10.0)
    handle = ros.wait_future(client.send_goal_async(
        MoveArm.Goal(named_pose='home', duration_s=8.0)), 5.0)
    assert ros.wait_for(lambda: len(fake.goals) == 1, 3.0)
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert ros.wait_for(lambda: fake.cancel_requests == 1, 1.0)


@tdd_red
def test_compute_arm_goal_uses_injected_backend(ros, arm_params, fake_ik):
    """Answer ComputeArmGoal with the injected IkBackend (FR-3)."""
    _, _, _, prefix = start(ros, arm_params, fake_ik)
    ik = ros.make_node('ik_test_client').create_client(
        ComputeArmGoal, f'{prefix}/arm/compute_arm_goal')
    assert ik.wait_for_service(timeout_sec=5.0)
    request = ComputeArmGoal.Request()
    request.target.header.frame_id = 'arm_base_test'
    request.target.pose.position.x = 0.4
    request.target.pose.orientation.w = 1.0
    response = ros.wait_future(ik.call_async(request), 5.0)
    assert response.success and len(response.joint_positions) == 7
    assert fake_ik.requests[0].position_m == pytest.approx((0.4, 0.0, 0.0))


@tdd_red
def test_status_reports_transport_posture(ros, arm_params, fake_ik):
    """Publish in_transport_posture = true after reaching the transport pose (SR-6)."""
    _, _, client, prefix = start(ros, arm_params, fake_ik)
    statuses = []
    ros.make_node('status_listener').create_subscription(
        ArmStatus, f'{prefix}/arm/status', statuses.append, 10)
    assert ros.wait_for(lambda: statuses and not statuses[-1].in_transport_posture, 3.0)
    assert run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0)).success
    assert ros.wait_for(lambda: statuses[-1].in_transport_posture, 3.0)


@tdd_red
def test_status_ignores_wheel_joints_on_shared_topic(ros, arm_params, fake_ik):
    """
    Evaluate the transport posture from the 7 arm joints of a topic shared with wheel joints.

    The sim publishes arm and wheel joints together on /r100_0000/platform/joint_states
    (verified 12 Nov). Requirement: SR-6.
    """
    prefix = unique_prefix()
    ros.add(FakeTrajectoryServer(
        action_name=f'{prefix}/fjt', joint_states_topic=f'{prefix}/joint_states',
        extra_joints=[f'test_wheel_{i}' for i in range(1, 5)], context=ros.context))
    ros.add(ArmInterfaceNode(ik_backend=fake_ik, context=ros.context,
                             parameter_overrides=flatten_parameters(arm_params(prefix))))
    client = ActionClient(ros.make_node('arm_test_client'), MoveArm, f'{prefix}/arm/move_arm')
    assert client.wait_for_server(timeout_sec=5.0)
    statuses = []
    ros.make_node('status_listener').create_subscription(
        ArmStatus, f'{prefix}/arm/status', statuses.append, 10)
    assert run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0)).success
    assert ros.wait_for(lambda: statuses and statuses[-1].in_transport_posture, 3.0)


def test_fake_controller_error_code_constant_exists():
    """
    Guard the double's contract: SUCCESSFUL is 0 in control_msgs (implemented, no xfail).

    Requirement: FR-5 (contract of the fake controller).
    """
    assert FollowJointTrajectory.Result.SUCCESSFUL == 0
