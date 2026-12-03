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

import math
import time

from centaurus_arm.arm_interface_node import ArmInterfaceNode
from centaurus_interfaces.action import MoveArm
from centaurus_interfaces.msg import ArmStatus
from centaurus_interfaces.srv import ComputeArmGoal
from centaurus_tests.doubles.fake_robot_description import FakeRobotDescription
from centaurus_tests.doubles.fake_trajectory_server import FakeTrajectoryServer
from centaurus_tests.doubles.harness import flatten_parameters, unique_prefix
from control_msgs.action import FollowJointTrajectory
from doubles import TEST_HOME, TEST_TRANSPORT
from moveit_msgs.msg import ContactInformation
from moveit_msgs.srv import GetStateValidity
import pytest
from rclpy.action import ActionClient


def start(ros, arm_params, fake_ik, delay_s=0.2, succeed=True, urdf=None, extra=None):
    """Start the fake controller and the node under test; return (node, fake, client, prefix)."""
    prefix = unique_prefix()
    ros.add(FakeRobotDescription(topic=f'{prefix}/robot_description', urdf=urdf,
                                 context=ros.context))
    fake = ros.add(FakeTrajectoryServer(
        action_name=f'{prefix}/fjt', joint_states_topic=f'{prefix}/joint_states',
        delay_s=delay_s, succeed=succeed, context=ros.context))
    params = arm_params(prefix)
    params['arm'].update(extra(prefix) if extra else {})
    node = ros.add(ArmInterfaceNode(
        ik_backend=fake_ik, context=ros.context,
        parameter_overrides=flatten_parameters(params)))
    client = ActionClient(ros.make_node('arm_test_client'), MoveArm, f'{prefix}/arm/move_arm')
    assert client.wait_for_server(timeout_sec=5.0)
    return node, fake, client, prefix


def run_goal(ros, client, goal, timeout_s=10.0):
    """Send a MoveArm goal and return its result message."""
    handle = ros.wait_future(client.send_goal_async(goal), 5.0)
    assert handle.accepted
    return ros.wait_future(handle.get_result_async(), timeout_s).result


def test_node_refuses_arm_move_shorter_than_8s(ros, arm_params, fake_ik):
    """Refuse a 5 s MoveArm goal with a reason and send nothing to the controller (SR-3)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=5.0))
    assert not result.success and '8' in result.reason
    assert fake.goals == []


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


def test_success_without_arrival_is_reported_as_failure(ros, arm_params, fake_ik):
    """
    Fail with 'did not arrive' when the controller reports success but the joints did not move.

    Lab 25 Nov, 1 and 2 Dec (F1): the Kortex controller reported "Goal reached, success!" with the
    arm stopped half-way or in fault. Requirement: FR-5.
    """
    _, fake, client, _ = start(ros, arm_params, fake_ik)
    fake.freeze = True
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert not result.success
    assert 'did not arrive' in result.reason and 'FR-5' in result.reason


def test_controller_failure_is_reported_with_reason(ros, arm_params, fake_ik):
    """Report failure with the controller's error string when the controller aborts (FR-5)."""
    _, _, client, _ = start(ros, arm_params, fake_ik, succeed=False)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert not result.success and 'scripted failure' in result.reason


def test_unverified_poses_are_refused(ros, arm_params, fake_ik):
    """Refuse named poses while arm.named_poses_verified is false (VR-1)."""
    prefix = unique_prefix()
    ros.add(FakeRobotDescription(topic=f'{prefix}/robot_description', context=ros.context))
    ros.add(FakeTrajectoryServer(action_name=f'{prefix}/fjt', context=ros.context))
    ros.add(ArmInterfaceNode(ik_backend=fake_ik, context=ros.context,
                             parameter_overrides=flatten_parameters(
                                 arm_params(prefix, poses_verified=False))))
    client = ActionClient(ros.make_node('arm_test_client'), MoveArm, f'{prefix}/arm/move_arm')
    assert client.wait_for_server(timeout_sec=5.0)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0))
    assert not result.success and 'VR-1' in result.reason


def test_cancel_forwards_to_controller(ros, arm_params, fake_ik):
    """Cancel the controller goal when the MoveArm goal is cancelled (FR-8)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik, delay_s=10.0)
    handle = ros.wait_future(client.send_goal_async(
        MoveArm.Goal(named_pose='home', duration_s=8.0)), 5.0)
    assert ros.wait_for(lambda: len(fake.goals) == 1, 3.0)
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert ros.wait_for(lambda: fake.cancel_requests == 1, 1.0)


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


def test_status_reports_transport_posture(ros, arm_params, fake_ik):
    """Publish in_transport_posture = true after reaching the transport pose (SR-6)."""
    _, _, client, prefix = start(ros, arm_params, fake_ik)
    statuses = []
    ros.make_node('status_listener').create_subscription(
        ArmStatus, f'{prefix}/arm/status', statuses.append, 10)
    assert ros.wait_for(lambda: statuses and not statuses[-1].in_transport_posture, 3.0)
    assert run_goal(ros, client, MoveArm.Goal(named_pose='transport', duration_s=8.0)).success
    assert ros.wait_for(lambda: statuses[-1].in_transport_posture, 3.0)


def test_status_ignores_wheel_joints_on_shared_topic(ros, arm_params, fake_ik):
    """
    Evaluate the transport posture from the 7 arm joints of a topic shared with wheel joints.

    The sim publishes arm and wheel joints together on /r100_0000/platform/joint_states
    (verified 12 Nov). Requirement: SR-6.
    """
    prefix = unique_prefix()
    ros.add(FakeRobotDescription(topic=f'{prefix}/robot_description', context=ros.context))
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


def test_target_outside_software_limits_refused(ros, arm_params, fake_ik):
    """Refuse J4 = -146 deg (Kinova Retract) and send nothing (software limits, 19 Nov)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik)
    target = list(TEST_TRANSPORT)
    target[3] = math.radians(-146.0)
    result = run_goal(ros, client, MoveArm.Goal(joint_positions=target, duration_s=8.0))
    assert not result.success and 'software joint limits' in result.reason
    assert fake.goals == []


def test_half_turn_of_a_continuous_joint_refused(ros, arm_params, fake_ik):
    """Refuse J3 0 -> 3.1 rad: within 0.1 rad of a half turn, direction undetermined (ADR-011)."""
    _, fake, client, _ = start(ros, arm_params, fake_ik)
    target = [0.0, 0.0, 3.1, 0.0, 0.0, 0.0, 0.0]
    result = run_goal(ros, client, MoveArm.Goal(joint_positions=target, duration_s=8.0))
    assert not result.success and 'ADR-011' in result.reason
    assert fake.goals == []


def test_software_limits_outside_the_description_refuse_every_move(ros, arm_params, fake_ik):
    """Refuse every move while J6 +-120 deg lies outside a description limit of +-1.5 rad."""
    from centaurus_tests.doubles.fake_robot_description import (
        CLEARPATH_LOWER, CLEARPATH_UPPER, gen3_urdf)
    lower, upper = list(CLEARPATH_LOWER), list(CLEARPATH_UPPER)
    lower[5], upper[5] = -1.5, 1.5
    _, fake, client, _ = start(ros, arm_params, fake_ik, urdf=gen3_urdf('arm_0_', lower, upper))
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert not result.success and 'joint 6' in result.reason
    assert fake.goals == []


def _validity_server(ros, prefix, valid):
    """Serve GetStateValidity answering valid (or a contact between two test links)."""
    calls = []

    def answer(request, response):
        calls.append(list(request.robot_state.joint_state.position))
        response.valid = valid
        if not valid:
            response.contacts = [ContactInformation(contact_body_1='arm_0_forearm_link',
                                                    contact_body_2='plate_link')]
        return response

    node = ros.make_node('validity_server')
    node.create_service(GetStateValidity, f'{prefix}/check_state_validity', answer)
    return calls


def _with_validity(prefix):
    return {'state_validity_service': f'{prefix}/check_state_validity', 'moveit_group': 'arm_0'}


def test_colliding_path_refused_with_the_links(ros, arm_params, fake_ik):
    """Refuse a move whose path collides and name the links; send nothing (FR-6)."""
    prefix = unique_prefix()
    calls = _validity_server(ros, prefix, valid=False)
    _, fake, client, _ = start(ros, arm_params, fake_ik,
                               extra=lambda _: _with_validity(prefix))
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert not result.success and 'plate_link' in result.reason and 'FR-6' in result.reason
    assert calls and fake.goals == []


def test_free_path_is_checked_and_the_pose_reported(ros, arm_params, fake_ik):
    """Check every path sample, move, set path_checked and report the FK pose (FR-6, #38)."""
    prefix = unique_prefix()
    calls = _validity_server(ros, prefix, valid=True)
    fake_ik.fk_pose = ((0.4, 0.0, 0.3), (0.0, 1.0, 0.0, 0.0))
    _, fake, client, _ = start(ros, arm_params, fake_ik,
                               extra=lambda _: _with_validity(prefix))
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert result.success and result.path_checked
    assert len(calls) >= 2 and calls[-1] == pytest.approx(TEST_HOME)
    assert result.end_effector_pose.header.frame_id == 'arm_base_test'
    assert result.end_effector_pose.pose.position.x == pytest.approx(0.4)


def test_without_validity_service_the_path_is_not_checked(ros, arm_params, fake_ik):
    """Move without MoveIt and say so: path_checked = false (FR-6 is a Should)."""
    _, _, client, _ = start(ros, arm_params, fake_ik)
    result = run_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    assert result.success and not result.path_checked
