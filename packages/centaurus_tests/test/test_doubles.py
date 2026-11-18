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
Self-tests of the L2 test doubles and the harness (SD5.6).

The doubles are the only implemented logic in the SD5.1 skeleton, so they are tested for real here
(no xfail). If one of these tests fails, the node tests of arm, base and coordinator cannot be
trusted. Each test runs a double in an in-process RosHarness with unique names (no interference
with other users on ROS_DOMAIN_ID 0).

Owner role: verification (Rico) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_tests.doubles.*, centaurus_tests.mocks.
Units and frames: m, rad, m/s, joint angles [rad], wall-clock waits [s].
Deliberately NOT done here: no robot, no simulator, no launch files (in-process doubles only).
"""

import time

from centaurus_interfaces.action import MoveArm, MoveBase
from centaurus_interfaces.msg import ArmStatus, BaseStatus, Heartbeat
from centaurus_interfaces.srv import ComputeArmGoal
from centaurus_tests.doubles.fake_estop import FakeEstop
from centaurus_tests.doubles.fake_odometry import FakeOdometry
from centaurus_tests.doubles.fake_trajectory_server import FakeTrajectoryServer
from centaurus_tests.doubles.harness import flatten_parameters, RosHarness, unique_prefix
from centaurus_tests.doubles.mock_arm_server import MockArmServer
from centaurus_tests.doubles.mock_base_server import MockBaseServer
from centaurus_tests.mocks import fake_odometry as mocks_fake_odometry
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import pytest
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint


@pytest.fixture
def ros():
    """Provide a running RosHarness and shut it down afterwards."""
    harness = RosHarness()
    yield harness
    harness.shutdown()


def _wait_until_quiet(messages, quiet_s, timeout_s):
    """
    Wait until no message was appended to `messages` for quiet_s.

    Parameters
    ----------
    messages
        List that a subscription callback appends to.
    quiet_s
        Required time without a new message [s].
    timeout_s
        Give up after this time [s].

    Returns
    -------
    bool
        True once the list did not grow for quiet_s, False on timeout.

    """
    deadline = time.monotonic() + timeout_s
    count, since = len(messages), time.monotonic()
    while time.monotonic() < deadline:
        time.sleep(0.02)
        if len(messages) != count:
            count, since = len(messages), time.monotonic()
        elif time.monotonic() - since >= quiet_s:
            return True
    return False


def _send_goal(ros, client, goal, timeout_s=5.0):
    """Send an action goal, wait for acceptance and return (goal_handle, result_future)."""
    assert client.wait_for_server(timeout_sec=timeout_s)
    handle = ros.wait_future(client.send_goal_async(goal), timeout_s)
    assert handle.accepted
    return handle, handle.get_result_async()


def test_flatten_parameters_uses_dotted_names():
    """
    Flatten nested YAML-like dicts into dotted ROS parameter names.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    params = flatten_parameters({'base': {'limits': {'max': 0.1}}, 'target': 'sim'})
    assert {p.name: p.value for p in params} == {'base.limits.max': 0.1, 'target': 'sim'}


def test_unique_prefix_differs_between_calls():
    """
    Give every test its own name prefix.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    assert unique_prefix() != unique_prefix()
    assert unique_prefix().startswith('/test_')


def test_mocks_alias_points_to_doubles():
    """
    Keep exactly one implementation: mocks/ re-exports doubles/.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    assert mocks_fake_odometry.FakeOdometry is FakeOdometry


def test_fake_trajectory_server_succeeds_and_publishes_positions(ros):
    """
    Succeed after the delay, record the goal and publish the reached joint positions.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    server = ros.add(FakeTrajectoryServer(
        action_name=f'{prefix}/fjt', joint_states_topic=f'{prefix}/joint_states', delay_s=0.2,
        context=ros.context))
    client_node = ros.make_node('fjt_client')
    states = []
    client_node.create_subscription(
        JointState,
        f'{prefix}/joint_states', states.append, 10)
    client = ActionClient(client_node, FollowJointTrajectory, f'{prefix}/fjt')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = server.joint_names
    goal.trajectory.points = [JointTrajectoryPoint(positions=[0.5] * 7)]
    start = time.monotonic()
    _, result_future = _send_goal(ros, client, goal)
    result = ros.wait_future(result_future)
    assert time.monotonic() - start >= 0.2
    assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
    assert len(server.goals) == 1
    assert ros.wait_for(lambda: states and list(states[-1].position) == [0.5] * 7, 2.0)


def test_fake_trajectory_server_publishes_extra_joints_first(ros):
    """
    Publish caller-chosen extra joints before the 7 arm joints on one JointState topic.

    Requirement: VR-1 (mimics the shared sim topic /r100_0000/platform/joint_states).
    """
    prefix = unique_prefix()
    wheels = [f'test_wheel_{i}' for i in range(1, 5)]
    server = ros.add(FakeTrajectoryServer(
        action_name=f'{prefix}/fjt', joint_states_topic=f'{prefix}/joint_states',
        extra_joints=wheels, context=ros.context))
    states = []
    ros.make_node('joint_listener').create_subscription(
        JointState, f'{prefix}/joint_states', states.append, 10)
    assert ros.wait_for(lambda: bool(states), 3.0)
    assert list(states[-1].name) == wheels + server.joint_names
    assert len(states[-1].position) == 11


def test_fake_trajectory_server_scripted_failure(ros):
    """
    Abort with PATH_TOLERANCE_VIOLATED when scripted to fail.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    ros.add(FakeTrajectoryServer(action_name=f'{prefix}/fjt', succeed=False,
                                 context=ros.context))
    client = ActionClient(ros.make_node('fjt_client'), FollowJointTrajectory, f'{prefix}/fjt')
    _, result_future = _send_goal(ros, client, FollowJointTrajectory.Goal())
    result = ros.wait_future(result_future)
    assert result.result.error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED


def test_fake_odometry_integrates_command_and_goes_stale(ros):
    """
    Integrate body-frame velocity into odometry; stop publishing when stale.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    fake = ros.add(FakeOdometry(cmd_vel_topic=f'{prefix}/cmd_vel', odom_topic=f'{prefix}/odom',
                                context=ros.context))
    node = ros.make_node('odom_client')
    odoms = []
    node.create_subscription(Odometry, f'{prefix}/odom', odoms.append, 10)
    pub = node.create_publisher(TwistStamped, f'{prefix}/cmd_vel', 10)
    cmd = TwistStamped()
    cmd.twist.linear.x = 0.1
    assert ros.wait_for(lambda: pub.get_subscription_count() > 0, 3.0)
    pub.publish(cmd)
    assert ros.wait_for(lambda: fake.x > 0.02, 3.0)
    t_zero = time.monotonic()
    pub.publish(TwistStamped())
    assert ros.wait_for(lambda: fake.first_zero_command_after(t_zero) is not None, 2.0)
    assert fake.last_command() == (0.0, 0.0, 0.0)
    assert ros.wait_for(lambda: len(odoms) > 5, 2.0)
    fake.go_stale()
    t_stale_ns = fake.get_clock().now().nanoseconds
    # A message published just before go_stale() may still be in flight; on a slow CI runner it
    # can arrive later than a fixed settle time (seen 18 Nov: 12 != 11). So the test does not
    # count messages after a fixed sleep. Instead it requires:
    # 1. no received message is stamped after go_stale() returned (catches a go_stale() that
    #    stops late, however short the delay),
    # 2. the stream gets quiet within 1 s (the SR-5 stop budget) and then stays quiet.
    assert _wait_until_quiet(odoms, quiet_s=0.2, timeout_s=1.0)
    late = [m for m in odoms if Time.from_msg(m.header.stamp).nanoseconds > t_stale_ns]
    assert not late, f'{len(late)} odometry message(s) stamped after go_stale()'
    count = len(odoms)
    time.sleep(0.3)
    assert len(odoms) == count
    fake.resume()
    assert ros.wait_for(lambda: len(odoms) > count, 2.0)


def test_fake_odometry_set_pose_and_yaw_wrap(ros):
    """
    Teleport the robot and keep yaw wrapped to (-pi, pi] while turning.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    fake = ros.add(FakeOdometry(cmd_vel_topic=f'{prefix}/cmd_vel', odom_topic=f'{prefix}/odom',
                                context=ros.context))
    fake.set_pose(1.0, 2.0, 3.1)
    node = ros.make_node('odom_client')
    pub = node.create_publisher(TwistStamped, f'{prefix}/cmd_vel', 10)
    cmd = TwistStamped()
    cmd.twist.angular.z = 0.5
    assert ros.wait_for(lambda: pub.get_subscription_count() > 0, 3.0)
    pub.publish(cmd)
    assert ros.wait_for(lambda: fake.yaw < 0.0, 3.0)
    assert -3.1416 < fake.yaw <= 3.1416
    assert (fake.x, fake.y) == (1.0, 2.0)


def test_fake_estop_publishes_best_effort(ros):
    """
    Publish the e-stop state with best-effort QoS; press and release change it.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    estop = ros.add(FakeEstop(topic=f'{prefix}/estop', context=ros.context))
    node = ros.make_node('estop_client')
    values = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Bool, f'{prefix}/estop', lambda m: values.append(m.data), qos)
    assert ros.wait_for(lambda: values and values[-1] is False, 3.0)
    estop.press()
    assert ros.wait_for(lambda: values[-1] is True, 2.0)
    estop.release()
    assert ros.wait_for(lambda: values[-1] is False, 2.0)


def test_mock_arm_server_move_ik_and_status(ros):
    """
    Serve MoveArm, ComputeArmGoal and ArmStatus as scripted.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    mock = ros.add(MockArmServer(
        move_arm_action=f'{prefix}/move_arm', compute_arm_goal_service=f'{prefix}/ik',
        arm_status_topic=f'{prefix}/status', move_delay_s=0.1, ik_joints=[0.2] * 7,
        context=ros.context))
    node = ros.make_node('arm_client')
    statuses = []
    node.create_subscription(ArmStatus, f'{prefix}/status', statuses.append, 10)
    client = ActionClient(node, MoveArm, f'{prefix}/move_arm')
    goal = MoveArm.Goal(named_pose='transport', duration_s=8.0)
    _, result_future = _send_goal(ros, client, goal)
    assert ros.wait_future(result_future).result.success
    assert mock.move_goals[0].named_pose == 'transport'
    assert ros.wait_for(lambda: statuses and statuses[-1].in_transport_posture, 2.0)
    ik = node.create_client(ComputeArmGoal, f'{prefix}/ik')
    assert ik.wait_for_service(timeout_sec=3.0)
    response = ros.wait_future(ik.call_async(ComputeArmGoal.Request()))
    assert response.success and list(response.joint_positions) == [0.2] * 7
    mock.ik_joints = []
    response = ros.wait_future(ik.call_async(ComputeArmGoal.Request()))
    assert not response.success and response.reason == 'scripted IK refusal'
    assert result_frame_is_empty(ros, client)
    pose = PoseStamped()
    pose.header.frame_id = 'arm_base_test'
    pose.pose.position.x = 0.5
    mock.end_effector_pose = pose
    _, result_future = _send_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    reported = ros.wait_future(result_future).result.end_effector_pose
    assert reported.header.frame_id == 'arm_base_test' and reported.pose.position.x == 0.5


def result_frame_is_empty(ros, client) -> bool:
    """Return True if a move without a scripted pose reports an empty end_effector_pose."""
    _, result_future = _send_goal(ros, client, MoveArm.Goal(named_pose='home', duration_s=8.0))
    return ros.wait_future(result_future).result.end_effector_pose.header.frame_id == ''


def test_mock_arm_server_records_cancel(ros):
    """
    Cancel a running move and record the cancel time.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    mock = ros.add(MockArmServer(move_arm_action=f'{prefix}/move_arm',
                                 compute_arm_goal_service=f'{prefix}/ik',
                                 arm_status_topic=f'{prefix}/status', move_delay_s=10.0,
                                 context=ros.context))
    client = ActionClient(ros.make_node('arm_client'), MoveArm, f'{prefix}/move_arm')
    handle, result_future = _send_goal(ros, client, MoveArm.Goal(named_pose='home'))
    ros.wait_future(handle.cancel_goal_async())
    result = ros.wait_future(result_future, 2.0)
    assert not result.result.success
    assert mock.cancel_requests == 1 and len(mock.cancel_times) == 1


def test_mock_base_server_reports_stop_offset_and_heartbeats(ros):
    """
    Report goal + stop_offset as the measured stop pose and record heartbeats.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    mock = ros.add(MockBaseServer(
        move_base_action=f'{prefix}/move_base', base_status_topic=f'{prefix}/status',
        heartbeat_topic=f'{prefix}/hb', move_delay_s=0.1, stop_offset=(0.03, -0.02, 0.01),
        context=ros.context))
    node = ros.make_node('base_client')
    statuses = []
    node.create_subscription(BaseStatus, f'{prefix}/status', statuses.append, 10)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    hb_pub = node.create_publisher(Heartbeat, f'{prefix}/hb', qos)
    client = ActionClient(node, MoveBase, f'{prefix}/move_base')
    goal = MoveBase.Goal(frame_id='odom', x=1.0, y=0.5, yaw=0.2)
    _, result_future = _send_goal(ros, client, goal)
    result = ros.wait_future(result_future).result
    assert result.success
    assert (result.final_x, result.final_y) == pytest.approx((1.03, 0.48))
    assert result.final_yaw == pytest.approx(0.21)
    assert result.error_m == pytest.approx((0.03 ** 2 + 0.02 ** 2) ** 0.5)
    assert ros.wait_for(lambda: statuses and statuses[-1].x == pytest.approx(1.03), 2.0)
    assert statuses[-1].header.frame_id == 'odom'
    assert ros.wait_for(lambda: hb_pub.get_subscription_count() > 0, 3.0)
    hb_pub.publish(Heartbeat(seq=7))
    assert ros.wait_for(lambda: 7 in mock.heartbeats, 2.0)


def test_mock_base_server_refuses_goal_in_other_frame(ros):
    """
    Refuse a goal that is not in the mock's odometry frame, like base_interface (ADR-007).

    Requirement: VR-1 (L2 test doubles used by the node tests), FR-7.
    """
    prefix = unique_prefix()
    mock = ros.add(MockBaseServer(move_base_action=f'{prefix}/move_base',
                                  base_status_topic=f'{prefix}/status',
                                  heartbeat_topic=f'{prefix}/hb', move_delay_s=0.05,
                                  frame_id='odom_test', context=ros.context))
    client = ActionClient(ros.make_node('base_client'), MoveBase, f'{prefix}/move_base')
    goal = MoveBase.Goal(frame_id='centaurus_task', x=1.0)
    _, result_future = _send_goal(ros, client, goal)
    result = ros.wait_future(result_future).result
    assert not result.success
    assert 'centaurus_task' in result.reason and 'odom_test' in result.reason
    assert mock.pose == (0.0, 0.0, 0.0) and not mock.moving
    _, result_future = _send_goal(ros, client, MoveBase.Goal(frame_id='odom_test', x=1.0))
    assert ros.wait_future(result_future).result.success


def test_mock_base_server_failure_and_cancel(ros):
    """
    Abort when scripted to fail; cancel a hanging drive and record the cancel.

    Requirement: VR-1 (L2 test doubles used by the node tests).
    """
    prefix = unique_prefix()
    mock = ros.add(MockBaseServer(move_base_action=f'{prefix}/move_base',
                                  base_status_topic=f'{prefix}/status',
                                  heartbeat_topic=f'{prefix}/hb', move_delay_s=0.05,
                                  move_succeed=False, context=ros.context))
    client = ActionClient(ros.make_node('base_client'), MoveBase, f'{prefix}/move_base')
    _, result_future = _send_goal(ros, client, MoveBase.Goal(frame_id='odom'))
    result = ros.wait_future(result_future).result
    assert not result.success and 'scripted failure' in result.reason
    mock.move_delay_s = 30.0
    handle, result_future = _send_goal(ros, client, MoveBase.Goal(frame_id='odom'))
    ros.wait_future(handle.cancel_goal_async())
    assert not ros.wait_future(result_future, 2.0).result.success
    assert mock.cancel_requests == 1
