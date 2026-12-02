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
L2 TDD node tests: task_server against mock arm_interface / base_interface (SD5.5).

Requirements: FR-7 (step order), FR-8 (status >= 1 Hz in every state, cancel stops both within
1 s), SR-4 (reset service), SR-5 (heartbeat for the base watchdog).
Runs in-process with centaurus_tests.doubles (RosHarness, MockArmServer, MockBaseServer) and unique
names. Written before the implementation (red); xfail markers removed once task_server was
implemented (green, 18 Nov 2026).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_coordinator.task_server_node,
    centaurus_tests.doubles.
Units and frames: ExecuteTask targets in the task frame [m]; MoveBase goals in the odometry
    frame of MockBaseServer ('odom', ADR-007); rates [Hz]; wall-clock waits [s].
Deliberately NOT done here: no robot, no simulator, no launch files (in-process doubles only).
"""

import math
import time

from centaurus_coordinator.core.clients import StepStatus
from centaurus_coordinator.operator_heartbeat_node import OperatorHeartbeatNode
from centaurus_coordinator.task_server_node import _move_arm_result, TaskServerNode
from centaurus_interfaces.action import ExecuteTask, MoveArm
from centaurus_interfaces.msg import TaskStatus
from centaurus_tests.doubles.harness import flatten_parameters, unique_prefix
from centaurus_tests.doubles.mock_arm_server import MockArmServer
from centaurus_tests.doubles.mock_base_server import MockBaseServer
from geometry_msgs.msg import PoseStamped
import pytest
from rclpy.action import ActionClient
from std_srvs.srv import Trigger


class Rig:
    """Mocks around one task_server under test."""

    def __init__(self, ros, coordinator_params, base_delay_s=0.2, operator=True):
        """Start the mocks, the operator heartbeat and the node under test (prefixed names)."""
        self.ros = ros
        p = unique_prefix()
        self.prefix = p
        self.arm = ros.add(MockArmServer(
            move_arm_action=f'{p}/centaurus/arm/move_arm',
            compute_arm_goal_service=f'{p}/centaurus/arm/compute_arm_goal',
            arm_status_topic=f'{p}/centaurus/arm/status', move_delay_s=0.1,
            context=ros.context))
        self.base = ros.add(MockBaseServer(
            move_base_action=f'{p}/centaurus/base/move_base',
            base_status_topic=f'{p}/centaurus/base/status',
            heartbeat_topic=f'{p}/centaurus/heartbeat', move_delay_s=base_delay_s,
            base_reset_service=f'{p}/centaurus/base/reset', context=ros.context))
        self.helper = ros.make_node('task_test_helper')
        self.statuses = []
        self.helper.create_subscription(TaskStatus, f'{p}/centaurus/task_status',
                                        self.statuses.append, 10)
        params = flatten_parameters(coordinator_params(p))
        self.operator = (ros.add(OperatorHeartbeatNode(context=ros.context,
                                                       parameter_overrides=params))
                         if operator else None)
        self.node = ros.add(TaskServerNode(context=ros.context, parameter_overrides=params))
        self.client = ActionClient(self.helper, ExecuteTask, f'{p}/centaurus/execute_task')
        assert self.client.wait_for_server(timeout_sec=5.0)

    def goal(self, x=2.0, y=0.0, z=0.5):
        """Return an ExecuteTask goal in the task frame, tool axis pointing down."""
        goal = ExecuteTask.Goal()
        goal.target.header.frame_id = 'centaurus_task'
        goal.target.pose.position.x, goal.target.pose.position.y = x, y
        goal.target.pose.position.z = z
        goal.target.pose.orientation.x = 1.0  # 180 deg about x: local +z points down
        goal.target.pose.orientation.w = 0.0  # ROS default w = 1.0 would make |q| = 1.41
        return goal

    def send(self, goal):
        """Send a goal and return the accepted handle."""
        handle = self.ros.wait_future(self.client.send_goal_async(goal), 5.0)
        assert handle.accepted
        return handle


def test_status_published_at_least_1hz_in_idle(ros, coordinator_params):
    """Publish TaskStatus >= 1 Hz (planned 2 Hz) while IDLE (FR-8)."""
    rig = Rig(ros, coordinator_params)
    time.sleep(2.2)
    assert len(rig.statuses) >= 3
    assert rig.statuses[-1].state == 'IDLE' and not rig.statuses[-1].reset_required


def test_heartbeat_reaches_base_at_10hz(ros, coordinator_params):
    """Publish the heartbeat at about 10 Hz for the base watchdog (SR-5)."""
    rig = Rig(ros, coordinator_params)
    time.sleep(1.0)
    assert len(rig.base.heartbeats) >= 7
    assert rig.base.heartbeats == sorted(rig.base.heartbeats)


def test_full_task_runs_steps_in_order(ros, coordinator_params):
    """Run transport -> base -> IK -> reach through the mocks and succeed (FR-7)."""
    rig = Rig(ros, coordinator_params)
    result = ros.wait_future(rig.send(rig.goal()).get_result_async(), 20.0).result
    assert result.success, result.reason
    assert [g.named_pose for g in rig.arm.move_goals] == ['transport', '']
    assert len(rig.base.move_goals) == 1 and rig.base.move_goals[0].frame_id == 'odom'
    assert len(rig.arm.ik_requests) == 1
    states = [s.state for s in rig.statuses]
    for name in ('ARM_TRANSPORT', 'BASE_MOVE', 'ARM_REACH'):
        assert name in states


def test_result_has_no_error_estimate_without_end_effector_pose(ros, coordinator_params):
    """Report NaN, not 0.0, when arm_interface sends no end_effector_pose (ExecuteTask)."""
    rig = Rig(ros, coordinator_params)
    result = ros.wait_future(rig.send(rig.goal()).get_result_async(), 20.0).result
    assert result.success, result.reason
    assert math.isnan(result.position_error_m) and math.isnan(result.orientation_error_deg)


def test_result_carries_error_estimate_from_end_effector_pose(ros, coordinator_params):
    """
    Estimate the end-effector error from the pose in the MoveArm result.

    The arm base frame and the task frame differ by a rigid motion, so the position error equals
    the distance between the reported pose and the IK target, both in the arm base frame.
    """
    rig = Rig(ros, coordinator_params)
    pose = PoseStamped()
    pose.header.frame_id = coordinator_params('/x')['arm']['base_frame']
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = 0.4, 0.1, 0.2
    pose.pose.orientation.w = 1.0  # tool axis = +z of the arm base frame
    rig.arm.end_effector_pose = pose
    result = ros.wait_future(rig.send(rig.goal()).get_result_async(), 20.0).result
    assert result.success, result.reason
    target = rig.arm.ik_requests[0].target.pose.position
    expected = math.dist((0.4, 0.1, 0.2), (target.x, target.y, target.z))
    assert result.position_error_m == pytest.approx(expected, abs=1e-6)
    assert math.isfinite(result.orientation_error_deg)


@pytest.mark.parametrize('frame, w', [('', 1.0), ('other_frame', 1.0), ('arm_0_base_link', 0.0)])
def test_unusable_end_effector_pose_gives_no_estimate(frame, w):
    """Ignore a pose with an empty or foreign frame or a zero quaternion; success stays true."""
    result = MoveArm.Result(success=True)
    result.end_effector_pose.header.frame_id = frame
    result.end_effector_pose.pose.orientation.w = w
    step = _move_arm_result(result, 'arm_0_base_link')
    assert step.status is StepStatus.SUCCEEDED and step.payload is None


def test_valid_end_effector_pose_becomes_payload():
    """Turn a valid pose into an EndEffectorPose with the tool axis = local +z."""
    result = MoveArm.Result(success=True)
    result.end_effector_pose.header.frame_id = 'arm_0_base_link'
    result.end_effector_pose.pose.position.x = 0.5
    q = result.end_effector_pose.pose.orientation
    q.x, q.w = 1.0, 0.0  # half turn about x: tool axis -z (msg default is w = 1)
    step = _move_arm_result(result, 'arm_0_base_link')
    assert step.payload.position_m == (0.5, 0.0, 0.0)
    assert step.payload.tool_axis == pytest.approx((0.0, 0.0, -1.0))


def test_cancel_stops_both_robots_within_1s(ros, coordinator_params):
    """Cancel the base goal within 1 s of the operator cancel, enter STOP (FR-8, SR-4)."""
    rig = Rig(ros, coordinator_params, base_delay_s=30.0)
    handle = rig.send(rig.goal())
    assert ros.wait_for(lambda: len(rig.base.move_goals) == 1, 10.0)
    t_cancel = time.monotonic()
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert ros.wait_for(lambda: rig.base.cancel_times, 1.0)
    assert rig.base.cancel_times[0] - t_cancel <= 1.0
    assert ros.wait_for(lambda: rig.statuses and rig.statuses[-1].state == 'STOP'
                        and rig.statuses[-1].reset_required, 2.0)


def test_reset_service_leaves_stop_only(ros, coordinator_params):
    """Refuse reset in IDLE; after a STOP, reset returns to IDLE and accepts tasks (SR-4)."""
    rig = Rig(ros, coordinator_params, base_delay_s=30.0)
    reset = rig.helper.create_client(Trigger, f'{rig.prefix}/centaurus/reset')
    assert reset.wait_for_service(timeout_sec=5.0)
    assert not ros.wait_future(reset.call_async(Trigger.Request()), 3.0).success
    handle = rig.send(rig.goal())
    assert ros.wait_for(lambda: len(rig.base.move_goals) == 1, 10.0)
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert ros.wait_for(lambda: rig.statuses and rig.statuses[-1].state == 'STOP', 2.0)
    refused = ros.wait_future(rig.client.send_goal_async(rig.goal()), 5.0)
    assert not refused.accepted
    assert ros.wait_for(lambda: not rig.base.moving, 2.0)
    assert ros.wait_future(reset.call_async(Trigger.Request()), 3.0).success
    assert ros.wait_for(lambda: rig.statuses[-1].state == 'IDLE', 2.0)


def test_reset_in_idle_clears_tripped_base_watchdog(ros, coordinator_params):
    """Reset in IDLE calls the base reset service; then a task is accepted (SR-4, SR-5)."""
    rig = Rig(ros, coordinator_params)
    rig.base.watchdog_tripped = True
    time.sleep(0.3)  # BaseStatus with watchdog_tripped reaches task_server
    refused = ros.wait_future(rig.send(rig.goal()).get_result_async(), 10.0).result
    assert not refused.success and 'base watchdog tripped' in refused.reason
    assert rig.base.move_goals == []
    reset = rig.helper.create_client(Trigger, f'{rig.prefix}/centaurus/reset')
    assert reset.wait_for_service(timeout_sec=5.0)
    response = ros.wait_future(reset.call_async(Trigger.Request()), 5.0)
    assert response.success, response.message
    assert rig.base.watchdog_resets == 1 and not rig.base.watchdog_tripped
    time.sleep(0.3)  # next BaseStatus reaches task_server
    handle = rig.send(rig.goal())
    assert ros.wait_future(handle.get_result_async(), 30.0).result.success


def test_reset_passes_on_why_base_watchdog_stays_tripped(ros, coordinator_params):
    """Refuse the reset with the base's reason while it cannot clear its watchdog (SR-5)."""
    rig = Rig(ros, coordinator_params)
    rig.base.watchdog_tripped = True
    rig.base.watchdog_reset_refusal = 'base watchdog reset refused: e-stop active'
    time.sleep(0.3)
    reset = rig.helper.create_client(Trigger, f'{rig.prefix}/centaurus/reset')
    assert reset.wait_for_service(timeout_sec=5.0)
    response = ros.wait_future(reset.call_async(Trigger.Request()), 5.0)
    assert not response.success and 'e-stop active' in response.message
    assert rig.base.watchdog_tripped


def test_unreachable_target_rejected_with_reason(ros, coordinator_params):
    """Finish with success = false and a reason; no robot goal is sent (FR-3)."""
    rig = Rig(ros, coordinator_params)
    result = ros.wait_future(rig.send(rig.goal(z=1.6)).get_result_async(), 5.0).result
    assert not result.success and 'FR-3' in result.reason
    assert rig.arm.move_goals == [] and rig.base.move_goals == []


def test_non_unit_quaternion_aborted_with_reason(ros, coordinator_params):
    """
    Abort a target whose orientation is not a unit quaternion; no robot goal is sent.

    The ROS default orientation.w = 1.0 plus x = 1.0 gives |q| = 1.41 (tool axis undefined).

    Requirement: FR-3 (refuse with a reason).
    """
    rig = Rig(ros, coordinator_params)
    goal = rig.goal()
    goal.target.pose.orientation.w = 1.0
    result = ros.wait_future(rig.send(goal).get_result_async(), 5.0).result
    assert not result.success and 'unit quaternion' in result.reason
    assert rig.arm.move_goals == [] and rig.base.move_goals == []


def test_refuses_to_start_with_placeholder_geometry(ros, coordinator_params):
    """
    Raise ValueError at start-up while the URDF geometry is still a 0.0 placeholder.

    Requirement: FR-2 (validated target YAML before anything moves).
    """
    params = coordinator_params(unique_prefix())
    params['splitter']['ridgeback_top_height_m'] = 0.0
    with pytest.raises(ValueError, match='ridgeback_top_height_m'):
        TaskServerNode(context=ros.context, parameter_overrides=flatten_parameters(params))


def test_lost_operator_heartbeat_stops_both_robots_within_1s(ros, coordinator_params):
    """
    Enter STOP and cancel the base within 1 s when the operator heartbeat stops (ADR-008).

    The timeout is 0.5 s; the base cancel must arrive within the 1 s budget of SR-5.

    Requirement: SR-5, SR-4.
    """
    rig = Rig(ros, coordinator_params, base_delay_s=30.0)
    rig.send(rig.goal())
    assert ros.wait_for(lambda: len(rig.base.move_goals) == 1, 10.0)
    t_lost = time.monotonic()
    rig.operator.pause()
    assert ros.wait_for(lambda: rig.base.cancel_times, 1.5)
    assert rig.base.cancel_times[0] - t_lost <= 1.0
    assert ros.wait_for(lambda: rig.statuses and rig.statuses[-1].state == 'STOP'
                        and 'operator heartbeat' in rig.statuses[-1].message, 2.0)


def test_task_refused_without_operator_heartbeat(ros, coordinator_params):
    """
    Abort a task with a reason when no operator heartbeat arrives; nothing moves (ADR-008).

    Requirement: SR-5.
    """
    rig = Rig(ros, coordinator_params, operator=False)
    result = ros.wait_future(rig.send(rig.goal()).get_result_async(), 5.0).result
    assert not result.success and 'operator heartbeat' in result.reason
    assert rig.arm.move_goals == [] and rig.base.move_goals == []


def base_only_goal(rig, x=1.0, y=0.5, yaw=0.3, z=0.0):
    """Return an ExecuteTask goal in mode 'base_only': base_link pose on the floor (ADR-015)."""
    goal = rig.goal(x=x, y=y, z=z)
    goal.mode = 'base_only'
    goal.target.pose.orientation.x = 0.0
    goal.target.pose.orientation.z = math.sin(yaw / 2.0)
    goal.target.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


def test_base_only_task_moves_transport_and_base_only(ros, coordinator_params):
    """
    Run transport -> base -> DONE through the mocks; no IK, no reach move (ADR-015).

    Requirement: FR-7, SR-6, ADR-015.
    """
    rig = Rig(ros, coordinator_params)
    result = ros.wait_future(rig.send(base_only_goal(rig)).get_result_async(), 20.0).result
    assert result.success, result.reason
    assert [g.named_pose for g in rig.arm.move_goals] == ['transport']
    assert rig.arm.ik_requests == []
    assert len(rig.base.move_goals) == 1 and rig.base.move_goals[0].frame_id == 'odom'
    states = [s.state for s in rig.statuses]
    assert 'BASE_MOVE' in states and 'ARM_REACH' not in states
    assert math.isfinite(result.position_error_m)


@pytest.mark.parametrize('mode, z, reason', [('fly', 0.0, 'unknown ExecuteTask mode'),
                                             ('base_only', 0.5, 'floor')])
def test_bad_base_only_goal_aborted_with_reason(ros, coordinator_params, mode, z, reason):
    """
    Abort an unknown mode or a base_only target above the floor; no robot goal is sent.

    Requirement: FR-3 (refuse with a reason), ADR-015.
    """
    rig = Rig(ros, coordinator_params)
    goal = base_only_goal(rig, z=z)
    goal.mode = mode
    result = ros.wait_future(rig.send(goal).get_result_async(), 5.0).result
    assert not result.success and reason in result.reason
    assert rig.arm.move_goals == [] and rig.base.move_goals == []
