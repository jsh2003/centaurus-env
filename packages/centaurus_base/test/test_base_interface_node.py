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
L2 TDD node tests: base_interface vs fake odometry, mock arm status, fake e-stop (SD5.3).

Requirements: FR-4 (arrival 10 cm / 5 deg), FR-7 (measured stop pose), FR-8 (cancel stops within
1 s), SR-3 (never above 0.1 m/s), SR-5 (stale odometry / missing heartbeat / e-stop stop within
1 s), SR-6 (no motion unless the arm is in the transport posture).
Runs in-process with centaurus_tests.doubles (RosHarness, FakeOdometry, MockArmServer as the
ArmStatus source, FakeEstop) and a test heartbeat publisher. The node is created inside each test.
written before the implementation (TDD); markers removed 19 Nov.

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_base.base_interface_node,
    centaurus_tests.doubles.
Units and frames: m, rad, m/s, rad/s; wall-clock stop times [s]; goals and results in the
    odometry frame of FakeOdometry ('odom', ADR-007).
Deliberately NOT done here: no robot, no simulator, no launch files (in-process doubles only).
"""

import math
import threading
import time

from centaurus_base.base_interface_node import BaseInterfaceNode
from centaurus_interfaces.action import MoveBase
from centaurus_interfaces.msg import BaseStatus, Heartbeat
from centaurus_tests.doubles.fake_estop import FakeEstop
from centaurus_tests.doubles.fake_odometry import FakeOdometry
from centaurus_tests.doubles.harness import flatten_parameters, unique_prefix
from centaurus_tests.doubles.mock_arm_server import MockArmServer
import pytest
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class Rig:
    """Doubles around one base_interface under test."""

    def __init__(self, ros, base_params, in_transport=True):
        """Start fakes, a 10 Hz heartbeat and the node under test."""
        self.ros = ros
        self.prefix = unique_prefix()
        p = self.prefix
        self.odom = ros.add(FakeOdometry(cmd_vel_topic=f'{p}/cmd_vel', odom_topic=f'{p}/odom',
                                         context=ros.context))
        self.arm = ros.add(MockArmServer(
            move_arm_action=f'{p}/arm/move_arm', compute_arm_goal_service=f'{p}/arm/ik',
            arm_status_topic=f'{p}/arm/status', in_transport_posture=in_transport,
            context=ros.context))
        self.estop = ros.add(FakeEstop(topic=f'{p}/estop', context=ros.context))
        self.helper = ros.make_node('base_test_helper')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._hb_pub = self.helper.create_publisher(Heartbeat, f'{p}/heartbeat', qos)
        self.heartbeat_on = threading.Event()
        self.heartbeat_on.set()
        self._seq = 0
        self.helper.create_timer(0.1, self._beat)
        self.node = ros.add(BaseInterfaceNode(
            context=ros.context, parameter_overrides=flatten_parameters(base_params(p))))
        self.client = ActionClient(self.helper, MoveBase, f'{p}/base/move_base')
        assert self.client.wait_for_server(timeout_sec=5.0)

    def _beat(self):
        """Publish one heartbeat while enabled."""
        if self.heartbeat_on.is_set():
            self._seq += 1
            self._hb_pub.publish(Heartbeat(seq=self._seq))

    def send(self, x, y, yaw, frame_id='odom'):
        """Send a MoveBase goal (default: odometry frame) and return the goal handle."""
        goal = MoveBase.Goal(frame_id=frame_id, x=x, y=y, yaw=yaw)
        handle = self.ros.wait_future(self.client.send_goal_async(goal), 5.0)
        assert handle.accepted
        return handle

    def moving(self):
        """Return True once a non-zero command reached the fake platform."""
        vx, vy, wz = self.odom.last_command()
        return (vx, vy, wz) != (0.0, 0.0, 0.0)


def test_cancel_stops_base_within_1s(ros, base_params):
    """Publish zero velocity within 1 s after the MoveBase goal is cancelled (FR-8)."""
    rig = Rig(ros, base_params)
    handle = rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    t_cancel = time.monotonic()
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert ros.wait_for(lambda: rig.odom.first_zero_command_after(t_cancel) is not None, 1.0)
    assert rig.odom.first_zero_command_after(t_cancel) - t_cancel <= 1.0
    assert rig.odom.last_command() == (0.0, 0.0, 0.0)


def test_reports_arrival_with_measured_stop_pose(ros, base_params):
    """Succeed within 10 cm / 5 deg and return the measured pose as final_x/y/yaw (FR-4, FR-7)."""
    rig = Rig(ros, base_params)
    handle = rig.send(0.3, 0.1, 0.2)
    result = ros.wait_future(handle.get_result_async(), 30.0).result
    assert result.success
    assert math.hypot(result.final_x - 0.3, result.final_y - 0.1) <= 0.10
    assert abs(math.degrees(result.final_yaw - 0.2)) <= 5.0
    assert (result.final_x, result.final_y) == pytest.approx((rig.odom.x, rig.odom.y), abs=0.02)
    assert rig.odom.last_command() == (0.0, 0.0, 0.0)


def test_never_exceeds_speed_limit(ros, base_params):
    """Keep every command at or below 0.1 m/s (norm) and 0.1 rad/s (SR-3)."""
    rig = Rig(ros, base_params)
    handle = rig.send(1.0, 1.0, 1.0)
    time.sleep(2.0)
    ros.wait_future(handle.cancel_goal_async(), 2.0)
    assert rig.odom.twist_log
    for _, vx, vy, wz in rig.odom.twist_log:
        assert math.hypot(vx, vy) <= 0.1 + 1e-9 and abs(wz) <= 0.1 + 1e-9


def test_refuses_to_move_without_transport_posture(ros, base_params):
    """Refuse a goal with a reason and send no motion while the arm is not in transport (SR-6)."""
    rig = Rig(ros, base_params, in_transport=False)
    result = ros.wait_future(rig.send(1.0, 0.0, 0.0).get_result_async(), 5.0).result
    assert not result.success and 'transport' in result.reason
    assert not any((vx, vy, wz) != (0.0, 0.0, 0.0) for _, vx, vy, wz in rig.odom.twist_log)


def test_refuses_goal_in_other_frame(ros, base_params):
    """Refuse a goal that is not in the odometry frame and send no motion (ADR-007, FR-4)."""
    rig = Rig(ros, base_params)
    assert ros.wait_for(lambda: rig.node.latest_pose() is not None, 3.0)
    handle = rig.send(1.0, 0.0, 0.0, frame_id='centaurus_task')
    result = ros.wait_future(handle.get_result_async(), 5.0).result
    assert not result.success
    assert 'centaurus_task' in result.reason and 'odom' in result.reason
    assert not any((vx, vy, wz) != (0.0, 0.0, 0.0) for _, vx, vy, wz in rig.odom.twist_log)


def test_status_reports_odometry_frame(ros, base_params):
    """Publish BaseStatus in the frame of the odometry so task_server can use it (ADR-007)."""
    rig = Rig(ros, base_params)
    statuses = []
    rig.helper.create_subscription(BaseStatus, f'{rig.prefix}/base/status', statuses.append, 10)
    assert ros.wait_for(lambda: statuses and statuses[-1].header.frame_id == 'odom', 3.0)


class OperatorRig(Rig):
    """Rig whose base_interface also watches an operator heartbeat at 10 Hz (SR-5, 2 Dec)."""

    def __init__(self, ros, base_params, beating=True):
        """Start the operator heartbeat (if beating), then the Rig with the topic configured."""
        prefix_holder = {}

        def params(prefix):
            prefix_holder['p'] = prefix
            values = base_params(prefix)
            values['centaurus']['operator_heartbeat_topic'] = f'{prefix}/operator_heartbeat'
            return values
        self.operator_on = threading.Event()
        if beating:
            self.operator_on.set()
        super().__init__(ros, params)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._op_pub = self.helper.create_publisher(
            Heartbeat, f'{prefix_holder["p"]}/operator_heartbeat', qos)
        self._op_seq = 0
        self.helper.create_timer(0.1, self._operator_beat)

    def _operator_beat(self):
        """Publish one operator heartbeat while enabled."""
        if self.operator_on.is_set():
            self._op_seq += 1
            self._op_pub.publish(Heartbeat(seq=self._op_seq))


def test_lost_operator_heartbeat_stops_base_by_itself(ros, base_params):
    """
    Stop within 1 s and abort with an SR-5 reason when the operator heartbeat stops mid-drive.

    Lab 2 Dec, R7a: without this check the base stopped only after task_server's cancel.
    Requirement: SR-5.
    """
    rig = OperatorRig(ros, base_params)
    time.sleep(0.5)
    handle = rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    t_loss = time.monotonic()
    rig.operator_on.clear()
    result = ros.wait_future(handle.get_result_async(), 3.0).result
    zero = rig.odom.first_zero_command_after(t_loss)
    assert zero is not None and zero - t_loss <= 1.0
    assert not result.success and 'operator' in result.reason and 'SR-5' in result.reason


def test_refuses_to_drive_without_operator_heartbeat(ros, base_params):
    """Refuse a goal with an SR-5 reason and send no motion without operator heartbeat (SR-5)."""
    rig = OperatorRig(ros, base_params, beating=False)
    result = ros.wait_future(rig.send(1.0, 0.0, 0.0).get_result_async(), 5.0).result
    assert not result.success and 'SR-5' in result.reason
    assert not any((vx, vy, wz) != (0.0, 0.0, 0.0) for _, vx, vy, wz in rig.odom.twist_log)


def test_stale_odometry_stops_base(ros, base_params):
    """Stop within 1 s and abort with a 'stale' reason when odometry stops (SR-5)."""
    rig = Rig(ros, base_params)
    handle = rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    t_stale = time.monotonic()
    rig.odom.go_stale()
    assert ros.wait_for(lambda: rig.odom.first_zero_command_after(t_stale) is not None, 1.0)
    result = ros.wait_future(handle.get_result_async(), 3.0).result
    assert not result.success and 'stale' in result.reason


def test_missing_heartbeat_stops_base(ros, base_params):
    """Stop within 1 s when the coordinator heartbeat disappears (SR-5 connection loss)."""
    rig = Rig(ros, base_params)
    rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    t_lost = time.monotonic()
    rig.heartbeat_on.clear()
    assert ros.wait_for(lambda: rig.odom.first_zero_command_after(t_lost) is not None, 1.0)


def test_estop_stops_base_and_reports_it(ros, base_params):
    """Stop within 1 s on e-stop and report estop / watchdog_tripped in BaseStatus (SR-5)."""
    rig = Rig(ros, base_params)
    statuses = []
    rig.helper.create_subscription(BaseStatus, f'{rig.prefix}/base/status', statuses.append, 10)
    rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    t_press = time.monotonic()
    rig.estop.press()
    assert ros.wait_for(lambda: rig.odom.first_zero_command_after(t_press) is not None, 1.0)
    assert ros.wait_for(lambda: statuses and statuses[-1].estop
                        and statuses[-1].watchdog_tripped, 2.0)


def _status_after(rig, ros, predicate, timeout_s=3.0):
    """Return True once a BaseStatus matching predicate arrives."""
    statuses = []
    rig.helper.create_subscription(BaseStatus, f'{rig.prefix}/base/status', statuses.append, 10)
    return ros.wait_for(lambda: statuses and predicate(statuses[-1]), timeout_s)


def _reset(rig, ros):
    """Call the base watchdog reset service once and return the response."""
    client = rig.helper.create_client(Trigger, f'{rig.prefix}/base/reset')
    assert client.wait_for_service(timeout_sec=5.0)
    return ros.wait_future(client.call_async(Trigger.Request()), 5.0)


def test_reset_service_clears_latch_after_estop_release(ros, base_params):
    """Clear the latched watchdog through the reset service once the e-stop is released (SR-4)."""
    rig = Rig(ros, base_params)
    rig.estop.press()
    assert _status_after(rig, ros, lambda s: s.watchdog_tripped)
    rig.estop.release()
    time.sleep(0.3)
    assert _status_after(rig, ros, lambda s: s.watchdog_tripped)  # still latched (SR-4)
    response = _reset(rig, ros)
    assert response.success, response.message
    assert _status_after(rig, ros, lambda s: not s.watchdog_tripped)


def test_reset_service_refuses_with_reason_while_estop_pressed(ros, base_params):
    """Refuse the reset and name the cause while an input is still unsafe (SR-5)."""
    rig = Rig(ros, base_params)
    rig.estop.press()
    assert _status_after(rig, ros, lambda s: s.watchdog_tripped)
    response = _reset(rig, ros)
    assert not response.success and 'e-stop' in response.message
    assert _status_after(rig, ros, lambda s: s.watchdog_tripped)


def test_reset_service_refuses_while_goal_active(ros, base_params):
    """Never touch the watchdog while a MoveBase goal runs (SR-5)."""
    rig = Rig(ros, base_params)
    handle = rig.send(5.0, 0.0, 0.0)
    assert ros.wait_for(rig.moving, 3.0)
    response = _reset(rig, ros)
    assert not response.success and 'active' in response.message
    ros.wait_future(handle.cancel_goal_async(), 2.0)
