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
Operator-side ROS client shared by all scenario scripts (SD5.6, VR-1, VR-2, O-4).

Owner role: verification (Rico) with the module owners.

What it does:
    * Reads every interface name from the installed bringup configuration (common.yaml, then
      <target>.yaml, then named_poses.yaml): no name is written in a scenario script.
    * Acts as the operator: sends ExecuteTask / MoveArm / MoveBase goals, cancels them, calls the
      reset service, and records TaskStatus, ArmStatus and BaseStatus with their monotonic receive
      times. Publishes the operator heartbeat (SR-5, ADR-008) only where
      tests.publish_operator_heartbeat is true (sim). On the robot the operator_heartbeat node on
      the laptop must stay the ONLY source: a script running on the robot would otherwise keep
      task_server fed when the laptop drops (2 Dec 2026, ADR-015).
    * Never leaves STOP by itself on the robot: return_to() refuses while a reset is required
      (SR-4); only the sim resets automatically between trials.
    * In the sim, reads the Gazebo ground truth (tests.ground_truth_topic, bridged by
      centaurus_sim.launch.py): the world pose of the robot model, of base_link and of the
      end-effector point (arm_0_bracelet_link + the fixed bracelet -> end-effector transform of
      the robot description). Never odometry (CLAUDE.md §6, O-4).

Called by: centaurus_tests/scenarios/test_*.py, centaurus_tests/sysid/record_profiles.py.
Calls: rclpy, PyYAML, numpy.

Deliberately NOT done here: no pass/fail decision (the scenario decides), no robot names in code.

Units and frames: m, rad, s. World = Gazebo world frame; task frame per ADR-013.
"""

from collections.abc import Callable
import math
import os
import threading
import time
from typing import Any
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
from centaurus_interfaces.action import ExecuteTask, MoveArm, MoveBase
from centaurus_interfaces.msg import ArmStatus, BaseStatus, Heartbeat, TaskStatus
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

BASE_ONLY_MODE = 'base_only'  # ExecuteTask.mode: arm to transport, base to a pose (ADR-015)
HEARTBEAT_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


def load_config(target: str) -> dict[str, Any]:
    """
    Return the merged bringup parameters as {dotted key: value} for the target.

    Parameters
    ----------
    target
        'sim' or 'real'.

    Returns
    -------
    dict[str, Any]
        common.yaml, then <target>.yaml, then named_poses.yaml (later files win).

    """
    config_dir = os.path.join(get_package_share_directory('centaurus_bringup'), 'config')
    merged: dict[str, Any] = {}
    for name in ('common.yaml', f'{target}.yaml', 'named_poses.yaml'):
        with open(os.path.join(config_dir, name)) as handle:
            params = yaml.safe_load(handle)['/**']['ros__parameters']
        merged.update(_flatten(params))
    return merged


def _flatten(nested: dict, prefix: str = '') -> dict[str, Any]:
    """
    Flatten {'a': {'b': 1}} into {'a.b': 1}.

    Parameters
    ----------
    nested
        Nested mapping.
    prefix
        Dotted prefix for the recursion.

    Returns
    -------
    dict[str, Any]
        Flat mapping.

    """
    flat: dict[str, Any] = {}
    for key, value in nested.items():
        dotted = f'{prefix}.{key}' if prefix else str(key)
        if isinstance(value, dict):
            flat.update(_flatten(value, dotted))
        else:
            flat[dotted] = value
    return flat


def matrix(translation, quaternion) -> np.ndarray:
    """
    Return the 4x4 transform of a translation and a quaternion (x, y, z, w).

    Parameters
    ----------
    translation
        (x, y, z) [m].
    quaternion
        (x, y, z, w).

    Returns
    -------
    np.ndarray
        4x4 homogeneous transform.

    """
    x, y, z, w = quaternion
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    t[:3, 3] = translation
    return t


def yaw_of(transform: np.ndarray) -> float:
    """
    Return the heading [rad] of the x axis of a transform in the XY plane.

    Parameters
    ----------
    transform
        4x4 transform.

    Returns
    -------
    float
        atan2 of the rotated x axis.

    """
    return math.atan2(transform[1, 0], transform[0, 0])


def fixed_transform(urdf_xml: str, parent: str, child: str) -> np.ndarray:
    """
    Return the transform parent -> child along FIXED joints of a URDF.

    Parameters
    ----------
    urdf_xml
        Robot description.
    parent
        Parent link (e.g. arm_0_bracelet_link).
    child
        Child link (e.g. arm_0_end_effector_link).

    Returns
    -------
    np.ndarray
        4x4 transform.

    Raises
    ------
    ValueError
        If the links are not connected by fixed joints only.

    """
    by_child = {j.find('child').get('link'): j for j in ElementTree.fromstring(urdf_xml)
                .findall('joint') if j.find('child') is not None}
    t = np.eye(4)
    link = child
    while link != parent:
        joint = by_child.get(link)
        if joint is None or joint.get('type') != 'fixed':
            raise ValueError(f'{child} is not fixed to {parent} in the robot description')
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        r, p, yw = (float(v) for v in origin.get('rpy', '0 0 0').split())
        rot = np.eye(4)
        cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                                  math.cos(yw), math.sin(yw))
        rot[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                       [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                       [-sp, cp * sr, cp * cr]]
        rot[:3, 3] = xyz
        t = rot @ t
        link = joint.find('parent').get('link')
    return t


class ScenarioClient(Node):
    """The operator: action clients, status recorder, heartbeat and ground truth."""

    def __init__(self, target: str, **node_kwargs) -> None:
        """
        Create all clients and subscriptions from the bringup configuration.

        Parameters
        ----------
        target
            'sim' or 'real'.
        **node_kwargs
            Passed to rclpy Node.

        """
        super().__init__('centaurus_scenario', **node_kwargs)
        self.target = target
        self.cfg = load_config(target)
        c = self.cfg
        self.lock = threading.Lock()
        self.task_status: list[tuple[float, TaskStatus]] = []
        self.arm_status: list[tuple[float, ArmStatus]] = []
        self.base_status: list[tuple[float, BaseStatus]] = []
        self.joints: tuple[float, ...] | None = None
        self.heartbeat_on = threading.Event()
        self.heartbeat_on.set()
        self._seq = 0
        self.execute = ActionClient(self, ExecuteTask, c['centaurus.execute_task_action'])
        self.move_arm = ActionClient(self, MoveArm, c['centaurus.move_arm_action'])
        self.move_base = ActionClient(self, MoveBase, c['centaurus.move_base_action'])
        self.reset_client = self.create_client(Trigger, c['centaurus.reset_service'])
        self.create_subscription(TaskStatus, c['centaurus.task_status_topic'],
                                 lambda m: self._record(self.task_status, m), 10)
        self.create_subscription(ArmStatus, c['centaurus.arm_status_topic'],
                                 lambda m: self._record(self.arm_status, m), 10)
        self.create_subscription(BaseStatus, c['centaurus.base_status_topic'],
                                 lambda m: self._record(self.base_status, m), 10)
        prefix = c['arm.joint_prefix']
        self.joint_names = tuple(f'{prefix}joint_{i}' for i in range(1, 8))
        self.create_subscription(JointState, c['arm.joint_states_topic'], self._on_joints, 10)
        self.publishes_operator_heartbeat = bool(c['tests.publish_operator_heartbeat'])
        if self.publishes_operator_heartbeat:
            self._hb = self.create_publisher(Heartbeat, c['centaurus.operator_heartbeat_topic'],
                                             HEARTBEAT_QOS)
            self.create_timer(1.0 / float(c['task.heartbeat_rate_hz']), self._beat)
        else:
            self.get_logger().warn(
                'operator heartbeat NOT published by this script (tests.publish_operator_heartbeat'
                ' false, SR-5): keep operator_heartbeat running on the operator laptop')
        self._truth: dict[str, np.ndarray] = {}
        self._truth_rx = 0.0
        self._bracelet_to_tip: np.ndarray | None = None
        truth_topic = c.get('tests.ground_truth_topic', '')
        if truth_topic:
            self.create_subscription(TFMessage, truth_topic, self._on_truth, 10)
            self.create_subscription(String, c['arm.robot_description_topic'],
                                     self._on_description, LATCHED_QOS)
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

    # ---- recording -------------------------------------------------------------------------
    def _record(self, store: list, msg) -> None:
        """Append (monotonic time, msg) to a status list."""
        with self.lock:
            store.append((time.monotonic(), msg))
            if len(store) > 20000:
                del store[:10000]

    def _on_joints(self, msg: JointState) -> None:
        """Keep the latest 7 arm joints (messages without all 7 are ignored)."""
        values = dict(zip(msg.name, msg.position))
        if all(name in values for name in self.joint_names):
            self.joints = tuple(float(values[n]) for n in self.joint_names)

    def _beat(self) -> None:
        """Publish one operator heartbeat while enabled (SR-5)."""
        if self.heartbeat_on.is_set():
            self._seq += 1
            msg = Heartbeat(seq=self._seq)
            msg.header.stamp = self.get_clock().now().to_msg()
            self._hb.publish(msg)

    def _on_truth(self, msg: TFMessage) -> None:
        """Store the Gazebo poses by child frame name (model in world, links in model)."""
        poses = {}
        for tf in msg.transforms:
            t, q = tf.transform.translation, tf.transform.rotation
            poses[tf.child_frame_id] = matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        with self.lock:
            self._truth.update(poses)
            self._truth_rx = time.monotonic()

    def _on_description(self, msg: String) -> None:
        """Read the fixed bracelet -> end-effector transform from the robot description."""
        prefix = self.cfg['arm.joint_prefix']
        try:
            self._bracelet_to_tip = fixed_transform(msg.data, f'{prefix}bracelet_link',
                                                    self.cfg['arm.tip_link'])
        except ValueError as error:
            self.get_logger().error(f'ground truth: {error}')

    # ---- ground truth ----------------------------------------------------------------------
    def truth(self, timeout_s: float = 5.0) -> dict[str, np.ndarray]:
        """
        Return fresh Gazebo world poses: 'model', 'base_link' and 'tip' (end-effector point).

        Parameters
        ----------
        timeout_s
            Wait for a ground-truth message newer than now.

        Returns
        -------
        dict[str, np.ndarray]
            4x4 world transforms.

        Raises
        ------
        TimeoutError
            Without ground truth (not the sim, or the bridge is not running).

        """
        asked = time.monotonic()
        model_name = self.cfg['tests.ground_truth_model']
        prefix = self.cfg['arm.joint_prefix']
        deadline = asked + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                fresh = self._truth_rx > asked and self._bracelet_to_tip is not None
                poses = dict(self._truth)
            if fresh and model_name in poses:
                model = poses[model_name]
                # ros_gz_bridge writes Gazebo's scoped '<model>::<link>' as '<model>/<link>'
                base = model @ poses[f'{model_name}/base_link']
                bracelet = model @ poses[f'{model_name}/{prefix}bracelet_link']
                return {'model': model, 'base_link': base,
                        'tip': bracelet @ self._bracelet_to_tip}
            time.sleep(0.05)
        raise TimeoutError('no Gazebo ground truth (tests.ground_truth_topic) received')

    # ---- actions ---------------------------------------------------------------------------
    def wait_servers(self, timeout_s: float = 30.0) -> None:
        """
        Wait for the three action servers and the reset service.

        Parameters
        ----------
        timeout_s
            Wait limit per server [s].

        Raises
        ------
        TimeoutError
            If one does not appear.

        """
        for name, client in (('execute_task', self.execute), ('move_arm', self.move_arm),
                             ('move_base', self.move_base)):
            if not client.wait_for_server(timeout_sec=timeout_s):
                raise TimeoutError(f'{name} action server not available')
        if not self.reset_client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError('reset service not available')

    def send(self, client: ActionClient, goal, timeout_s: float = 10.0,
             feedback: Callable | None = None):
        """
        Send a goal and return its goal handle (accepted or not).

        Parameters
        ----------
        client
            Action client.
        goal
            Goal message.
        timeout_s
            Wait limit for the acceptance [s].
        feedback
            Optional feedback callback.

        Returns
        -------
            ClientGoalHandle.

        Raises
        ------
        TimeoutError
            If the server does not answer.

        """
        return self.wait(client.send_goal_async(goal, feedback_callback=feedback), timeout_s)

    @staticmethod
    def wait(future, timeout_s: float):
        """
        Wait for an rclpy future (spun by the background executor).

        Parameters
        ----------
        future
            rclpy Future.
        timeout_s
            Wait limit [s].

        Returns
        -------
            future.result().

        Raises
        ------
        TimeoutError
            If the future is not done in time.

        """
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            raise TimeoutError(f'no answer within {timeout_s} s')
        return future.result()

    def result(self, handle, timeout_s: float):
        """
        Wait for the result of an accepted goal and return the result message.

        Parameters
        ----------
        handle
            Accepted ClientGoalHandle.
        timeout_s
            Wait limit [s].

        Returns
        -------
            The action result message.

        """
        return self.wait(handle.get_result_async(), timeout_s).result

    def move_arm_to(self, named_pose: str = '', joints=None, duration_s: float = 8.0,
                    timeout_s: float = 60.0):
        """
        Run one MoveArm goal and return (accepted, result).

        Parameters
        ----------
        named_pose
            Named pose or ''.
        joints
            7 joint angles [rad] when named_pose is ''.
        duration_s
            Requested duration [s].
        timeout_s
            Wait limit [s].

        Returns
        -------
        tuple
            (accepted: bool, MoveArm.Result or None).

        """
        goal = MoveArm.Goal(named_pose=named_pose, duration_s=float(duration_s))
        if joints is not None:
            goal.joint_positions = [float(v) for v in joints]
        handle = self.send(self.move_arm, goal)
        if not handle.accepted:
            return False, None
        return True, self.result(handle, timeout_s)

    def move_arm_two_steps(self, named_pose: str, duration_s: float = 8.0,
                           timeout_s: float = 60.0):
        """
        Move to a named pose; split the move in two when a continuous joint would turn ~pi.

        ADR-011 refuses a near half turn ("move in two steps"). The sim starts with J3 = 0 while
        the named poses use Kinova's J3 = pi (the real arm starts in Retract), so the first move
        of a sim session needs the intermediate step: the turning joints go half way first
        (positive direction), all other joints stay.

        Parameters
        ----------
        named_pose
            Named pose from named_poses.yaml.
        duration_s
            Duration of each move [s].
        timeout_s
            Wait limit per move [s].

        Returns
        -------
        tuple
            (accepted, result) of the last move.

        """
        accepted, result = self.move_arm_to(named_pose, duration_s=duration_s,
                                            timeout_s=timeout_s)
        if not (accepted and result is not None and not result.success
                and 'ADR-011' in result.reason and self.joints is not None):
            return accepted, result
        goal = self.cfg[f'arm.named_poses.{named_pose}']
        step = list(self.joints)
        for i in (0, 2, 4, 6):  # continuous joints 1, 3, 5, 7
            turn = math.remainder(goal[i] - step[i], 2.0 * math.pi)
            if abs(turn) > math.pi / 2:
                step[i] += math.copysign(abs(turn) / 2.0, turn if abs(turn) < 3.0 else 1.0)
        self.get_logger().info(f'{named_pose}: half turn refused, moving via {step}')
        accepted, result = self.move_arm_to(joints=step, duration_s=duration_s,
                                            timeout_s=timeout_s)
        if not (accepted and result is not None and result.success):
            return accepted, result
        return self.move_arm_to(named_pose, duration_s=duration_s, timeout_s=timeout_s)

    def base_pose(self, timeout_s: float = 5.0):
        """
        Return (frame_id, x, y, yaw) of the newest BaseStatus (odometry frame, ADR-007).

        Parameters
        ----------
        timeout_s
            Wait limit for a first BaseStatus [s].

        Returns
        -------
        tuple
            (frame_id, x [m], y [m], yaw [rad]).

        Raises
        ------
        TimeoutError
            Without BaseStatus.

        """
        if not self.wait_until(lambda: self.latest(self.base_status) is not None, timeout_s):
            raise TimeoutError('no BaseStatus received')
        msg = self.latest(self.base_status)[1]
        return msg.header.frame_id, msg.x, msg.y, msg.yaw

    def drive_base(self, frame_id: str, x: float, y: float, yaw: float,
                   timeout_s: float = 300.0):
        """
        Run one MoveBase goal in the odometry frame and return (accepted, result).

        Parameters
        ----------
        frame_id
            Odometry frame (BaseStatus.header.frame_id).
        x
            Goal x [m].
        y
            Goal y [m].
        yaw
            Goal heading [rad].
        timeout_s
            Wait limit [s].

        Returns
        -------
        tuple
            (accepted: bool, MoveBase.Result or None).

        """
        handle = self.send(self.move_base, MoveBase.Goal(frame_id=frame_id, x=float(x),
                                                         y=float(y), yaw=float(yaw)))
        if not handle.accepted:
            return False, None
        return True, self.result(handle, timeout_s)

    def return_to(self, start, timeout_s: float = 300.0) -> str:
        """
        Bring the robot back to a start pose between trials: one ExecuteTask base_only goal.

        Not part of a trial; it only keeps every trial starting from the same place. Since
        2 Dec it goes through task_server (drive_back, ADR-015) instead of sending MoveArm and
        MoveBase itself, so a crashed script or a lost laptop stops the base (SR-5).

        Parameters
        ----------
        start
            (frame_id, x, y, yaw) from base_pose() at the beginning of the run.
        timeout_s
            Wait limit per move [s].

        Returns
        -------
        str
            '' on success, else the reason.

        """
        latest = self.latest(self.task_status)
        if latest is not None and latest[1].reset_required:
            if not self.auto_reset_allowed():
                return (f'reset required after STOP ({latest[1].message!r}): this script does '
                        'not reset the robot by itself (SR-4); the operator checks the robot, '
                        'calls /centaurus/reset and starts the run again')
            self.get_logger().info(f'sim: automatic reset after STOP ({latest[1].message!r})')
            self.reset()
        reason = self.drive_back(start, timeout_s)
        if reason and 'ADR-011' in reason and self.target == 'sim':
            # sim only: the first arm move of a session needs the ADR-011 intermediate step (the
            # sim arm spawns with J3 = 0); task_server's transport move refuses the half turn
            self.get_logger().info('sim: transport refused (ADR-011), intermediate step first')
            accepted, result = self.move_arm_two_steps('transport', 8.0, timeout_s)
            if not (accepted and result is not None and result.success):
                return f"arm to transport: {result.reason if result else 'rejected'}"
            time.sleep(0.5)  # one ArmStatus with the transport flag before the task (SR-6)
            reason = self.drive_back(start, timeout_s)
        return reason

    def drive_back(self, start, timeout_s: float = 300.0) -> str:
        """
        Drive back to a start pose with an ExecuteTask base_only goal through task_server.

        task_server folds the arm to transport, waits for the SR-6 interlock, drives the base and
        keeps its stop chain (operator heartbeat, watchdogs, cancel, manual reset) for the whole
        return (ADR-015). Nothing is sent to MoveArm / MoveBase directly.

        Parameters
        ----------
        start
            (frame_id, x, y, yaw) of base_pose() (odometry frame).
        timeout_s
            Wait limit for the result [s].

        Returns
        -------
        str
            '' on success, else the reason.

        """
        frame_id, x, y, yaw = self.base_pose()
        if frame_id != start[0]:
            return f"odometry frame changed from '{start[0]}' to '{frame_id}': start pose lost"
        gx, gy, gyaw = relative_pose((x, y, yaw), start[1:])
        goal = ExecuteTask.Goal()
        goal.mode = BASE_ONLY_MODE
        goal.target.header.frame_id = self.cfg['centaurus.task_frame_id']
        position, orientation = goal.target.pose.position, goal.target.pose.orientation
        position.x, position.y, position.z = float(gx), float(gy), 0.0  # base goal on the floor
        orientation.x, orientation.y = 0.0, 0.0  # heading = rotation about z only
        orientation.z, orientation.w = math.sin(gyaw / 2.0), math.cos(gyaw / 2.0)
        handle = self.send(self.execute, goal)
        if not handle.accepted:
            return 'back to start: ExecuteTask rejected (task_server busy or reset required)'
        result = self.result(handle, timeout_s)
        return '' if result.success else f'back to start: {result.reason}'

    def auto_reset_allowed(self) -> bool:
        """
        Return True only in the Digital Twin: scripts may leave STOP by themselves there.

        On the robot SR-4 asks that nothing moves after a stop until an operator restarts. A
        script started by the operator may still call reset() right after a cancel it made
        itself (test_cancel checks the reset), but never to continue after a stop it did not
        cause.

        Returns
        -------
        bool
            True for target 'sim'.

        """
        return self.target == 'sim'

    def reset(self, timeout_s: float = 10.0) -> bool:
        """
        Call the operator reset service (SR-4) and return its success flag.

        Parameters
        ----------
        timeout_s
            Wait limit [s].

        Returns
        -------
        bool
            Trigger response success.

        """
        return bool(self.wait(self.reset_client.call_async(Trigger.Request()), timeout_s).success)

    def latest(self, store: list):
        """
        Return the newest (time, msg) of a status list, or None.

        Parameters
        ----------
        store
            One of task_status, arm_status, base_status.

        Returns
        -------
            (monotonic time, message) or None.

        """
        with self.lock:
            return store[-1] if store else None

    def wait_until(self, condition: Callable[[], bool], timeout_s: float,
                   period_s: float = 0.05) -> bool:
        """
        Poll condition until it holds or the timeout passes.

        Parameters
        ----------
        condition
            Callable returning bool.
        timeout_s
            Wait limit [s].
        period_s
            Poll period [s].

        Returns
        -------
        bool
            True if the condition held in time.

        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if condition():
                return True
            time.sleep(period_s)
        return condition()

    def close(self) -> None:
        """Stop the executor, join its thread, destroy the node and shut rclpy down."""
        self.heartbeat_on.clear()
        self._executor.shutdown(timeout_sec=2.0)
        self._spin.join(timeout=5.0)
        self.destroy_node()
        rclpy.try_shutdown()  # before interpreter exit: a live DDS thread aborts the process


def relative_pose(origin, pose) -> tuple[float, float, float]:
    """
    Return pose (x, y, yaw) expressed in the frame of origin (both in the same planar frame).

    Same formula as centaurus_coordinator.core.task_frame.odom_to_task (not imported: that
    package test-depends on centaurus_tests).

    Parameters
    ----------
    origin
        (x, y, yaw) of the new frame's origin [m, rad].
    pose
        (x, y, yaw) to convert [m, rad].

    Returns
    -------
    tuple[float, float, float]
        (x, y, yaw) in the frame of origin, yaw wrapped to [-pi, pi].

    """
    ox, oy, oyaw = (float(v) for v in origin)
    px, py, pyaw = (float(v) for v in pose)
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = px - ox, py - oy
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(pyaw - oyaw, 2.0 * math.pi)


def task_frame_from(base_world: np.ndarray) -> np.ndarray:
    """
    Return the task frame (ADR-013) in the world: floor below base_link, heading of base_link.

    Parameters
    ----------
    base_world
        4x4 world pose of base_link at the task start (Gazebo).

    Returns
    -------
    np.ndarray
        4x4 world transform of the task frame (z = 0 on the floor, x along the base heading).

    """
    yaw = yaw_of(base_world)
    frame = np.eye(4)
    frame[:3, :3] = [[math.cos(yaw), -math.sin(yaw), 0.0], [math.sin(yaw), math.cos(yaw), 0.0],
                     [0.0, 0.0, 1.0]]
    frame[0, 3], frame[1, 3] = base_world[0, 3], base_world[1, 3]
    return frame


def tool_axis_angles_deg(axis) -> tuple[float, float]:
    """
    Return (angle to the XY plane, heading in the XY plane) of a tool axis [deg] (VR-2, §6).

    Parameters
    ----------
    axis
        Unit vector (x, y, z) in the task frame.

    Returns
    -------
    tuple[float, float]
        (elevation, heading) [deg]; heading is NaN for a vertical axis.

    """
    x, y, z = (float(v) for v in axis)
    elevation = math.degrees(math.asin(max(-1.0, min(1.0, z))))
    horizontal = math.hypot(x, y)
    heading = math.degrees(math.atan2(y, x)) if horizontal > 1e-6 else math.nan
    return elevation, heading


def quaternion_for_axis(axis) -> tuple[float, float, float, float]:
    """
    Return a quaternion (x, y, z, w) whose local +z is the given unit axis (shortest rotation).

    Parameters
    ----------
    axis
        Desired tool axis (x, y, z), unit vector.

    Returns
    -------
    tuple[float, float, float, float]
        Unit quaternion.

    """
    a = np.array(axis, dtype=float)
    a /= np.linalg.norm(a)
    z = np.array([0.0, 0.0, 1.0])
    dot = float(np.dot(z, a))
    if dot < -1.0 + 1e-9:  # straight down: half turn about x
        return (1.0, 0.0, 0.0, 0.0)
    cross = np.cross(z, a)
    q = np.array([cross[0], cross[1], cross[2], 1.0 + dot])
    q /= np.linalg.norm(q)
    return tuple(float(v) for v in q)


def git_commit() -> str:
    """
    Return the short commit of the repository of this file, or 'unknown'.

    Returns
    -------
    str
        Commit hash.

    """
    import subprocess
    here = os.path.dirname(os.path.realpath(__file__))
    done = subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
                          capture_output=True, text=True)
    return done.stdout.strip() or 'unknown'


def start(target: str) -> ScenarioClient:
    """
    Initialise rclpy (if needed) and return a ScenarioClient whose servers are available.

    Parameters
    ----------
    target
        'sim' or 'real'.

    Returns
    -------
    ScenarioClient
        Ready client.

    """
    if not rclpy.ok():
        rclpy.init()
    client = ScenarioClient(target)
    client.wait_servers()
    return client
