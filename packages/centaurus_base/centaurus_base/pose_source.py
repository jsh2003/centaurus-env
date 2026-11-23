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
Seam 1 — PoseSource: where is the base? (SD5.3, FR-4, FR-7).

Owner role: base motion layer (SD5.3).

What it does:
    Abstract interface every pose provider implements, plus the first implementation
    OdometryPoseSource, which reads <base.odom_topic> (platform/odom/filtered: EKF of wheel
    odometry + IMU, decision in CLAUDE.md §6). If the sim-to-real gap measurement shows too much
    drift, a corrected or external source replaces it behind this interface — base_interface and
    task_server only see PoseSource (constructor injection).

Called by: base_interface_node (control loop, BaseStatus, MoveBase result = measured stop pose).
Calls: ROS subscription (OdometryPoseSource only), centaurus_base.core.geometry.

Node interfaces of OdometryPoseSource:
    Subscription  base.odom_topic  nav_msgs/msg/Odometry, QoS reliable, depth 10
                  (sim /r100_0000/platform/odom/filtered, real /r100_0135/platform/odom/filtered)

Frames and units: pose in the odometry frame of the message header [m, rad]; stamp_s is the
    RECEIVE time on the node's monotonic clock (used by the watchdog), not the header stamp.

Deliberately NOT done here: no task-frame conversion (task_server fixes the task frame and sends
    MoveBase goals in the frame of these poses, ADR-007), no
    filtering or slip correction (future implementation behind the same interface).
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass
import threading
import time

from centaurus_base.core.geometry import Pose2D, yaw_from_quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node


@dataclass(frozen=True)
class TimedPose:
    """
    A pose sample with its receive time.

    Attributes
    ----------
    pose
        Base pose [m, rad] in frame_id.
    stamp_s
        Receive time [s] on the node's monotonic clock.
    frame_id
        Frame of the pose (odometry frame).

    """

    pose: Pose2D
    stamp_s: float
    frame_id: str


class PoseSource(ABC):
    """Interface of every base pose provider."""

    @abstractmethod
    def latest(self) -> TimedPose | None:
        """
        Return the newest pose sample, or None if no sample arrived yet.

        Returns
        -------
        TimedPose | None
            Newest TimedPose, or None if no sample arrived yet.

        """


class OdometryPoseSource(PoseSource):
    """PoseSource reading nav_msgs/Odometry from base.odom_topic."""

    def __init__(self, node: Node, topic: str, now_s=None, callback_group=None) -> None:
        """
        Subscribe to the odometry topic.

        Parameters
        ----------
        node
            Owning node (base_interface).
        topic
            Odometry topic name (base.odom_topic).
        now_s
            Callable returning the monotonic time [s]; default time.monotonic.
        callback_group
            Callback group of the subscription (None = the node's default group).

        """
        self._node = node
        self._topic = topic
        self._now_s = now_s if now_s is not None else time.monotonic
        self._lock = threading.Lock()
        self._latest: TimedPose | None = None
        self._subscription = node.create_subscription(Odometry, topic, self._on_odometry, 10,
                                                      callback_group=callback_group)

    def _on_odometry(self, msg: Odometry) -> None:
        """
        Convert the message to a TimedPose and store it (thread-safe).

        Parameters
        ----------
        msg
            Received message.

        """
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        p = msg.pose.pose.position
        sample = TimedPose(Pose2D(float(p.x), float(p.y), yaw), float(self._now_s()),
                           msg.header.frame_id)
        with self._lock:
            self._latest = sample

    def latest(self) -> TimedPose | None:
        """
        Return the newest stored sample or None.

        Returns
        -------
        TimedPose | None
            Newest TimedPose, or None if no sample arrived yet.

        """
        with self._lock:
            return self._latest
