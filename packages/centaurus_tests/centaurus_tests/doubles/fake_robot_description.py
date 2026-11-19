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
L2 test double: robot description of a Kinova Gen3 7-DOF (SD5.2 tests, SR-3, FR-3).

Replaces:
    robot_state_publisher's robot description topic (sim /r100_0000/robot_description,
    std_msgs/msg/String, RELIABLE + TRANSIENT_LOCAL).
Can simulate:
    The Clearpath Gen3 URDF limits (J2 +-2.41, J4 +-2.66, J6 +-2.23 rad, joints 1/3/5/7 continuous)
    or any other limits, with the kortex_description joint origins, so arm_interface reads its
    joint limits and kinematic chain the same way as from the real description.

Called by:
    centaurus_arm/test/test_arm_interface_node.py, centaurus_arm/test/test_kinematics.py.
Calls:
    Nothing outside this process.

Node interfaces (name is a parameter):
    Publisher  <topic>  std_msgs/msg/String, QoS RELIABLE + TRANSIENT_LOCAL, depth 1 (once)

Deliberately NOT done here:
    No meshes, inertias or the Ridgeback links: only the arm chain arm base -> end effector.

Owner role: verification (Rico).
Units and frames: metres, radians.
"""

import math

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

CLEARPATH_LOWER = (-math.inf, -2.41, -math.inf, -2.66, -math.inf, -2.23, -math.inf)
CLEARPATH_UPPER = (math.inf, 2.41, math.inf, 2.66, math.inf, 2.23, math.inf)
# kortex_description arms/gen3/7dof/urdf/gen3_macro.xacro: (xyz, rpy) of joint_1 .. joint_7
_ORIGINS = (
    ('0 0 0.15643', '3.14159265359 0 0'),
    ('0 0.005375 -0.12838', '1.57079632679 0 0'),
    ('0 -0.21038 -0.006375', '-1.57079632679 0 0'),
    ('0 0.006375 -0.21038', '1.57079632679 0 0'),
    ('0 -0.20843 -0.006375', '-1.57079632679 0 0'),
    ('0 0.00017505 -0.10593', '1.57079632679 0 0'),
    ('0 -0.10593 -0.00017505', '-1.57079632679 0 0'),
)
_LINKS = ('base_link', 'shoulder_link', 'half_arm_1_link', 'half_arm_2_link', 'forearm_link',
          'spherical_wrist_1_link', 'spherical_wrist_2_link', 'bracelet_link')


def gen3_urdf(prefix: str = 'arm_0_', lower=CLEARPATH_LOWER, upper=CLEARPATH_UPPER) -> str:
    """
    Return a URDF of the Gen3 7-DOF chain <prefix>base_link -> <prefix>end_effector_link.

    Parameters
    ----------
    prefix
        Link and joint prefix (arm.joint_prefix).
    lower
        Lower position limits [rad]; -inf = continuous joint.
    upper
        Upper position limits [rad]; +inf = continuous joint.

    Returns
    -------
    str
        URDF XML.

    """
    parts = ['<?xml version="1.0"?>', '<robot name="gen3_test">']
    parts += [f'  <link name="{prefix}{name}"/>' for name in _LINKS + ('end_effector_link',)]
    for i, ((xyz, rpy), lo, hi) in enumerate(zip(_ORIGINS, lower, upper), start=1):
        continuous = math.isinf(lo) and math.isinf(hi)
        kind = 'continuous' if continuous else 'revolute'
        limit = ('<limit effort="39" velocity="1.39"/>' if continuous else
                 f'<limit lower="{lo}" upper="{hi}" effort="39" velocity="1.39"/>')
        parts.append(
            f'  <joint name="{prefix}joint_{i}" type="{kind}">'
            f'<parent link="{prefix}{_LINKS[i - 1]}"/><child link="{prefix}{_LINKS[i]}"/>'
            f'<origin xyz="{xyz}" rpy="{rpy}"/><axis xyz="0 0 1"/>{limit}</joint>')
    parts.append(f'  <joint name="{prefix}end_effector" type="fixed">'
                 f'<parent link="{prefix}bracelet_link"/>'
                 f'<child link="{prefix}end_effector_link"/>'
                 '<origin xyz="0 0 -0.061525" rpy="3.14159265359 0 0"/></joint>')
    parts.append('</robot>')
    return '\n'.join(parts)


class FakeRobotDescription(Node):
    """Publish a URDF once on a latched (TRANSIENT_LOCAL) topic."""

    def __init__(self, *, topic: str, urdf: str | None = None, **node_kwargs) -> None:
        """
        Create the latched publisher and publish the URDF.

        Parameters
        ----------
        topic
            Robot description topic name.
        urdf
            URDF XML; None = gen3_urdf() with the Clearpath limits.
        **node_kwargs
            Passed to rclpy Node (context, namespace).

        """
        super().__init__('fake_robot_description', **node_kwargs)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, topic, qos)
        self.urdf = urdf if urdf is not None else gen3_urdf()
        self._pub.publish(String(data=self.urdf))
