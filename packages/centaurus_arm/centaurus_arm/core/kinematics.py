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
Serial-chain kinematics of the arm from a URDF: forward kinematics and Jacobian (SD5.2, FR-3).

Owner role: arm motion layer (Lartey).

What it does:
    Builds a KinematicChain from the robot description the arm really runs with (chain_from_urdf:
    joints between arm.base_frame and arm.tip_link, fixed joints merged), and computes the tip
    pose and the geometric Jacobian. GEN3_CHAIN is the Kinova Gen3 7-DOF chain with the joint
    origins of kortex_description (arms/gen3/7dof/urdf/gen3_macro.xacro, the macro the Clearpath
    description also uses), used until a robot description has arrived and in the unit tests.

Called by: core.ik_backend.NumericIkBackend, arm_interface_node (robot description).
Calls: numpy, xml.etree.ElementTree.

Units and frames: metres, radians; poses in the chain's base frame (arm.base_frame); the tool
    axis is the local +z axis of the tip link (CLAUDE.md §4).

Deliberately NOT done here: no collision model (MoveIt, FR-6), no joint limits (core.limits).
"""

from collections.abc import Sequence
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ElementTree

import numpy as np

MOVING_TYPES = ('revolute', 'continuous')


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Return the URDF rotation matrix Rz(yaw) Ry(pitch) Rx(roll).

    Parameters
    ----------
    roll
        Rotation about x [rad].
    pitch
        Rotation about y [rad].
    yaw
        Rotation about z [rad].

    Returns
    -------
    np.ndarray
        3x3 rotation matrix.

    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    """
    Return the 4x4 homogeneous transform of a URDF origin.

    Parameters
    ----------
    xyz
        Translation [m].
    rpy
        Roll, pitch, yaw [rad].

    Returns
    -------
    np.ndarray
        4x4 transform.

    """
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    """
    Return the 4x4 rotation about a unit axis (Rodrigues).

    Parameters
    ----------
    axis
        Unit rotation axis (3,).
    angle
        Rotation angle [rad].

    Returns
    -------
    np.ndarray
        4x4 transform.

    """
    x, y, z = axis
    c, s, v = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    t = np.eye(4)
    t[:3, :3] = [[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
                 [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
                 [z * x * v - y * s, z * y * v + x * s, c + z * z * v]]
    return t


@dataclass(frozen=True)
class KinematicChain:
    """
    A serial chain: per moving joint a fixed origin transform and a rotation axis, then a tip.

    Attributes
    ----------
    joint_names
        Moving joints from base to tip.
    origins
        4x4 transform from the previous joint frame (or the base) to each joint frame.
    axes
        Unit rotation axis of each joint in its own frame.
    tip
        4x4 fixed transform from the last joint frame to the tip link.

    """

    joint_names: tuple[str, ...]
    origins: tuple[np.ndarray, ...]
    axes: tuple[np.ndarray, ...]
    tip: np.ndarray

    def _frames(self, joints: Sequence[float]) -> tuple[list[np.ndarray], np.ndarray]:
        """
        Return the joint frames (after the origin, before the rotation) and the tip frame.

        Parameters
        ----------
        joints
            Joint angles [rad], one per joint.

        Returns
        -------
        tuple[list[np.ndarray], np.ndarray]
            Joint frames and the 4x4 tip pose in the base frame.

        Raises
        ------
        ValueError
            If the number of angles differs from the number of joints.

        """
        if len(joints) != len(self.joint_names):
            raise ValueError(f'expected {len(self.joint_names)} joint angles, got {len(joints)}')
        t = np.eye(4)
        frames = []
        for origin, axis, q in zip(self.origins, self.axes, joints):
            t = t @ origin
            frames.append(t)
            t = t @ _axis_rotation(axis, float(q))
        return frames, t @ self.tip

    def tip_pose(self, joints: Sequence[float]) -> np.ndarray:
        """
        Return the 4x4 tip pose in the base frame.

        Parameters
        ----------
        joints
            Joint angles [rad].

        Returns
        -------
        np.ndarray
            4x4 homogeneous transform base -> tip.

        """
        return self._frames(joints)[1]

    def jacobian(self, joints: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """
        Return the tip pose and the 6xN geometric Jacobian (linear rows first) in the base frame.

        Parameters
        ----------
        joints
            Joint angles [rad].

        Returns
        -------
        tuple[np.ndarray, np.ndarray]
            (4x4 tip pose, 6xN Jacobian).

        """
        frames, tip = self._frames(joints)
        p_tip = tip[:3, 3]
        columns = []
        for frame, axis in zip(frames, self.axes):
            z = frame[:3, :3] @ axis
            columns.append(np.concatenate((np.cross(z, p_tip - frame[:3, 3]), z)))
        return tip, np.array(columns).T


def quaternion_from_matrix(rotation: np.ndarray) -> tuple[float, float, float, float]:
    """
    Return the unit quaternion (x, y, z, w) of a 3x3 rotation matrix, w >= 0.

    Parameters
    ----------
    rotation
        3x3 rotation matrix.

    Returns
    -------
    tuple[float, float, float, float]
        Quaternion (x, y, z, w).

    """
    m = rotation
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = (s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = ((m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s)
    norm = math.sqrt(sum(v * v for v in q))
    q = tuple(float(v / norm) for v in q)
    return q if q[3] >= 0.0 else tuple(-v for v in q)


def chain_from_urdf(urdf_xml: str, base_link: str, tip_link: str) -> KinematicChain:
    """
    Build the chain base_link -> tip_link from a URDF (fixed joints merged into the next origin).

    Parameters
    ----------
    urdf_xml
        Robot description (URDF XML).
    base_link
        Base of the chain (arm.base_frame, e.g. arm_0_base_link).
    tip_link
        Tip of the chain (arm.tip_link, e.g. arm_0_end_effector_link).

    Returns
    -------
    KinematicChain
        The chain; joint order from base to tip.

    Raises
    ------
    ValueError
        If the XML is invalid, a link is missing, tip_link is not below base_link, or a joint
        type other than fixed / revolute / continuous lies on the chain.

    """
    try:
        root = ElementTree.fromstring(urdf_xml)
    except ElementTree.ParseError as error:
        raise ValueError(f'robot description is not valid XML: {error}') from error
    by_child = {}
    for joint in root.findall('joint'):  # top-level joints only (ros2_control repeats names)
        child = joint.find('child')
        if child is not None:
            by_child[child.get('link')] = joint
    path = []
    link = tip_link
    while link != base_link:
        joint = by_child.get(link)
        if joint is None:
            raise ValueError(f"no joint chain from '{base_link}' to '{tip_link}' in the robot "
                             f"description (stopped at '{link}')")
        path.append(joint)
        link = joint.find('parent').get('link')
    path.reverse()
    names, origins, axes = [], [], []
    pending = np.eye(4)
    for joint in path:
        origin = joint.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None
                                  else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None
                                  else '0 0 0').split()]
        pending = pending @ transform(xyz, rpy)
        kind = joint.get('type')
        if kind == 'fixed':
            continue
        if kind not in MOVING_TYPES:
            raise ValueError(f"joint '{joint.get('name')}' has unsupported type '{kind}'")
        axis_el = joint.find('axis')
        axis = np.array([float(v) for v in (axis_el.get('xyz') if axis_el is not None
                                            else '1 0 0').split()])
        names.append(joint.get('name'))
        origins.append(pending)
        axes.append(axis / np.linalg.norm(axis))
        pending = np.eye(4)
    return KinematicChain(tuple(names), tuple(origins), tuple(axes), pending)


# Kinova Gen3 7-DOF, joint origins of kortex_description arms/gen3/7dof/urdf/gen3_macro.xacro
# (base_link -> end_effector_link; every joint rotates about its local +z).
_GEN3_ORIGINS = (
    ((0.0, 0.0, 0.15643), (math.pi, 0.0, 0.0)),
    ((0.0, 0.005375, -0.12838), (math.pi / 2, 0.0, 0.0)),
    ((0.0, -0.21038, -0.006375), (-math.pi / 2, 0.0, 0.0)),
    ((0.0, 0.006375, -0.21038), (math.pi / 2, 0.0, 0.0)),
    ((0.0, -0.20843, -0.006375), (-math.pi / 2, 0.0, 0.0)),
    ((0.0, 0.00017505, -0.10593), (math.pi / 2, 0.0, 0.0)),
    ((0.0, -0.10593, -0.00017505), (-math.pi / 2, 0.0, 0.0)),
)
_GEN3_TIP = ((0.0, 0.0, -0.061525), (math.pi, 0.0, 0.0))  # bracelet_link -> end_effector_link


def gen3_chain(prefix: str = '') -> KinematicChain:
    """
    Return the Kinova Gen3 7-DOF chain base_link -> end_effector_link (kortex_description).

    Parameters
    ----------
    prefix
        Joint name prefix (arm.joint_prefix, e.g. 'arm_0_').

    Returns
    -------
    KinematicChain
        The chain with joints <prefix>joint_1 .. <prefix>joint_7.

    """
    return KinematicChain(
        tuple(f'{prefix}joint_{i}' for i in range(1, 8)),
        tuple(transform(xyz, rpy) for xyz, rpy in _GEN3_ORIGINS),
        tuple(np.array([0.0, 0.0, 1.0]) for _ in _GEN3_ORIGINS),
        transform(*_GEN3_TIP))


GEN3_CHAIN = gen3_chain()
