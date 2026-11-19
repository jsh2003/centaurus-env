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
Joint limits from the robot description the arm runs with (SD5.2, SR-3, SR-6, ADR-008).

Owner role: arm motion layer (Lartey).

What it does:
    Reads the position limits of the arm joints from the URDF published on
    arm.robot_description_topic, so arm_interface always checks against the description of the
    route the arm was started with: Route B and the sim use the Clearpath URDF (joint 4
    +-2.66 rad), Route A the kortex_description URDF (joint 4 +-2.57 rad). No limit is copied
    into a YAML file.
    Only TOP-LEVEL <joint> elements count: the <ros2_control> block repeats every joint name
    without <limit>, and reading it would silently replace the real limits (found 17 Nov).

Called by: arm_interface_node (robot description subscription), tests.
Calls: xml.etree.ElementTree (standard library).

Units: radians. Continuous joints -> (-inf, +inf).

Deliberately NOT done here: no software limits (core.limits.soft_limits_from_deg), no velocity
    limits.
"""

from collections.abc import Sequence
import math
import xml.etree.ElementTree as ElementTree


def joint_limits_from_urdf(urdf_xml: str, joint_names: Sequence[str]
                           ) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """
    Return (lower, upper) position limits [rad] for the given joints, in the given order.

    Parameters
    ----------
    urdf_xml
        Robot description (URDF XML) as published by robot_state_publisher.
    joint_names
        Arm joint names, e.g. arm_0_joint_1 .. arm_0_joint_7.

    Returns
    -------
    tuple[tuple[float, ...], tuple[float, ...]]
        Lower and upper limits; continuous joints get -inf / +inf.

    Raises
    ------
    ValueError
        If the XML cannot be parsed, a joint is missing, has an unsupported type, or a limited
        joint has no finite lower < upper.

    """
    try:
        robot = ElementTree.fromstring(urdf_xml)
    except ElementTree.ParseError as error:
        raise ValueError(f'robot description is not valid XML: {error}') from error
    joints = {j.get('name'): j for j in robot.findall('joint')}  # top level only
    lower, upper = [], []
    for name in joint_names:
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f"joint '{name}' not in the robot description")
        kind = joint.get('type')
        if kind == 'continuous':
            lower.append(-math.inf)
            upper.append(math.inf)
            continue
        if kind not in ('revolute', 'prismatic'):
            raise ValueError(f"joint '{name}' has type '{kind}', expected revolute or continuous")
        limit = joint.find('limit')
        try:
            lo, hi = float(limit.get('lower')), float(limit.get('upper'))
        except (AttributeError, TypeError, ValueError) as error:
            raise ValueError(f"joint '{name}' has no numeric <limit lower upper>") from error
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError(f"joint '{name}' limits [{lo}, {hi}] are not a finite range")
        lower.append(lo)
        upper.append(hi)
    return tuple(lower), tuple(upper)
