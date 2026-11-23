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
L1 tests for centaurus_arm.core.urdf_limits (SD5.2, SR-3, ADR-008).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.urdf_limits.
Units and frames: radians.
Deliberately NOT done here: no ROS (the robot_description subscription is in arm_interface).
"""

import math

from centaurus_arm.core.urdf_limits import joint_limits_from_urdf
import pytest


JOINTS = [f'arm_0_joint_{i}' for i in range(1, 8)]
LIMITED = {2: 2.41, 4: 2.66, 6: 2.23}


def gen3_urdf(with_ros2_control: bool = True, j4: float = 2.66) -> str:
    """Return a minimal URDF shaped like the Clearpath Gen3 description."""
    parts = ['<robot name="r100">']
    for i in range(1, 8):
        name = f'arm_0_joint_{i}'
        if i in LIMITED:
            limit = j4 if i == 4 else LIMITED[i]
            parts.append(f'<joint name="{name}" type="revolute"><limit lower="-{limit}" '
                         f'upper="{limit}" effort="39" velocity="1.3963"/></joint>')
        else:
            parts.append(f'<joint name="{name}" type="continuous">'
                         '<limit effort="39" velocity="1.3963"/></joint>')
    if with_ros2_control:  # repeats every joint name WITHOUT limits (the 17 Nov trap)
        parts.append('<ros2_control name="arm" type="system">')
        parts += [f'<joint name="arm_0_joint_{i}"><command_interface name="position"/></joint>'
                  for i in range(1, 8)]
        parts.append('</ros2_control>')
    parts.append('</robot>')
    return ''.join(parts)


def test_reads_limits_and_ignores_the_ros2_control_block():
    """Read 2.41 / 2.66 / 2.23 rad, not the limit-less ros2_control duplicates."""
    lower, upper = joint_limits_from_urdf(gen3_urdf(), JOINTS)
    assert upper[1] == 2.41 and lower[3] == -2.66 and upper[5] == 2.23
    assert lower[0] == -math.inf and upper[2] == math.inf and upper[6] == math.inf


def test_follows_the_description_of_route_a():
    """Return 2.57 rad for joint 4 when the arm runs with kortex_description (Route A)."""
    _, upper = joint_limits_from_urdf(gen3_urdf(j4=2.57), JOINTS)
    assert upper[3] == 2.57


@pytest.mark.parametrize('urdf, joints', [
    ('<robot', JOINTS),
    (gen3_urdf(), ['joint_1'] + JOINTS[1:]),
    ('<robot><joint name="arm_0_joint_1" type="fixed"/></robot>', JOINTS[:1]),
    ('<robot><joint name="arm_0_joint_1" type="revolute"/></robot>', JOINTS[:1]),
    ('<robot><joint name="arm_0_joint_1" type="revolute"><limit lower="1" upper="-1"/>'
     '</joint></robot>', JOINTS[:1]),
])
def test_refuses_unusable_descriptions(urdf, joints):
    """Refuse bad XML, a missing joint, a fixed joint, a missing or inverted limit."""
    with pytest.raises(ValueError):
        joint_limits_from_urdf(urdf, joints)
