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
L1 tests for centaurus_arm.core.kinematics and the numeric FK (SD5.2, FR-3).

Written with the implementation (19 Nov): the numeric IK chain comes from the robot description.
Called by: pytest (colcon test). Calls: centaurus_arm.core.kinematics, ik_backend,
    centaurus_tests.doubles.fake_robot_description (URDF text only, no ROS).
Owner role: arm motion layer (Lartey); reviewed by verification (Rico).
Units and frames: metres, radians; arm base frame.
"""

import math

from centaurus_arm.core.ik_backend import IkRequest, NumericIkBackend
from centaurus_arm.core.kinematics import chain_from_urdf, gen3_chain, quaternion_from_matrix
from centaurus_tests.doubles.fake_robot_description import gen3_urdf
import numpy as np
import pytest

POSES = ([0.0] * 7, [0.3, -0.5, 3.0, -2.2, 0.4, 1.0, -1.2], [1.0, 0.8, -1.0, 1.5, -2.0, -0.9, 2.5])


@pytest.mark.parametrize('joints', POSES)
def test_chain_from_urdf_matches_the_gen3_chain(joints):
    """Give the same tip pose from the URDF chain as from the built-in kortex values."""
    from_urdf = chain_from_urdf(gen3_urdf('arm_0_'), 'arm_0_base_link', 'arm_0_end_effector_link')
    assert from_urdf.joint_names == tuple(f'arm_0_joint_{i}' for i in range(1, 8))
    assert np.allclose(from_urdf.tip_pose(joints), gen3_chain('arm_0_').tip_pose(joints),
                       atol=1e-9)


def test_zero_pose_points_the_tool_up_above_the_base():
    """Put the tool flange 1.1873 m above the base and the tool axis up at all-zero joints."""
    pose = gen3_chain().tip_pose([0.0] * 7)
    assert pose[:3, 3] == pytest.approx((0.0, -0.0246, 1.1873), abs=1e-3)
    assert pose[:3, 2] == pytest.approx((0.0, 0.0, 1.0), abs=1e-6)


def test_chain_from_urdf_refuses_a_missing_link():
    """Raise ValueError naming the links when the tip is not below the base."""
    with pytest.raises(ValueError, match='no joint chain'):
        chain_from_urdf(gen3_urdf(), 'arm_0_base_link', 'tool_frame')


def test_jacobian_matches_finite_differences():
    """Match the geometric Jacobian's linear rows with a finite difference of the FK."""
    chain = gen3_chain()
    q = np.array(POSES[1])
    _, jac = chain.jacobian(q)
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = 1e-6
        numeric = (chain.tip_pose(q + dq)[:3, 3] - chain.tip_pose(q - dq)[:3, 3]) / 2e-6
        assert numeric == pytest.approx(jac[:3, i], abs=1e-6)


def test_quaternion_round_trip():
    """Return a unit quaternion whose z column equals the tool axis."""
    pose = gen3_chain().tip_pose(POSES[2])
    x, y, z, w = quaternion_from_matrix(pose[:3, :3])
    assert math.isclose(x * x + y * y + z * z + w * w, 1.0, abs_tol=1e-9)
    axis = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    assert axis == pytest.approx(tuple(pose[:3, 2]), abs=1e-9)


def test_numeric_ik_uses_the_software_limits_and_the_seed():
    """Keep J4 inside +-145 deg once set and stay near the seed on continuous joints (ADR-011)."""
    inf = math.inf
    backend = NumericIkBackend(0.902, [-inf, -2.41, -inf, -2.66, -inf, -2.23, -inf],
                               [inf, 2.41, inf, 2.66, inf, 2.23, inf])
    soft = math.radians(145.0)
    backend.set_joint_limits([-inf, -2.09, -inf, -soft, -inf, -2.09, -inf],
                             [inf, 2.09, inf, soft, inf, 2.09, inf])
    seed = (0.0, 0.3, 6.0, -1.8, 0.0, 1.0, 0.0)
    result = backend.solve(IkRequest((0.5, 0.1, 0.25), (0.0, 0.0, -1.0), seed))
    assert result.ok
    assert abs(result.value[3]) <= soft + 1e-9
    assert abs(result.value[2] - seed[2]) <= math.pi + 1e-9
    position, axis = backend.forward_kinematics(result.value)
    assert math.dist(position, (0.5, 0.1, 0.25)) <= 0.001


def test_end_effector_pose_from_the_chain():
    """Return Ok((position, quaternion)) and refuse a wrong joint count."""
    backend = NumericIkBackend(0.902, [-math.inf] * 7, [math.inf] * 7)
    pose = backend.end_effector_pose([0.0] * 7)
    assert pose.ok and pose.value[0] == pytest.approx((0.0, -0.0246, 1.1873), abs=1e-3)
    assert not backend.end_effector_pose([0.0] * 6).ok


def test_numeric_ik_skips_a_half_turn_solution():
    """Return a solution without a near half turn of a continuous joint from the seed (ADR-011)."""
    inf = math.inf
    backend = NumericIkBackend(0.902, [-inf, -2.41, -inf, -2.66, -inf, -2.23, -inf],
                               [inf, 2.41, inf, 2.66, inf, 2.23, inf])
    backend.set_joint_limits([-inf, -2.09, -inf, -2.53, -inf, -2.09, -inf],
                             [inf, 2.09, inf, 2.53, inf, 2.09, inf])
    backend.set_half_turn_margin(0.1)
    seed = (0.0, 0.3, 3.0, -1.8, 0.0, 1.0, 0.0)
    result = backend.solve(IkRequest((0.5, 0.1, 0.25), (0.0, 0.0, -1.0), seed))
    assert result.ok
    for i in (0, 2, 4, 6):
        assert abs(math.remainder(result.value[i] - seed[i], 2 * math.pi)) <= math.pi - 0.1
