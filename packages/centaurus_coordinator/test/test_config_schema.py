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
L1 TDD tests for centaurus_coordinator.core.config_schema (SD5.1, FR-2, SR-3).

TDD: written before the implementation (red); the xfail markers were removed once
validate_config and flatten were implemented (green, 17 Nov 2026).

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.config_schema.
Units and frames: as in the YAML files (m/s, rad/s, s, m).
Deliberately NOT done here: no ROS (L1).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

from centaurus_coordinator.core.config_schema import flatten, validate_config
from centaurus_coordinator.core.result import Ok, Refused


def test_valid_sim_config_accepted(valid_params):
    """
    Accept a complete sim configuration (e-stop topic may be empty in sim).

    Requirement: FR-2.
    """
    assert validate_config(valid_params, 'sim') == Ok(valid_params)


def test_real_refuses_unverified_names(valid_params):
    """
    Refuse target real while names are empty (TODO VERIFY), naming each key.

    Requirement: FR-2.
    """
    params = {**valid_params, 'arm.trajectory_action': '', 'arm.joint_prefix_verified': False}
    result = validate_config(params, 'real')
    assert isinstance(result, Refused)
    assert 'arm.trajectory_action' in result.reason and 'arm.joint_prefix' in result.reason
    assert 'base.estop_topic' in result.reason
    assert 'TODO VERIFY' in result.reason


def test_empty_joint_prefix_accepted_when_verified(valid_params):
    """
    Accept joint_prefix '' when arm.joint_prefix_verified is true (real Kortex arm, no prefix).

    '' is a valid prefix, not the TODO VERIFY marker; the flag carries the verification.

    Requirement: FR-2.
    """
    params = {**valid_params, 'arm.joint_prefix': '', 'arm.joint_prefix_verified': True,
              'base.estop_topic': '/r100_0135/platform/emergency_stop'}
    assert validate_config(params, 'real') == Ok(params)


def test_unverified_joint_prefix_refused_whatever_its_value(valid_params):
    """
    Refuse joint_prefix while the flag is false, missing or not a bool, also when non-empty.

    A prefix guessed from the sim ('arm_0_') must not pass on the real robot unverified.

    Requirement: FR-2.
    """
    unverified = {**valid_params, 'arm.joint_prefix_verified': False}
    missing = {k: v for k, v in valid_params.items() if k != 'arm.joint_prefix_verified'}
    text = {**valid_params, 'arm.joint_prefix_verified': 'true'}
    for params in (unverified, missing, text):
        result = validate_config(params, 'sim')
        assert isinstance(result, Refused) and 'arm.joint_prefix' in result.reason


def test_refuses_speed_above_hard_limit(valid_params):
    """Refuse base.max_linear_speed_mps = 0.15 (SR-3)."""
    result = validate_config({**valid_params, 'base.max_linear_speed_mps': 0.15}, 'sim')
    assert isinstance(result, Refused) and 'SR-3' in result.reason


def test_refuses_short_arm_duration(valid_params):
    """Refuse arm.min_move_duration_s below 8 s (SR-3); exactly 8 s is fine."""
    assert isinstance(validate_config({**valid_params, 'arm.min_move_duration_s': 7.5}, 'sim'),
                      Refused)
    assert validate_config({**valid_params, 'arm.min_move_duration_s': 8.0}, 'sim').ok


def test_refuses_platform_cmd_vel(valid_params):
    """
    Refuse a cmd_vel topic that bypasses twist_mux (.../platform/cmd_vel).

    Requirement: SR-5 (stop chain through twist_mux).
    """
    params = {**valid_params, 'base.cmd_vel_topic': '/r100_0135/platform/cmd_vel'}
    result = validate_config(params, 'real')
    assert isinstance(result, Refused) and 'platform/cmd_vel' in result.reason


def test_refuses_shared_external_cmd_vel(valid_params):
    """
    Refuse the twist_mux input shared with Nav2 (<ns>/cmd_vel); accept <ns>/centaurus/cmd_vel.

    Requirement: SR-5 (own twist_mux input, ADR-006).
    """
    shared = validate_config({**valid_params, 'base.cmd_vel_topic': '/r100_0000/cmd_vel'}, 'sim')
    assert isinstance(shared, Refused) and 'ADR-006' in shared.reason
    own = {**valid_params, 'base.cmd_vel_topic': '/r100_0000/centaurus/cmd_vel'}
    assert validate_config(own, 'sim').ok


def test_refuses_placeholder_geometry(valid_params):
    """
    Refuse 0.0 placeholders for URDF geometry (ridgeback_top_height_m, front_tip_offset_m).

    Requirement: FR-3.
    """
    result = validate_config({**valid_params, 'splitter.front_tip_offset_m': 0.0}, 'sim')
    assert isinstance(result, Refused) and 'splitter.front_tip_offset_m' in result.reason


def test_refuses_unknown_target(valid_params):
    """
    Refuse targets other than sim and real.

    Requirement: FR-2.
    """
    assert isinstance(validate_config(valid_params, 'hardware'), Refused)


def test_lists_every_problem(valid_params):
    """
    Report all problems at once, one per line.

    Requirement: FR-2.
    """
    params = {**valid_params, 'base.odom_topic': '', 'base.max_angular_speed_radps': 0.5}
    result = validate_config(params, 'sim')
    assert len(result.reason.splitlines()) >= 2


def test_flatten_nested_yaml():
    """
    Flatten nested YAML sections into dotted keys.

    Requirement: FR-2.
    """
    assert flatten({'base': {'odom_topic': '/odom', 'limits': {'v': 0.1}}}) == {
        'base.odom_topic': '/odom', 'base.limits.v': 0.1}


def test_refuses_nan_bool_and_relative_shared_input(valid_params):
    """
    Refuse NaN and bool limits (never silently accepted) and a relative shared cmd_vel input.

    Requirement: SR-3, SR-5 (ADR-006).
    """
    nan = validate_config({**valid_params, 'base.max_linear_speed_mps': float('nan')}, 'sim')
    assert isinstance(nan, Refused) and 'base.max_linear_speed_mps' in nan.reason
    flag = validate_config({**valid_params, 'arm.min_move_duration_s': True}, 'sim')
    assert isinstance(flag, Refused) and 'arm.min_move_duration_s' in flag.reason
    relative = validate_config({**valid_params, 'base.cmd_vel_topic': 'cmd_vel'}, 'sim')
    assert isinstance(relative, Refused) and 'ADR-006' in relative.reason
