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
import pytest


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
    Refuse a 0.0 placeholder for URDF geometry (ridgeback_top_height_m).

    Requirement: FR-3.
    """
    result = validate_config({**valid_params, 'splitter.ridgeback_top_height_m': 0.0}, 'sim')
    assert isinstance(result, Refused) and 'splitter.ridgeback_top_height_m' in result.reason


def test_refuses_too_slow_kinova_link_stop_chain(valid_params):
    """
    Refuse timeouts whose sum would stop the base later than 1 s after a lost Kinova link.

    Requirement: SR-5 (ADR-008): joint-state timeout + ArmStatus age limit + one control period.
    """
    result = validate_config({**valid_params, 'base.arm_status_timeout_s': 1.0}, 'sim')
    assert isinstance(result, Refused)
    assert '1.35 s, must be < 1.0 s' in result.reason and 'SR-5' in result.reason


def test_accepts_default_kinova_link_stop_chain(valid_params):
    """
    Accept the proposed values 0.3 s + 0.5 s + 1 / 20 Hz = 0.85 s.

    Requirement: SR-5 (ADR-008).
    """
    assert validate_config(valid_params, 'sim').ok


@pytest.mark.parametrize('key', ['arm.joint_state_timeout_s', 'base.arm_status_timeout_s',
                                 'base.control_rate_hz'])
def test_refuses_missing_or_zero_stop_chain_value(valid_params, key):
    """
    Refuse a missing or zero value in the stop chain instead of skipping the check.

    Requirement: SR-5 (ADR-008).
    """
    missing = {k: v for k, v in valid_params.items() if k != key}
    assert key in validate_config(missing, 'sim').reason
    assert key in validate_config({**valid_params, key: 0.0}, 'sim').reason


def test_rotation_limit_follows_the_arm_position(valid_params):
    """
    Refuse 0.1 rad/s once the arm sits 0.211 m from the rotation centre; accept 0.089 rad/s.

    Requirement: SR-3 (V1.4: tip of the extended arm <= 0.1 m/s during rotation; translation and
    rotation separate, decided 18 Nov).
    """
    moved = {**valid_params, 'splitter.arm_base_x_m': 0.211}
    result = validate_config(moved, 'sim')
    assert isinstance(result, Refused)
    assert 'tip of the extended arm' in result.reason and '0.090 rad/s' in result.reason
    assert validate_config({**moved, 'base.max_angular_speed_radps': 0.089}, 'sim').ok


def test_rotation_limit_accepts_0_1_rad_s_with_the_arm_on_the_centre(valid_params):
    """
    Accept 0.1 rad/s while the arm position is still 0/0 (radius 0.902 m, tip 0.090 m/s).

    Requirement: SR-3.
    """
    assert validate_config(valid_params, 'sim').ok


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


def test_operator_heartbeat_needs_a_name_and_a_timeout_below_1s(valid_params):
    """
    Refuse a start without the operator heartbeat topic or with a timeout outside (0, 1) s.

    Detection of a lost operator link must fit into the 1 s of SR-5 (ADR-008).

    Requirement: SR-5, FR-2.
    """
    no_name = validate_config({**valid_params, 'centaurus.operator_heartbeat_topic': ''}, 'sim')
    assert isinstance(no_name, Refused) and 'operator_heartbeat_topic' in no_name.reason
    for bad in (1.0, 0.0, float('nan'), None):
        result = validate_config({**valid_params, 'task.operator_heartbeat_timeout_s': bad}, 'sim')
        assert isinstance(result, Refused) and 'operator_heartbeat_timeout_s' in result.reason
    assert validate_config({**valid_params, 'task.operator_heartbeat_timeout_s': 0.5}, 'sim').ok


def test_operator_stop_chain_must_fit_into_1s(valid_params):
    """
    Refuse a start when heartbeat timeout + task_server tick + base control period >= 1 s.

    With a 20 Hz tick and a 20 Hz base control rate, 0.85 s still fits (0.95 s) and 0.95 s does
    not (1.05 s), although each value alone is below 1 s (safety review S8a, ADR-008).

    Requirement: SR-5.
    """
    fits = {**valid_params, 'task.operator_heartbeat_timeout_s': 0.85,
            'base.control_rate_hz': 20.0}
    assert validate_config(fits, 'sim').ok
    too_slow = {**fits, 'task.operator_heartbeat_timeout_s': 0.95}
    result = validate_config(too_slow, 'sim')
    assert isinstance(result, Refused) and 'operator' in result.reason and 'SR-5' in result.reason
    assert '1.05' in result.reason
    slow_base = {**fits, 'base.control_rate_hz': 5.0}  # 0.85 + 0.05 + 0.2 = 1.10 s
    assert isinstance(validate_config(slow_base, 'sim'), Refused)


def test_soft_joint_limits_must_be_seven_ranges_in_degrees(valid_params):
    """
    Refuse malformed arm software joint limits (19 Nov: J2 +-120, J4 +-145, J6 +-120 deg).

    Requirement: SR-3.
    """
    assert validate_config(valid_params, 'sim').ok
    short = validate_config({**valid_params, 'arm.soft_joint_lower_deg': [-120.0] * 6}, 'sim')
    assert isinstance(short, Refused) and 'arm.soft_joint_lower_deg' in short.reason
    missing = dict(valid_params)
    del missing['arm.soft_joint_upper_deg']
    assert isinstance(validate_config(missing, 'sim'), Refused)
    upper = list(valid_params['arm.soft_joint_upper_deg'])
    upper[3] = -150.0  # below the lower limit -145
    crossed = validate_config({**valid_params, 'arm.soft_joint_upper_deg': upper}, 'sim')
    assert isinstance(crossed, Refused) and 'arm joint 4' in crossed.reason
