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
Validate the target YAML before any node moves anything (SD5.1, FR-2, SR-3, DR-2).

Owner role: coordinator (Hof) with bringup (D4).

What it does:
    Checks the merged parameter dict (common.yaml + <target>.yaml + named_poses.yaml) for missing
    or empty names, limits above the hard limits and forbidden topics. Empty names are how
    real.yaml marks 'TODO VERIFY' (CLAUDE.md §2: never invent a name), so a start with target:=real
    is refused until every name was verified on the robot.
    Exception: a name for which '' is a valid value (arm.joint_prefix: the Kortex driver of the
    standalone real arm uses joint_1 .. joint_7 without prefix, 13 Nov) cannot use '' as the
    TODO VERIFY marker. Such a name carries its own boolean flag (VERIFIED_BY_FLAG) instead.

Called by: task_server_node at start-up (and the bringup README tells humans to run it).
Calls: centaurus_coordinator.core.result.

Units: as in common.yaml (m/s, rad/s, s, m, deg).

Deliberately NOT done here: no ROS parameter access (the node passes a flat dict with dotted keys),
    no reachability of the names (only `ros2 topic list` on the robot can verify them).
"""

from collections.abc import Mapping
import math
import operator
from typing import Any

from centaurus_coordinator.core.result import Ok, Refused, Result

REQUIRED_NAMES = (  # dotted keys that must be non-empty strings for every target
    'centaurus.task_frame_id',
    'centaurus.execute_task_action',
    'centaurus.task_status_topic',
    'centaurus.reset_service',
    'centaurus.move_arm_action',
    'centaurus.compute_arm_goal_service',
    'centaurus.arm_status_topic',
    'centaurus.move_base_action',
    'centaurus.base_status_topic',
    'centaurus.base_reset_service',
    'centaurus.heartbeat_topic',
    'centaurus.operator_heartbeat_topic',
    'arm.trajectory_action',
    'arm.joint_states_topic',
    'arm.base_frame',
    'arm.robot_description_topic',
    'base.cmd_vel_topic',
    'base.odom_topic',
)
REQUIRED_ON_REAL = ('base.estop_topic',)  # safety inputs that may be empty only in sim
# Names for which '' is a valid value, so '' cannot mean TODO VERIFY. The value must be a string
# (empty allowed); the flag must be present and exactly True for every target, whatever the value.
VERIFIED_BY_FLAG = {'arm.joint_prefix': 'arm.joint_prefix_verified'}
HARD_LIMITS = {  # dotted key -> (comparison, hard value); SR-3 (control rate: SR-5)
    'base.max_linear_speed_mps': ('<=', 0.1),
    'base.max_angular_speed_radps': ('<=', 0.1),
    'arm.min_move_duration_s': ('>=', 8.0),
    # base commands must arrive within the wheel controller's reference_timeout (0.1 s, Test #4)
    'base.control_rate_hz': ('>=', 20.0),
}
# SR-5 stop chain for a lost Kinova link (ADR-008): arm_interface goes silent after
# arm.joint_state_timeout_s, base_interface stops after base.arm_status_timeout_s without
# ArmStatus, in its next control cycle. The sum must stay below the 1 s of SR-5.
ARM_LINK_STOP_CHAIN = ('arm.joint_state_timeout_s', 'base.arm_status_timeout_s')
ARM_LINK_STOP_BUDGET_S = 1.0
# SR-5 lost operator link (ADR-008): task_server stops after task.operator_heartbeat_timeout_s
# without an operator heartbeat; detection alone must stay below the 1 s budget.
OPERATOR_TIMEOUT_KEY = 'task.operator_heartbeat_timeout_s'
OPERATOR_STOP_BUDGET_S = 1.0
# Rate of the task_server timer that ticks the runner (and so evaluates the operator heartbeat).
# Single source: task_server_node uses this constant, so the budget rule and the node always agree.
TASK_SERVER_TICK_HZ = 20.0
# SR-3 (Specification V1.4): during rotation the tip of the fully extended arm moves at most
# 0.1 m/s. Rotation and translation limits apply separately (decided 18 Nov): only the rotation
# is checked here.
TIP_SPEED_LIMIT_MPS = 0.1
ROTATION_TIP_KEYS = ('base.max_angular_speed_radps', 'splitter.arm_base_x_m',
                     'splitter.arm_base_y_m', 'splitter.reach_m')
POSITIVE_GEOMETRY = (  # geometry from the URDF: 0.0 in common.yaml is a TODO VERIFY placeholder
    'splitter.ridgeback_top_height_m',
)
# platform/cmd_vel is the twist_mux OUTPUT: publishing there bypasses the mux and the stop logic
FORBIDDEN_SUFFIXES = {'base.cmd_vel_topic': 'platform/cmd_vel'}
# twist_mux inputs shared with other publishers (sim 12 Nov: Nav2 collision_monitor and
# docking_server write to <ns>/cmd_vel, input 'external', priority 1). Centaurus uses its own input
# <ns>/centaurus/cmd_vel (ADR-006); a cmd_vel_topic whose name after the robot namespace is one of
# these is refused.
SHARED_TWIST_MUX_INPUTS = {'base.cmd_vel_topic': ('cmd_vel',)}
# Software joint limits of the arm (decided 19 Nov from the Kortex Web App): 7 values each, in
# degrees, +-inf for a continuous joint. arm_interface checks them against the robot description.
SOFT_JOINT_LIMIT_KEYS = ('arm.soft_joint_lower_deg', 'arm.soft_joint_upper_deg')
ARM_JOINT_COUNT = 7
TARGETS = ('sim', 'real')
_COMPARE = {'<=': operator.le, '>=': operator.ge}


def validate_config(params: Mapping[str, Any], target: str) -> Result:
    """
    Validate a merged, flat parameter dict.

    Parameters
    ----------
    params
        Dotted key -> value, e.g. {'base.max_linear_speed_mps': 0.1, ...}.
    target
        'sim' or 'real'.

    Returns
    -------
        Ok(params) or Refused listing EVERY problem, one per line, e.g.
        "arm.trajectory_action is empty (TODO VERIFY on the lab machine)" or
        "base.max_linear_speed_mps = 0.15 violates <= 0.1 (SR-3)".

    """
    problems: list[str] = []
    if target not in TARGETS:
        problems.append(f"unknown target '{target}' (expected one of {', '.join(TARGETS)})")
    where = 'on the lab machine' if target == 'real' else 'on the VM'

    required = REQUIRED_NAMES + (REQUIRED_ON_REAL if target == 'real' else ())
    for key in required:
        value = params.get(key)
        if key not in params:
            problems.append(f'{key} is missing (TODO VERIFY {where})')
        elif not isinstance(value, str):
            problems.append(f'{key} = {value!r} is not a name (string)')
        elif not value.strip():
            problems.append(f'{key} is empty (TODO VERIFY {where})')

    for key, flag in VERIFIED_BY_FLAG.items():
        if not isinstance(params.get(key), str):
            problems.append(f'{key} is missing or not a string (TODO VERIFY {where})')
        if params.get(flag) is not True:
            problems.append(f'{key} not verified: set {flag} (TODO VERIFY {where})')

    for key, (op, hard) in HARD_LIMITS.items():
        value = params.get(key)
        if not _is_number(value):
            problems.append(f'{key} = {value!r} is missing or not a number (SR-3)')
        elif not _COMPARE[op](value, hard):  # NaN fails every comparison -> refused
            problems.append(f'{key} = {value} violates {op} {hard} (SR-3)')

    for key, suffix in FORBIDDEN_SUFFIXES.items():
        value = params.get(key)
        if isinstance(value, str):
            name = value.rstrip('/')
            if name == suffix or name.endswith('/' + suffix):
                problems.append(f'{key} = {value} ends in {suffix}: the twist_mux output bypasses '
                                'the mux and its stop logic (SR-5)')

    problems.extend(_arm_link_stop_chain_problems(params))
    problems.extend(_operator_link_problems(params))
    problems.extend(_rotation_tip_problems(params))
    problems.extend(_soft_joint_limit_problems(params))

    for key in POSITIVE_GEOMETRY:
        value = params.get(key)
        if not _is_number(value):
            problems.append(f'{key} = {value!r} is missing or not a number (TODO VERIFY: URDF)')
        elif not value > 0.0:
            problems.append(f'{key} = {value} is a placeholder, must be > 0 (TODO VERIFY: URDF)')

    for key, shared in SHARED_TWIST_MUX_INPUTS.items():
        value = params.get(key)
        if isinstance(value, str) and _strip_namespace(value) in shared:
            problems.append(f'{key} = {value} is a twist_mux input shared with Nav2; use the own '
                            'input <ns>/centaurus/cmd_vel (ADR-006)')

    if problems:
        return Refused('\n'.join(problems))
    return Ok(params)


def _soft_joint_limit_problems(params: Mapping[str, Any]) -> list[str]:
    """
    Check the arm software joint limits: 7 numbers each, lower < upper per joint (SR-3, 19 Nov).

    Parameters
    ----------
    params
        Flat parameter dict.

    Returns
    -------
    list[str]
        One problem per malformed list or per joint without a range; empty otherwise.

    """
    lists = {}
    for key in SOFT_JOINT_LIMIT_KEYS:
        value = params.get(key)
        if (not isinstance(value, (list, tuple)) or len(value) != ARM_JOINT_COUNT
                or not all(_is_number(v) and not math.isnan(v) for v in value)):
            return [f'{key} = {value!r} must be {ARM_JOINT_COUNT} numbers in degrees '
                    '(.inf for a continuous joint) (SR-3 joint limits)']
        lists[key] = value
    lower, upper = (lists[key] for key in SOFT_JOINT_LIMIT_KEYS)
    return [f'arm joint {i}: software limits [{lo}, {hi}] deg are not a range (SR-3)'
            for i, (lo, hi) in enumerate(zip(lower, upper), start=1) if not lo < hi]


def _operator_link_problems(params: Mapping[str, Any]) -> list[str]:
    """
    Check the stop chain of a lost operator link fits into OPERATOR_STOP_BUDGET_S (SR-5, ADR-008).

    Chain (safety review S8a): the heartbeat timeout of task_server, at most one task_server tick
    until the runner sees it, at most one base control period until base_interface sends zero:
    timeout + 1 / TASK_SERVER_TICK_HZ + 1 / base.control_rate_hz < 1 s.

    Parameters
    ----------
    params
        Flat parameter dict.

    Returns
    -------
    list[str]
        One problem per missing or non-positive value, or one for an exceeded budget.

    """
    timeout = params.get(OPERATOR_TIMEOUT_KEY)
    rate = params.get('base.control_rate_hz')
    problems = []
    if not _is_number(timeout) or not timeout > 0.0:  # NaN fails > 0 -> refused
        problems.append(f'{OPERATOR_TIMEOUT_KEY} = {timeout!r} is missing or not > 0 '
                        '(SR-5 operator stop chain, ADR-008)')
    if not _is_number(rate) or not rate > 0.0:
        problems.append(f'base.control_rate_hz = {rate!r} is missing or not > 0 '
                        '(SR-5 operator stop chain, ADR-008)')
    if problems:
        return problems
    chain_s = timeout + 1.0 / TASK_SERVER_TICK_HZ + 1.0 / rate
    if not chain_s < OPERATOR_STOP_BUDGET_S:
        return [f'{OPERATOR_TIMEOUT_KEY} + 1 / task_server tick ({TASK_SERVER_TICK_HZ:.0f} Hz) + '
                f'1 / base.control_rate_hz = {chain_s:.2f} s, must be < '
                f'{OPERATOR_STOP_BUDGET_S:.1f} s: a lost operator link would not stop the base in '
                'time (SR-5, ADR-008 S8a)']
    return []


def _arm_link_stop_chain_problems(params: Mapping[str, Any]) -> list[str]:
    """
    Check that a lost Kinova link stops the base within ARM_LINK_STOP_BUDGET_S (SR-5, ADR-008).

    Parameters
    ----------
    params
        Flat parameter dict.

    Returns
    -------
    list[str]
        One problem per missing / non-positive value, or one for an exceeded budget.

    """
    problems = []
    values = {}
    for key in ARM_LINK_STOP_CHAIN + ('base.control_rate_hz',):
        value = params.get(key)
        if not _is_number(value) or not value > 0.0:  # NaN fails > 0 -> refused
            problems.append(f'{key} = {value!r} is missing or not > 0 (SR-5 stop chain, ADR-008)')
        else:
            values[key] = float(value)
    if problems:
        return problems
    control_period_s = 1.0 / values['base.control_rate_hz']
    chain_s = sum(values[key] for key in ARM_LINK_STOP_CHAIN) + control_period_s
    if not chain_s < ARM_LINK_STOP_BUDGET_S:
        problems.append(
            f'arm.joint_state_timeout_s + base.arm_status_timeout_s + 1 / base.control_rate_hz = '
            f'{chain_s:.2f} s, must be < {ARM_LINK_STOP_BUDGET_S:.1f} s: a lost Kinova link would '
            'not stop the base in time (SR-5, ADR-008)')
    return problems


def _rotation_tip_problems(params: Mapping[str, Any]) -> list[str]:
    """
    Check that base rotation alone keeps the extended arm tip at <= 0.1 m/s (SR-3, V1.4).

    Radius = horizontal distance from the rotation centre to the arm axis + arm reach.

    Parameters
    ----------
    params
        Flat parameter dict.

    Returns
    -------
    list[str]
        One problem per missing value, or one for a too fast rotation (naming the allowed value).

    """
    values = {}
    for key in ROTATION_TIP_KEYS:
        value = params.get(key)
        if not _is_number(value) or not math.isfinite(value):
            return [f'{key} = {value!r} is missing or not a number (SR-3 rotation limit)']
        values[key] = float(value)
    radius_m = math.hypot(values['splitter.arm_base_x_m'],
                          values['splitter.arm_base_y_m']) + values['splitter.reach_m']
    omega = values['base.max_angular_speed_radps']
    if not radius_m > 0.0:
        return [f'arm radius {radius_m} m is not positive (SR-3 rotation limit)']
    tip_mps = omega * radius_m
    if tip_mps > TIP_SPEED_LIMIT_MPS + 1e-9:
        return [f'base.max_angular_speed_radps = {omega} rad/s moves the tip of the extended arm '
                f'at {tip_mps:.3f} m/s (radius {radius_m:.3f} m) > {TIP_SPEED_LIMIT_MPS} m/s; '
                f'use <= {TIP_SPEED_LIMIT_MPS / radius_m:.3f} rad/s (SR-3)']
    return []


def _is_number(value: Any) -> bool:
    """
    Return True for int / float values (bool is not a number here).

    Parameters
    ----------
    value
        Parameter value.

    Returns
    -------
    bool
        True if value is an int or float and not a bool.

    """
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _strip_namespace(topic: str) -> str:
    """
    Remove a leading '/<robot namespace>/' from a topic name.

    Parameters
    ----------
    topic
        Topic name, e.g. '/r100_0000/centaurus/cmd_vel' or 'cmd_vel'.

    Returns
    -------
    str
        The name after the namespace, e.g. 'centaurus/cmd_vel'; a name with one segment unchanged.

    """
    parts = [part for part in topic.split('/') if part]
    if topic.startswith('/') and len(parts) > 1:
        parts = parts[1:]
    return '/'.join(parts)


def flatten(nested: Mapping[str, Any], prefix: str = '') -> dict[str, Any]:
    """
    Flatten a nested YAML dict into dotted keys ({'a': {'b': 1}} -> {'a.b': 1}).

    Parameters
    ----------
    nested
        Nested mapping as loaded from YAML.
    prefix
        Dotted prefix used for recursion; leave empty.

    Returns
    -------
    dict[str, Any]
        Flat dict with dotted keys, e.g. {'base.odom_topic': ...}.

    """
    flat: dict[str, Any] = {}
    for key, value in nested.items():
        dotted = f'{prefix}.{key}' if prefix else str(key)
        if isinstance(value, Mapping):
            flat.update(flatten(value, dotted))
        else:
            flat[dotted] = value
    return flat
