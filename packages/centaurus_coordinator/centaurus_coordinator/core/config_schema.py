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
from typing import Any

from centaurus_coordinator.core.result import Result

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
    'centaurus.heartbeat_topic',
    'arm.trajectory_action',
    'arm.joint_states_topic',
    'arm.base_frame',
    'base.cmd_vel_topic',
    'base.odom_topic',
)
REQUIRED_ON_REAL = ('base.estop_topic',)  # safety inputs that may be empty only in sim
# Names for which '' is a valid value, so '' cannot mean TODO VERIFY. The value must be a string
# (empty allowed); the flag must be present and exactly True for every target, whatever the value.
VERIFIED_BY_FLAG = {'arm.joint_prefix': 'arm.joint_prefix_verified'}
HARD_LIMITS = {  # dotted key -> (comparison, hard value); SR-3
    'base.max_linear_speed_mps': ('<=', 0.1),
    'base.max_angular_speed_radps': ('<=', 0.1),
    'arm.min_move_duration_s': ('>=', 8.0),
}
POSITIVE_GEOMETRY = (  # geometry from the URDF: 0.0 in common.yaml is a TODO VERIFY placeholder
    'splitter.ridgeback_top_height_m',
    'splitter.front_tip_offset_m',
)
# platform/cmd_vel is the twist_mux OUTPUT: publishing there bypasses the mux and the stop logic
FORBIDDEN_SUFFIXES = {'base.cmd_vel_topic': 'platform/cmd_vel'}
# twist_mux inputs shared with other publishers (sim 12 Nov: Nav2 collision_monitor and
# docking_server write to <ns>/cmd_vel, input 'external', priority 1). Centaurus uses its own input
# <ns>/centaurus/cmd_vel (ADR-006); a cmd_vel_topic whose name after the robot namespace is one of
# these is refused.
SHARED_TWIST_MUX_INPUTS = {'base.cmd_vel_topic': ('cmd_vel',)}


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
    # TODO(SD5.1): 1. refuse unknown target (not 'sim' / 'real')
    # TODO(SD5.1): 2. every REQUIRED_NAMES key present and a non-empty string; on real also
    #              REQUIRED_ON_REAL; message for empty values mentions TODO VERIFY
    # TODO(SD5.1): 2b. VERIFIED_BY_FLAG: value present and a string ('' allowed); flag present
    #              and `is True` (a missing flag or a string 'true' is refused), otherwise
    #              "arm.joint_prefix not verified: set arm.joint_prefix_verified (TODO VERIFY on
    #              the lab machine)"
    # TODO(SD5.1): 3. every HARD_LIMITS key present, numeric, and satisfies the comparison
    # TODO(SD5.1): 4. FORBIDDEN_SUFFIXES: refuse values ending in the suffix
    # TODO(SD5.1): 5. POSITIVE_GEOMETRY: refuse values <= 0 ('placeholder, TODO VERIFY: URDF')
    # TODO(SD5.1): 6. SHARED_TWIST_MUX_INPUTS: strip the leading '/<robot namespace>/' and refuse
    #                 if
    #              the rest is a shared input, e.g. '/r100_0000/cmd_vel' (reason names ADR-006)
    # TODO(SD5.1): 7. collect all problems; Refused('\n'.join(problems)) or Ok(params)
    raise NotImplementedError('SD5.1: validate_config')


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
    # TODO(SD5.1): 1. recurse into Mapping values, join keys with '.'
    raise NotImplementedError('SD5.1: flatten')
