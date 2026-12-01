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
Configuration of the RViz digital shadow and its checks, without ROS imports (D4, AP-S1).

What it does:
    ShadowConfig holds the `shadow` section of common.yaml + <target>.yaml (FR-2: the same launch
    for sim and real, only the YAML differs). config_errors() lists EVERY problem, one line each,
    so the launch and the node refuse to start with a clear message. rviz_errors() checks that a
    RViz file uses only names of the YAML and contains no tool that publishes.

Safety rules (the shadow is read-only, data flows robot -> RViz only):
    - An empty name is the TODO VERIFY marker (CLAUDE.md §2: never invent a name) and is refused.
    - Outputs must be absolute, outside every robot namespace (/r100_<digits>) and outside
      /centaurus, not an input (no relay loop) and not the global /tf or /tf_static (every TF
      user on domain 0 reads those without opting in).
    - RViz gets an explicit tool list without publishing tools; its tool topics are remapped
      below `rviz_tool_namespace`, so even a tool added by hand cannot reach a robot.

Called by: launch/shadow.launch.py, centaurus_bringup.tf_shadow_relay, tests.
Calls: Python standard library only.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: stamp_age_warn_s and report_period_s in s, max_dynamic_rate_hz in Hz;
    fixed_frame is a tf2 frame name.
Deliberately NOT done here: no file I/O (callers read the YAML), no check that a name exists on
    the robot (only `ros2 topic list` there can verify it).
"""

from collections.abc import Mapping
from dataclasses import dataclass
import math
import re
from typing import Any

LIST_KEYS = ('tf_topics', 'tf_static_topics', 'robot_description_topics')
INPUT_NAME_KEYS = ('odom_topic',)
FRAME_KEYS = ('fixed_frame',)
OUTPUT_KEYS = ('output_tf_topic', 'output_tf_static_topic', 'rviz_tool_namespace')
POSITIVE_KEYS = ('stamp_age_warn_s', 'report_period_s')
NON_NEGATIVE_KEYS = ('max_dynamic_rate_hz',)
NUMBER_KEYS = POSITIVE_KEYS + NON_NEGATIVE_KEYS
ALL_KEYS = LIST_KEYS + INPUT_NAME_KEYS + FRAME_KEYS + OUTPUT_KEYS + NUMBER_KEYS

RESERVED_OUTPUTS = ('/tf', '/tf_static')
RVIZ_TOOL_TOPICS = ('/initialpose', '/goal_pose', '/clicked_point')  # rviz_default_plugins
PUBLISHING_TOOLS = ('SetGoal', 'SetInitialPose', 'PublishPoint')
_FORBIDDEN_FIRST_SEGMENT = re.compile(r'^(r100_\d+|centaurus)$')


@dataclass(frozen=True)
class ShadowConfig:
    """
    The `shadow` parameters of one target.

    Use from_mapping(); `problems` holds what was missing or of the wrong type while reading.
    """

    tf_topics: tuple[str, ...]
    tf_static_topics: tuple[str, ...]
    robot_description_topics: tuple[str, ...]
    odom_topic: str
    fixed_frame: str
    output_tf_topic: str
    output_tf_static_topic: str
    rviz_tool_namespace: str
    stamp_age_warn_s: float
    report_period_s: float
    max_dynamic_rate_hz: float
    problems: tuple[str, ...] = ()

    @classmethod
    def from_mapping(cls, shadow: Mapping[str, Any]) -> 'ShadowConfig':
        """
        Build the configuration from the `shadow` mapping of the merged parameter files.

        Parameters
        ----------
        shadow
            Key -> value, e.g. {'tf_topics': ['/r100_0000/tf'], 'fixed_frame': 'odom', ...}.

        Returns
        -------
        ShadowConfig
            Missing keys and values of the wrong type become '' / () / NaN and are listed in
            `problems`, so config_errors() reports them.

        """
        problems: list[str] = []
        values: dict[str, Any] = {}
        for key in ALL_KEYS:
            if key not in shadow:
                problems.append(f'shadow.{key} is missing (TODO VERIFY)')
            raw = shadow.get(key)
            if key in LIST_KEYS:
                ok = isinstance(raw, (list, tuple)) and all(isinstance(v, str) for v in raw)
                if key in shadow and not ok:
                    problems.append(f'shadow.{key} must be a list of topic names, got {raw!r}')
                values[key] = tuple(raw) if ok else ()
            elif key in NUMBER_KEYS:
                ok = isinstance(raw, (int, float)) and not isinstance(raw, bool)
                if key in shadow and not ok:
                    problems.append(f'shadow.{key} must be a number, got {raw!r}')
                values[key] = float(raw) if ok else math.nan
            else:
                ok = isinstance(raw, str)
                if key in shadow and not ok:
                    problems.append(f'shadow.{key} must be a string, got {raw!r}')
                values[key] = raw if ok else ''
        return cls(problems=tuple(problems), **values)

    def inputs(self) -> tuple[str, ...]:
        """
        Return every topic the shadow reads (TF, TF static, descriptions, odometry).

        Returns
        -------
        tuple[str, ...]
            Input topic names in configuration order.

        """
        return (self.tf_topics + self.tf_static_topics + self.robot_description_topics
                + (self.odom_topic,))


def is_forbidden_output(name: str) -> bool:
    """
    Return True if a name lies in a robot namespace (/r100_<digits>) or in /centaurus.

    Parameters
    ----------
    name
        Topic or namespace name, e.g. '/shadow/tf'.

    Returns
    -------
    bool
        True if the first namespace segment is r100_<digits> or centaurus (whole segment, so
        /centaurus_shadow is allowed and /r100_0135/x is not).

    """
    first = name.strip('/').split('/')[0]
    return bool(_FORBIDDEN_FIRST_SEGMENT.match(first))


def config_errors(cfg: ShadowConfig) -> list[str]:
    """
    List every problem of a shadow configuration, one message per problem.

    Parameters
    ----------
    cfg
        Configuration to check.

    Returns
    -------
    list[str]
        Empty if the configuration may be used; otherwise messages such as
        "shadow.tf_topics[1] is empty (TODO VERIFY)".

    """
    problems = list(cfg.problems)
    bad = {p.split()[0] for p in cfg.problems}  # 'shadow.<key>' already reported

    for key in LIST_KEYS:
        names = getattr(cfg, key)
        if f'shadow.{key}' in bad:
            continue
        if not names:
            problems.append(f'shadow.{key} is an empty list (TODO VERIFY)')
        seen: set[str] = set()
        for i, name in enumerate(names):
            problems.extend(_input_name_problems(f'shadow.{key}[{i}]', name))
            if name and name in seen:
                problems.append(f'shadow.{key} lists {name} twice')
            seen.add(name)
    for name in sorted(set(cfg.tf_topics) & set(cfg.tf_static_topics) - {''}):
        problems.append(f'{name} is in both shadow.tf_topics and shadow.tf_static_topics')

    for key in INPUT_NAME_KEYS:
        if f'shadow.{key}' not in bad:
            problems.extend(_input_name_problems(f'shadow.{key}', getattr(cfg, key)))

    for key in FRAME_KEYS:
        frame = getattr(cfg, key)
        if f'shadow.{key}' in bad:
            continue
        if not frame.strip():
            problems.append(f'shadow.{key} is empty (TODO VERIFY)')
        elif frame.startswith('/'):
            problems.append(f"shadow.{key} = {frame}: tf2 frame names have no leading '/'")

    inputs = set(cfg.inputs()) - {''}
    outputs: dict[str, str] = {}
    for key in OUTPUT_KEYS:
        name = getattr(cfg, key)
        if f'shadow.{key}' in bad:
            continue
        label = f'shadow.{key} = {name}'
        if not name.strip():
            problems.append(f'shadow.{key} is empty')
            continue
        if not name.startswith('/'):
            problems.append(f"{label} is not an absolute name (must start with '/')")
        if is_forbidden_output(name):
            problems.append(f'{label} lies in a robot namespace or in /centaurus; '
                            'the shadow never writes there (read-only, FR-1)')
        if name in RESERVED_OUTPUTS:
            problems.append(f'{label} is the global TF topic {name}; use a shadow topic '
                            'such as /shadow/tf')
        if name in inputs:
            problems.append(f'{label} is also an input (relay loop, write into the robot)')
        if name in outputs:
            problems.append(f'{label} is the same as shadow.{outputs[name]}')
        outputs[name] = key
    if cfg.rviz_tool_namespace.endswith('/'):
        problems.append(f'shadow.rviz_tool_namespace = {cfg.rviz_tool_namespace} must not end '
                        "with '/'")

    for key in POSITIVE_KEYS:
        number = getattr(cfg, key)
        if f'shadow.{key}' not in bad and not (math.isfinite(number) and number > 0.0):
            problems.append(f'shadow.{key} = {number} must be a positive number of seconds')
    for key in NON_NEGATIVE_KEYS:
        number = getattr(cfg, key)
        if f'shadow.{key}' not in bad and not (math.isfinite(number) and number >= 0.0):
            problems.append(f'shadow.{key} = {number} must be >= 0 (0 = no limit)')
    return problems


def _input_name_problems(label: str, name: str) -> list[str]:
    """
    Return the problems of one input topic name (empty = TODO VERIFY, relative).

    Parameters
    ----------
    label
        Key used in the message, e.g. 'shadow.tf_topics[0]'.
    name
        Topic name.

    Returns
    -------
    list[str]
        Zero or one message.

    """
    if not name.strip():
        return [f'{label} is empty (TODO VERIFY)']
    if not name.startswith('/'):
        return [f"{label} = {name} is not an absolute name (must start with '/')"]
    return []


def merge_parameter_files(*documents: Mapping[str, Any]) -> dict[str, Any]:
    """
    Merge ROS 2 parameter files with the wildcard node name like ros2 launch does.

    Parameters
    ----------
    *documents
        Parsed YAML documents of the form {'/**': {'ros__parameters': {...}}}, in load order.

    Returns
    -------
    dict
        Nested parameters; a later document wins, nested mappings are merged, lists replaced.

    """
    merged: dict[str, Any] = {}
    for document in documents:
        _deep_merge(merged, document.get('/**', {}).get('ros__parameters', {}))
    return merged


def _deep_merge(into: dict[str, Any], other: Mapping[str, Any]) -> None:
    """
    Merge `other` into `into` in place (nested mappings merged, other values replaced).

    Parameters
    ----------
    into
        Mapping that receives the values.
    other
        Mapping whose values win.

    """
    for key, value in other.items():
        if isinstance(value, Mapping) and isinstance(into.get(key), dict):
            _deep_merge(into[key], value)
        elif isinstance(value, Mapping):
            into[key] = {}
            _deep_merge(into[key], value)
        else:
            into[key] = value


def rviz_remappings(cfg: ShadowConfig) -> list[tuple[str, str]]:
    """
    Return the remappings of the rviz2 node: TF to the shadow outputs, tools into the shadow.

    Parameters
    ----------
    cfg
        Shadow configuration.

    Returns
    -------
    list[tuple[str, str]]
        (from, to) pairs: /tf, /tf_static -> outputs; /initialpose, /goal_pose, /clicked_point
        -> <rviz_tool_namespace>/<name>.

    """
    remaps = [('/tf', cfg.output_tf_topic), ('/tf_static', cfg.output_tf_static_topic)]
    remaps += [(topic, cfg.rviz_tool_namespace + topic) for topic in RVIZ_TOOL_TOPICS]
    return remaps


@dataclass(frozen=True)
class RvizTopics:
    """What a RViz file reads: description topics, other topics, fixed frame and tools."""

    robot_descriptions: list[str]
    file_descriptions: list[str]
    other_topics: list[str]
    fixed_frame: Any
    tools: Any


def rviz_topics(rviz: Mapping[str, Any]) -> RvizTopics:
    """
    Collect the names a parsed RViz file uses (displays inside groups included).

    Parameters
    ----------
    rviz
        RViz 2 configuration parsed with PyYAML.

    Returns
    -------
    RvizTopics
        robot_descriptions: Description Topic of every RobotModel; file_descriptions: names of
        RobotModels that read a file instead; other_topics: every other '... Topic' value;
        fixed_frame and tools as found (None if absent).

    """
    manager = rviz.get('Visualization Manager') or {}
    descriptions: list[str] = []
    from_file: list[str] = []
    others: list[str] = []

    def walk(displays: Any) -> None:
        for display in displays or []:
            if not isinstance(display, Mapping):
                continue
            is_model = str(display.get('Class', '')).endswith('/RobotModel')
            if is_model and display.get('Description Source', 'Topic') != 'Topic':
                from_file.append(str(display.get('Name', 'RobotModel')))
            for key, value in display.items():
                if not key.endswith('Topic'):
                    continue
                topic = value.get('Value') if isinstance(value, Mapping) else value
                if is_model and key == 'Description Topic':
                    descriptions.append(str(topic))
                else:
                    others.append(str(topic))
            walk(display.get('Displays'))

    walk(manager.get('Displays'))
    return RvizTopics(robot_descriptions=descriptions, file_descriptions=from_file,
                      other_topics=others,
                      fixed_frame=(manager.get('Global Options') or {}).get('Fixed Frame'),
                      tools=manager.get('Tools'))


def rviz_errors(rviz: Mapping[str, Any], cfg: ShadowConfig) -> list[str]:
    """
    List every way a parsed RViz file disagrees with the shadow configuration.

    Parameters
    ----------
    rviz
        RViz 2 configuration parsed with PyYAML.
    cfg
        Shadow configuration of the same target.

    Returns
    -------
    list[str]
        Empty if the file draws exactly one RobotModel per description topic of the YAML, reads
        no other topic than those and the odometry topic, uses the YAML fixed frame and lists
        only tools that do not publish.

    """
    problems: list[str] = []
    if not isinstance(rviz, Mapping) or 'Visualization Manager' not in rviz:
        return ['no Visualization Manager section']
    found = rviz_topics(rviz)
    wanted = sorted(cfg.robot_description_topics)
    if sorted(found.robot_descriptions) != wanted:
        problems.append(f'RobotModel description topics {sorted(found.robot_descriptions)} '
                        f'differ from shadow.robot_description_topics {wanted}')
    for name in found.file_descriptions:
        problems.append(f'RobotModel {name} reads a file; use the description topic of the YAML')
    allowed = set(cfg.robot_description_topics) | {cfg.odom_topic}
    for topic in found.other_topics:
        if topic not in allowed:
            problems.append(f'topic {topic} is not in the shadow section of the target YAML')
    if found.fixed_frame != cfg.fixed_frame:
        problems.append(f'Fixed Frame {found.fixed_frame} differs from shadow.fixed_frame '
                        f'{cfg.fixed_frame}')
    if not isinstance(found.tools, list):
        problems.append('no Tools list: the tool set must be explicit (RViz defaults publish)')
    else:
        for tool in found.tools:
            tool_class = str(tool.get('Class', '')) if isinstance(tool, Mapping) else str(tool)
            topics = [k for k in tool if k.endswith('Topic')] if isinstance(tool, Mapping) else []
            if tool_class.split('/')[-1] in PUBLISHING_TOOLS or topics:
                problems.append(f'tool {tool_class} publishes; the shadow sends nothing')
    return problems
