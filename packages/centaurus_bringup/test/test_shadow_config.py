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
L1 TDD tests: configuration of the RViz digital shadow and its RViz files (D4, AP-S1).

Requirements: FR-1 (both robots in one RViz), FR-2 (same launch, only the target YAML differs),
VR-1 (sim first). Safety rule of the work package: the shadow is read-only, data flows robot ->
RViz only, so no output may lie in a robot namespace (/r100_*) or in our /centaurus namespace, and
the RViz files may not contain tools that publish.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin) (module under
    test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_bringup.core.shadow_config, config/*.yaml,
    rviz/shadow_*.rviz (read with PyYAML, no ROS).
Units and frames: stamp-age threshold and report period in s; frame names as in the YAML.
Deliberately NOT done here: no ROS (L1); the launch file is tested in test_shadow_launch.py.
"""

import copy
from pathlib import Path

from centaurus_bringup.core.shadow_config import (
    config_errors, is_forbidden_output, merge_parameter_files, rviz_errors, rviz_remappings,
    rviz_topics, ShadowConfig)
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'
RVIZ = PKG / 'rviz'
TARGETS = ('sim', 'real')
NAMESPACE = {'sim': '/r100_0000/', 'real': '/r100_0135/'}

VALID = {
    'tf_topics': ['/r100_0135/tf', '/r100_0135/manipulators/tf'],
    'tf_static_topics': ['/r100_0135/tf_static', '/r100_0135/manipulators/tf_static'],
    'robot_description_topics': ['/r100_0135/robot_description',
                                 '/r100_0135/manipulators/robot_description'],
    'odom_topic': '/r100_0135/platform/odom/filtered',
    'fixed_frame': 'odom',
    'output_tf_topic': '/shadow/tf',
    'output_tf_static_topic': '/shadow/tf_static',
    'rviz_tool_namespace': '/shadow/rviz',
    'stamp_age_warn_s': 0.1,
    'report_period_s': 10.0,
    'max_dynamic_rate_hz': 100.0,
}


def read_yaml(path: Path) -> dict:
    """Read one YAML file with PyYAML."""
    return yaml.safe_load(path.read_text())


def shadow_section(target: str) -> dict:
    """Return the merged `shadow` section of common.yaml + <target>.yaml."""
    merged = merge_parameter_files(read_yaml(CONFIG / 'common.yaml'),
                                   read_yaml(CONFIG / f'{target}.yaml'))
    return merged['shadow']


def config(target: str) -> ShadowConfig:
    """Return the ShadowConfig of one target."""
    return ShadowConfig.from_mapping(shadow_section(target))


def with_changes(**changes) -> ShadowConfig:
    """Return a copy of VALID with some keys replaced (value None deletes the key)."""
    data = copy.deepcopy(VALID)
    for key, value in changes.items():
        if value is None:
            data.pop(key)
        else:
            data[key] = value
    return ShadowConfig.from_mapping(data)


def errors_text(cfg: ShadowConfig) -> str:
    """Return all configuration errors as one string."""
    return '\n'.join(config_errors(cfg))


# --- the target files ---------------------------------------------------------------------------

@pytest.mark.parametrize('target', TARGETS)
def test_target_configuration_is_valid(target):
    """Accept the shadow configuration of both targets (FR-2: same launch, other YAML)."""
    assert config_errors(config(target)) == []


@pytest.mark.parametrize('target', TARGETS)
def test_outputs_are_outside_robot_and_centaurus_namespaces(target):
    """
    Never publish into a robot namespace or into /centaurus (the shadow is read-only).

    Plain string checks on purpose, independent of is_forbidden_output.
    """
    cfg = config(target)
    outputs = (cfg.output_tf_topic, cfg.output_tf_static_topic, cfg.rviz_tool_namespace)
    for name in outputs:
        assert name.startswith('/'), name
        for prefix in ('/r100_0000', '/r100_0135', '/r100_', '/centaurus'):
            assert not name.startswith(prefix), f'{name} starts with {prefix}'
        assert name not in ('/tf', '/tf_static')


@pytest.mark.parametrize('target', TARGETS)
def test_inputs_are_in_the_target_namespace(target):
    """Read only topics of the selected robot (sim /r100_0000, real /r100_0135)."""
    cfg = config(target)
    inputs = cfg.tf_topics + cfg.tf_static_topics + cfg.robot_description_topics
    for name in inputs + (cfg.odom_topic,):
        assert name.startswith(NAMESPACE[target]), name


def test_sim_lists_one_tree_and_real_lists_two():
    """Sim: one TF tree, one description; real: base and arm trees, two descriptions (19 Nov)."""
    sim, real = config('sim'), config('real')
    assert len(sim.tf_topics) == len(sim.tf_static_topics) == 1
    assert len(sim.robot_description_topics) == 1
    assert len(real.tf_topics) == len(real.tf_static_topics) == 2
    assert len(real.robot_description_topics) == 2
    assert '/r100_0135/manipulators/tf' in real.tf_topics
    assert '/r100_0135/manipulators/tf_static' in real.tf_static_topics


def test_outputs_and_thresholds_come_from_common_yaml_only():
    """Keep outputs and thresholds in common.yaml so both targets use the same values (FR-2)."""
    common = read_yaml(CONFIG / 'common.yaml')['/**']['ros__parameters']['shadow']
    shared = ('output_tf_topic', 'output_tf_static_topic', 'rviz_tool_namespace',
              'stamp_age_warn_s', 'report_period_s', 'max_dynamic_rate_hz')
    for key in shared:
        assert key in common
    for target in TARGETS:
        own = read_yaml(CONFIG / f'{target}.yaml')['/**']['ros__parameters']['shadow']
        assert not set(own) & set(shared), target
        assert not set(own) & set(common), target


def test_merge_lets_the_target_file_win_and_replaces_lists():
    """Merge like ROS parameter files: later file wins, lists are replaced, not appended."""
    first = {'/**': {'ros__parameters': {'a': {'x': 1, 'l': ['p', 'q']}, 'b': 2}}}
    second = {'/**': {'ros__parameters': {'a': {'l': ['r']}, 'c': 3}}}
    assert merge_parameter_files(first, second) == {'a': {'x': 1, 'l': ['r']}, 'b': 2, 'c': 3}


# --- refusal of incomplete or unsafe configurations ----------------------------------------------

def test_valid_example_is_valid():
    """Accept the example used by the negative tests below."""
    assert config_errors(ShadowConfig.from_mapping(VALID)) == []


@pytest.mark.parametrize('key', ['tf_topics', 'tf_static_topics', 'robot_description_topics'])
def test_empty_list_entry_is_refused_as_todo_verify(key):
    """Refuse '' in a topic list: an unverified name stays empty and blocks the start."""
    text = errors_text(with_changes(**{key: [VALID[key][0], '']}))
    assert f'shadow.{key}' in text
    assert 'TODO VERIFY' in text


@pytest.mark.parametrize('key', ['odom_topic', 'fixed_frame'])
def test_empty_name_is_refused_as_todo_verify(key):
    """Refuse an empty odometry topic or fixed frame."""
    text = errors_text(with_changes(**{key: ''}))
    assert f'shadow.{key}' in text
    assert 'TODO VERIFY' in text


@pytest.mark.parametrize('key', sorted(VALID))
def test_missing_key_is_refused(key):
    """Refuse a configuration without one of the keys."""
    assert f'shadow.{key}' in errors_text(with_changes(**{key: None}))


def test_string_instead_of_list_is_refused():
    """Refuse a single string where a list of topics is expected."""
    assert 'shadow.tf_topics' in errors_text(with_changes(tf_topics='/r100_0135/tf'))


def test_relative_name_is_refused():
    """Refuse relative names: they would resolve in whatever namespace the node runs in."""
    assert 'absolute' in errors_text(with_changes(tf_topics=['r100_0135/tf']))
    assert 'absolute' in errors_text(with_changes(output_tf_topic='shadow/tf'))


def test_duplicate_input_is_refused():
    """Refuse the same input twice (every message would be relayed twice)."""
    assert 'twice' in errors_text(with_changes(tf_topics=['/r100_0135/tf', '/r100_0135/tf']))


def test_topic_both_dynamic_and_static_is_refused():
    """Refuse a topic listed as dynamic and as static TF."""
    cfg = with_changes(tf_static_topics=['/r100_0135/tf_static', '/r100_0135/tf'])
    assert 'both' in errors_text(cfg)


@pytest.mark.parametrize('name', ['/r100_0135/tf', '/r100_0135/manipulators/tf_static'])
def test_output_equal_to_an_input_is_refused(name):
    """Refuse an output that is also an input (relay loop, and it writes into the robot)."""
    assert errors_text(with_changes(output_tf_topic=name))


def test_equal_outputs_are_refused():
    """Refuse the same topic for dynamic and static output."""
    assert errors_text(with_changes(output_tf_static_topic='/shadow/tf'))


@pytest.mark.parametrize('name', ['/tf', '/tf_static'])
def test_global_tf_as_output_is_refused(name):
    """Refuse /tf and /tf_static: every TF user on domain 0 reads them without opting in."""
    assert name in errors_text(with_changes(output_tf_topic=name))


@pytest.mark.parametrize('key', ['output_tf_topic', 'output_tf_static_topic',
                                 'rviz_tool_namespace'])
@pytest.mark.parametrize('name', ['/r100_0135/shadow/tf', '/r100_0000/tf_merged',
                                  '/centaurus/shadow/tf'])
def test_output_in_robot_or_centaurus_namespace_is_refused(key, name):
    """Refuse every output in a robot namespace or in /centaurus (the shadow never writes)."""
    assert f'shadow.{key}' in errors_text(with_changes(**{key: name}))


@pytest.mark.parametrize('key', ['stamp_age_warn_s', 'report_period_s'])
@pytest.mark.parametrize('bad', [0.0, -1.0, 'x'])
def test_thresholds_must_be_positive_numbers(key, bad):
    """Refuse a non-positive or non-numeric threshold or period."""
    assert f'shadow.{key}' in errors_text(with_changes(**{key: bad}))


@pytest.mark.parametrize('bad', [-1.0, 'x', True])
def test_rate_limit_must_be_a_non_negative_number(bad):
    """Refuse a negative or non-numeric rate limit (0 = no limit is allowed)."""
    assert 'shadow.max_dynamic_rate_hz' in errors_text(with_changes(max_dynamic_rate_hz=bad))
    assert config_errors(with_changes(max_dynamic_rate_hz=0.0)) == []


@pytest.mark.parametrize('name, forbidden', [
    ('/r100_0135/tf', True),
    ('/r100_0135', True),
    ('/r100_0000/shadow/tf', True),
    ('/r100_0136/tf', True),
    ('/centaurus', True),
    ('/centaurus/shadow', True),
    ('/shadow/tf', False),
    ('/shadow/r100_0135/tf', False),
    ('/centaurus_shadow/tf', False),
])
def test_forbidden_output_prefixes(name, forbidden):
    """Match whole namespace segments: /r100_<digits> and /centaurus as first segment."""
    assert is_forbidden_output(name) is forbidden


# --- RViz remappings and RViz files -------------------------------------------------------------

def test_rviz_remappings_point_tf_to_the_shadow_outputs():
    """Remap RViz's /tf and /tf_static to the merged outputs."""
    remaps = dict(rviz_remappings(ShadowConfig.from_mapping(VALID)))
    assert remaps['/tf'] == '/shadow/tf'
    assert remaps['/tf_static'] == '/shadow/tf_static'


def test_rviz_tool_topics_are_remapped_into_the_shadow_namespace():
    """Remap the tool topics, so even a tool added by hand cannot publish to a robot."""
    remaps = dict(rviz_remappings(ShadowConfig.from_mapping(VALID)))
    for topic in ('/initialpose', '/goal_pose', '/clicked_point'):
        assert remaps[topic].startswith('/shadow/rviz/')
        assert not is_forbidden_output(remaps[topic])


@pytest.mark.parametrize('target', TARGETS)
def test_rviz_file_matches_the_yaml(target):
    """Use in shadow_<target>.rviz only topics and the fixed frame of the target YAML."""
    rviz = read_yaml(RVIZ / f'shadow_{target}.rviz')
    assert rviz_errors(rviz, config(target)) == []


@pytest.mark.parametrize('target', TARGETS)
def test_rviz_file_has_one_robot_model_per_description(target):
    """Draw one RobotModel per description topic (sim 1, real 2)."""
    rviz = read_yaml(RVIZ / f'shadow_{target}.rviz')
    found = rviz_topics(rviz)
    assert sorted(found.robot_descriptions) == sorted(config(target).robot_description_topics)


@pytest.mark.parametrize('target', TARGETS)
def test_rviz_file_lists_its_tools_explicitly(target):
    """List the tools explicitly; RViz's default set includes SetGoal and SetInitialPose."""
    manager = read_yaml(RVIZ / f'shadow_{target}.rviz')['Visualization Manager']
    classes = [tool['Class'] for tool in manager['Tools']]
    assert 'rviz_default_plugins/MoveCamera' in classes
    for publishing in ('SetGoal', 'SetInitialPose', 'PublishPoint'):
        assert not any(c.endswith(publishing) for c in classes)


def rviz_doc(displays, tools=None, fixed_frame='odom'):
    """Return a minimal RViz document for the rviz_errors tests."""
    return {'Visualization Manager': {
        'Displays': displays,
        'Global Options': {'Fixed Frame': fixed_frame},
        'Tools': tools if tools is not None else [{'Class': 'rviz_default_plugins/MoveCamera'}],
    }}


def robot_model(topic):
    """Return a RobotModel display reading one description topic."""
    return {'Class': 'rviz_default_plugins/RobotModel', 'Name': topic,
            'Description Source': 'Topic', 'Description Topic': {'Value': topic}}


def odometry(topic):
    """Return an Odometry display."""
    return {'Class': 'rviz_default_plugins/Odometry', 'Name': 'Odometry',
            'Topic': {'Value': topic}}


def valid_displays():
    """Return the displays that match VALID."""
    return [robot_model(t) for t in VALID['robot_description_topics']] + [
        odometry(VALID['odom_topic']), {'Class': 'rviz_default_plugins/TF', 'Name': 'TF'}]


def test_rviz_errors_accepts_a_matching_document():
    """Accept a document whose topics match the YAML."""
    assert rviz_errors(rviz_doc(valid_displays()), ShadowConfig.from_mapping(VALID)) == []


def test_rviz_errors_looks_into_display_groups():
    """Find displays inside a Group display, too."""
    group = {'Class': 'rviz_common/Group', 'Name': 'Robot', 'Displays': valid_displays()}
    assert rviz_errors(rviz_doc([group]), ShadowConfig.from_mapping(VALID)) == []


def test_rviz_errors_reports_a_missing_robot_model():
    """Refuse a file that does not draw one of the descriptions."""
    displays = valid_displays()[1:]
    assert rviz_errors(rviz_doc(displays), ShadowConfig.from_mapping(VALID))


def test_rviz_errors_reports_a_topic_not_in_the_yaml():
    """Refuse a topic that is not in the target YAML (names come only from the YAML)."""
    displays = valid_displays() + [odometry('/r100_0135/platform/odom')]
    text = '\n'.join(rviz_errors(rviz_doc(displays), ShadowConfig.from_mapping(VALID)))
    assert '/r100_0135/platform/odom' in text


def test_rviz_errors_reports_another_fixed_frame():
    """Refuse a fixed frame other than the YAML's."""
    doc = rviz_doc(valid_displays(), fixed_frame='map')
    assert rviz_errors(doc, ShadowConfig.from_mapping(VALID))


@pytest.mark.parametrize('tool', [
    {'Class': 'rviz_default_plugins/SetGoal', 'Topic': {'Value': '/goal_pose'}},
    {'Class': 'rviz_default_plugins/SetInitialPose', 'Topic': {'Value': '/initialpose'}},
    {'Class': 'rviz_default_plugins/PublishPoint', 'Topic': {'Value': '/clicked_point'}},
    {'Class': 'some_plugin/AnyTool', 'Topic': {'Value': '/r100_0135/cmd_vel'}},
])
def test_rviz_errors_reports_publishing_tools(tool):
    """Refuse every tool that publishes (the shadow sends nothing)."""
    doc = rviz_doc(valid_displays(), tools=[{'Class': 'rviz_default_plugins/MoveCamera'}, tool])
    assert rviz_errors(doc, ShadowConfig.from_mapping(VALID))


def test_rviz_errors_reports_missing_tool_list():
    """Refuse a file without a Tools list (the tool set must be explicit and read-only)."""
    doc = rviz_doc(valid_displays())
    del doc['Visualization Manager']['Tools']
    assert rviz_errors(doc, ShadowConfig.from_mapping(VALID))
