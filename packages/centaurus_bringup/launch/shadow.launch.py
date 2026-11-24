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
RViz digital shadow of both robots in ONE RViz session (D4, AP-S1, FR-1, FR-2, VR-1).

The SAME launch for the Digital Twin and the real robot; `target` only selects the YAML
(config/common.yaml + config/<target>.yaml, section `shadow`) and rviz/shadow_<target>.rviz.
It starts tf_shadow_relay (merges the TF trees of the target into one TF topic pair) and rviz2
with /tf and /tf_static remapped to the relay outputs and one RobotModel per description topic.

Read-only digital shadow: data flows robot -> RViz only. Nothing started here publishes into a
robot namespace or into /centaurus; the RViz files contain no publishing tool and the RViz tool
topics are remapped below shadow.rviz_tool_namespace (core.shadow_config). No node namespace.

Launch arguments:
    target  sim | real    which YAML and RViz file (default sim; VR-1: sim first)
    rviz    true | false  start rviz2 (default true; false = relay only)

Refuses to start (RuntimeError, one line per problem) while a shadow name is '' (TODO VERIFY),
    an output lies in a robot namespace, or the RViz file uses a topic or fixed frame that is not
    in the target YAML.

Called by: humans on the operator laptop / VM, e.g.
    `ros2 launch centaurus_bringup shadow.launch.py target:=real`. NEVER by CI (CI only builds and
    tests; the tests import this file and call shadow_actions() without starting anything).
Calls: tf_shadow_relay (this package), rviz2.

Deliberately NOT done here: does NOT start Gazebo, the Clearpath stack, our motion nodes or any
    node on the robot; no TF from the laptop to the robot; no time synchronisation (chrony,
    ADR-008); use_sim_time only for target:=sim.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: none (names only; the fixed frame comes from the YAML).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from centaurus_bringup.core.shadow_config import (
    config_errors, merge_parameter_files, rviz_errors, rviz_remappings, ShadowConfig)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

TARGETS = ('sim', 'real')


def node_parameters(target: str, config_dir: Path) -> list:
    """
    Return the parameters of the relay: common.yaml, <target>.yaml, use_sim_time.

    Parameters
    ----------
    target
        'sim' or 'real'.
    config_dir
        Directory with common.yaml, sim.yaml, real.yaml.

    Returns
    -------
    list
        [common.yaml path, <target>.yaml path, {'use_sim_time': target == 'sim'}].

    """
    return [str(config_dir / 'common.yaml'), str(config_dir / f'{target}.yaml'),
            {'use_sim_time': target == 'sim'}]


def load_shadow_config(target: str, share_dir: Path) -> ShadowConfig:
    """
    Read and check the shadow configuration and the RViz file of one target.

    Parameters
    ----------
    target
        'sim' or 'real'.
    share_dir
        Share directory of centaurus_bringup (with config/ and rviz/).

    Returns
    -------
    ShadowConfig
        The checked configuration.

    Raises
    ------
    RuntimeError
        Unknown target, or a list of every problem of the YAML and the RViz file.

    """
    if target not in TARGETS:
        raise RuntimeError(f"unknown target '{target}' (expected one of {', '.join(TARGETS)})")
    config_dir = share_dir / 'config'
    documents = [yaml.safe_load((config_dir / name).read_text())
                 for name in ('common.yaml', f'{target}.yaml')]
    cfg = ShadowConfig.from_mapping(merge_parameter_files(*documents).get('shadow', {}))
    problems = config_errors(cfg)
    rviz_file = share_dir / 'rviz' / f'shadow_{target}.rviz'
    problems += [f'{rviz_file.name}: {p}'
                 for p in rviz_errors(yaml.safe_load(rviz_file.read_text()), cfg)]
    if problems:
        raise RuntimeError(
            f'shadow.launch.py target:={target} refused (config/common.yaml + config/{target}'
            '.yaml, section shadow; fill in only names verified on the robot):\n  - '
            + '\n  - '.join(problems))
    return cfg


def shadow_actions(target: str, start_rviz: bool, share_dir: Path) -> list:
    """
    Return the relay and (optionally) rviz2 for one target, after all checks passed.

    Parameters
    ----------
    target
        'sim' or 'real'.
    start_rviz
        Also start rviz2 with rviz/shadow_<target>.rviz.
    share_dir
        Share directory of centaurus_bringup (with config/ and rviz/).

    Returns
    -------
    list
        launch_ros Node actions: tf_shadow_relay, then rviz2 if requested.

    """
    share_dir = Path(share_dir)
    cfg = load_shadow_config(target, share_dir)
    actions = [Node(package='centaurus_bringup', executable='tf_shadow_relay',
                    name='tf_shadow_relay', output='screen', emulate_tty=True,
                    parameters=node_parameters(target, share_dir / 'config'))]
    if start_rviz:
        actions.append(Node(
            package='rviz2', executable='rviz2', name='shadow_rviz', output='screen',
            arguments=['-d', str(share_dir / 'rviz' / f'shadow_{target}.rviz')],
            remappings=rviz_remappings(cfg),
            parameters=[{'use_sim_time': target == 'sim'}]))
    return actions


def _setup(context, *args, **kwargs) -> list:
    """
    Resolve the launch arguments and return the actions (OpaqueFunction).

    Parameters
    ----------
    context
        Launch context.
    *args
        Unused.
    **kwargs
        Unused.

    Returns
    -------
    list
        Actions of shadow_actions().

    """
    target = LaunchConfiguration('target').perform(context)
    start_rviz = LaunchConfiguration('rviz').perform(context) == 'true'
    share_dir = Path(get_package_share_directory('centaurus_bringup'))
    return shadow_actions(target, start_rviz, share_dir)


def generate_launch_description() -> LaunchDescription:
    """
    Return the launch description of the RViz digital shadow.

    Returns
    -------
    LaunchDescription
        Arguments target and rviz, and the actions created at launch time.

    """
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='sim', choices=['sim', 'real'],
                              description='Which robot to shadow: sim (Digital Twin) or real.'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Start rviz2 (false: relay only).'),
        OpaqueFunction(function=_setup),
    ])
