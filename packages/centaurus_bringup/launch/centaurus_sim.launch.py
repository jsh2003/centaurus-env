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
The CENTAURUS Digital Twin: Gazebo + Clearpath stack + MoveIt + our three nodes (D4, D6, FR-2).

Replaces eps_bringup/eps_sim.launch.py (19 Nov). Starts, in this order:
    1. prepares the Clearpath setup directory from the versioned source
       (centaurus_bringup/clearpath/sim/robot.yaml -> setup_path, clearpath_setup.prepare_setup);
    2. Gazebo (world, server only with headless:=true) and the /clock bridge;
    3. the Clearpath robot: generators, platform and sensor services, spawn
       (clearpath_gz/robot_spawn.launch.py);
    4. after the spawn: move_group (clearpath_manipulators/moveit.launch.py; the Clearpath flag
       manipulators.moveit.enable has no effect in the sim, gate record 17 Nov) and
       centaurus.launch.py target:=sim (arm_interface, base_interface, task_server, RViz).
NOT started (Specification V1.4 §6.3, ADR-006): Nav2, AMCL, the map server and eps_bringup's
cmd_vel_relay, which bypassed twist_mux.

Launch arguments:
    setup_path  Clearpath setup directory (default ~/.ros/centaurus/clearpath_sim/; never
                ~/clearpath)
    world       Gazebo world (default warehouse)
    headless    true | false   Gazebo without GUI (default true: the VM renders in software;
                               RViz shows both robots, FR-1)
    rviz        true | false   RViz with rviz/centaurus.rviz (default false)
    moveit      true | false   start move_group (default true; IK, FK, FR-6 path check)
    nodes       true | false   start our three nodes (default true)
    mount       attached       only 'attached' exists in the sim (ADR-008)
    x, y, yaw   spawn pose of the robot in the world [m, rad] (default 0)

Called by: humans, the scenario scripts' instructions (centaurus_tests README). Never by CI.
Calls: ros_gz_sim, clearpath_gz, clearpath_manipulators, centaurus.launch.py.
Publishes (via ros_gz_bridge): /clock, /centaurus/sim/ground_truth (Gazebo poses,
    tf2_msgs/TFMessage).

Owner role: Digital Twin (Lartey).
Units and frames: metres and radians for the spawn pose (world frame).
"""

import os

from ament_index_python.packages import get_package_share_directory
from centaurus_bringup.clearpath_setup import prepare_setup, setup_dir
from clearpath_config.clearpath_config import ClearpathConfig
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GROUND_TRUTH_TOPIC = '/centaurus/sim/ground_truth'  # = tests.ground_truth_topic in sim.yaml
ARGUMENTS = (
    ('setup_path', '', 'Clearpath setup directory ("" = ~/.ros/centaurus/clearpath_sim/)'),
    ('world', 'warehouse', 'Gazebo world (clearpath_gz/worlds)'),
    ('headless', 'true', 'Gazebo server only, no GUI'),
    ('rviz', 'false', 'start RViz with rviz/centaurus.rviz'),
    ('moveit', 'true', 'start move_group (clearpath_manipulators)'),
    ('nodes', 'true', 'start arm_interface, base_interface and task_server'),
    ('mount', 'attached', 'arm mounted on the platform (the only mount in the sim)'),
    ('x', '0.0', 'spawn x [m]'),
    ('y', '0.0', 'spawn y [m]'),
    ('yaw', '0.0', 'spawn yaw [rad]'),
)


def _include(package: str, launch_file: str, arguments: dict) -> IncludeLaunchDescription:
    """
    Return an IncludeLaunchDescription of <package>/launch/<launch_file>.

    Parameters
    ----------
    package
        ROS package.
    launch_file
        File name in its launch directory.
    arguments
        Launch arguments.

    Returns
    -------
    IncludeLaunchDescription
        The include action.

    """
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=list(arguments.items()))


def _launch_setup(context, *args, **kwargs) -> list:
    """
    Prepare the setup directory and return all actions (OpaqueFunction).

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
        Launch actions.

    Raises
    ------
    RuntimeError
        For mount:=unattached (no unattached arm exists in the sim).

    """
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg('mount') != 'attached':
        raise RuntimeError('mount:=unattached exists only for target:=real (bench, ADR-008); '
                           'the sim arm is always mounted')
    setup = setup_dir(arg('setup_path'))
    changed = prepare_setup(setup)
    namespace = ClearpathConfig(os.path.join(setup, 'robot.yaml')).system.namespace
    world = arg('world')
    pkg_clearpath_gz = get_package_share_directory('clearpath_gz')
    shares = [os.path.join(p, 'share') for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':')
              if p]
    resource_path = ':'.join([os.path.join(pkg_clearpath_gz, 'worlds'),
                              os.path.join(pkg_clearpath_gz, 'meshes')] + shares)
    gz_args = f'{world}.sdf -r -v 2'
    if arg('headless') == 'true':
        gz_args += ' -s'
    else:
        gz_args += ' --gui-config ' + os.path.join(pkg_clearpath_gz, 'config', 'gui.config')

    after_spawn = []
    if arg('moveit') == 'true':
        after_spawn.append(_include('clearpath_manipulators', 'moveit.launch.py',
                                    {'setup_path': setup, 'use_sim_time': 'true'}))
    if arg('nodes') == 'true':
        after_spawn.append(_include('centaurus_bringup', 'centaurus.launch.py',
                                    {'target': 'sim', 'mount': 'attached', 'rviz': arg('rviz')}))
    elif arg('rviz') == 'true':
        after_spawn.append(_include('centaurus_bringup', 'centaurus.launch.py',
                                    {'target': 'sim', 'rviz': 'true', 'nodes': 'false'}))
    started = []

    def on_exit(event, _context):
        if started or not event.cmd or not event.cmd[0].endswith('/ros_gz_sim/create'):
            return None
        started.append(True)
        if event.returncode != 0:
            return LogInfo(msg='CENTAURUS sim: robot spawn failed; move_group and the '
                               'CENTAURUS nodes are not started.')
        return [LogInfo(msg='CENTAURUS sim: robot spawned; starting move_group and nodes.')
                ] + after_spawn

    return [
        LogInfo(msg=f'CENTAURUS sim: setup {setup} (robot.yaml '
                    f"{'updated' if changed else 'unchanged'}), world {world}, "
                    f"headless {arg('headless')}"),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        _include('ros_gz_sim', 'gz_sim.launch.py', {'gz_args': gz_args}),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             output='screen', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        # Ground truth for the sim scenarios (O-4, VR-2 in the sim): the Gazebo pose publisher of
        # the robot model (model pose in the world + every link in the model frame, incl.
        # arm_0_bracelet_link), as tf2_msgs/TFMessage on GROUND_TRUTH_TOPIC (sim.yaml
        # tests.ground_truth_topic). Verified 19 Nov: gz topic /model/<ns>/robot/pose, Pose_V.
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ground_truth_bridge',
             output='screen',
             arguments=[f'/model/{namespace}/robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
             remappings=[(f'/model/{namespace}/robot/pose', GROUND_TRUTH_TOPIC)]),
        _include('clearpath_gz', 'robot_spawn.launch.py',
                 {'setup_path': setup, 'world': world, 'rviz': 'false', 'use_sim_time': 'true',
                  'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw')}),
        RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
    ]


def generate_launch_description() -> LaunchDescription:
    """
    Return the launch description of the Digital Twin.

    Returns
    -------
    LaunchDescription
        Arguments and the OpaqueFunction that builds the actions.

    """
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, default, text in ARGUMENTS] + [OpaqueFunction(function=_launch_setup)])
