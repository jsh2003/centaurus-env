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
One launch file for the CENTAURUS coordination software on the Digital Twin and the real robots.

SD5.1 / D4, FR-1, FR-2: the SAME nodes and code run in both cases; only `target` selects the
parameter file (config/sim.yaml or config/real.yaml). It starts arm_interface (centaurus_arm),
base_interface (centaurus_base) and task_server (centaurus_coordinator), each with
common.yaml + <target>.yaml + named_poses.yaml and the parameters target / mount, plus RViz
optionally.

Launch arguments:
    target  sim | real            which parameter file (default sim; VR-1: sim first)
    mount   attached | unattached arm on the plate or standing separately (default attached)
    rviz    true | false          start RViz with rviz/centaurus.rviz (default false)

Called by: humans, `ros2 launch centaurus_bringup centaurus.launch.py target:=sim`. NEVER by CI
    (CI only builds and tests; CLAUDE.md §2).
Calls: the three console scripts arm_interface, base_interface, task_server.

Deliberately NOT done here: does NOT start Gazebo or the Clearpath stack (the sim keeps using
    eps_bringup/eps_sim.launch.py for now), does NOT start Nav2/AMCL (out of scope), never connects
    to the Kinova (eps_kinova.launch.py must not be run from here).

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: none (no physical quantities in this file).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """
    Return the launch description with the three CENTAURUS nodes and optional RViz.

    Returns
    -------
    LaunchDescription
        LaunchDescription with the launch arguments and nodes.

    """
    target = LaunchConfiguration('target')
    mount = LaunchConfiguration('mount')
    rviz = LaunchConfiguration('rviz')
    config_dir = PathJoinSubstitution([FindPackageShare('centaurus_bringup'), 'config'])
    # Gazebo publishes /clock: node time follows it only for target:=sim. The watchdog and the
    # time limits deliberately use the monotonic wall clock (safety holds in real time; the sim
    # runs with a real-time factor below 1 under load, CLAUDE.md §4).
    use_sim_time = ParameterValue(PythonExpression(["'", target, "' == 'sim'"]), value_type=bool)
    robot_ns = PythonExpression(["'/r100_0000' if '", target, "' == 'sim' else '/r100_0135'"])
    parameters = [
        PathJoinSubstitution([config_dir, 'common.yaml']),
        PathJoinSubstitution([config_dir, [target, '.yaml']]),
        PathJoinSubstitution([config_dir, 'named_poses.yaml']),
        {'target': target, 'mount': mount, 'use_sim_time': use_sim_time},
    ]

    def centaurus_node(package: str, executable: str) -> Node:
        """
        Return a Node action for one CENTAURUS console script with the shared parameters.

        Parameters
        ----------
        package
            ROS package of the executable, e.g. 'centaurus_arm'.
        executable
            Console script name, also used as node name, e.g. 'arm_interface'.

        Returns
        -------
        Node
            launch_ros Node action with common.yaml, <target>.yaml, named_poses.yaml.

        """
        return Node(package=package, executable=executable, name=executable,
                    parameters=parameters, output='screen', emulate_tty=True)

    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='sim', choices=['sim', 'real'],
                              description='Parameter set: sim (Digital Twin) or real (lab).'),
        DeclareLaunchArgument('mount', default_value='attached',
                              choices=['attached', 'unattached'],
                              description='Arm mounted on the plate or standing separately.'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Start RViz with rviz/centaurus.rviz.'),
        centaurus_node('centaurus_arm', 'arm_interface'),
        centaurus_node('centaurus_base', 'base_interface'),
        centaurus_node('centaurus_coordinator', 'task_server'),
        Node(package='rviz2', executable='rviz2', name='rviz2', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([FindPackageShare('centaurus_bringup'),
                                                    'rviz', 'centaurus.rviz'])],
             # TF is namespaced in sim (/r100_0000) and on the robot (/r100_0135), verified 12 Nov.
             remappings=[('/tf', [robot_ns, '/tf']), ('/tf_static', [robot_ns, '/tf_static'])],
             parameters=[{'use_sim_time': use_sim_time}]),
    ])
