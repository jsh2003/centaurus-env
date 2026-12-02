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
Configuration tests of centaurus_bringup (SD5.1 / D4, FR-2, SR-3, CLAUDE.md §2).

These tests check data and wiring that already exist in the skeleton, so they are active (no
xfail): the parameter files must load as ROS 2 parameter files, sim and real must define the same
keys (one launch parameter selects the target, FR-2), the hard limits must be the given values,
the cmd_vel topic must be the own twist_mux input, and the launch file must declare target
and mount.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin) (module under
    test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: config/*.yaml, launch/centaurus.launch.py.
Units and frames: as in the YAML files (m/s, s, m, deg).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import get_launch_description_from_python_launch_file
import pytest
from rclpy.parameter import parameter_dict_from_yaml_file
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'


def load(name: str) -> dict:
    """Load one parameter file (wildcard node name) as {dotted key: value}."""
    raw = parameter_dict_from_yaml_file(str(CONFIG / name), use_wildcard=True)
    return {key: param.value for key, param in raw.items()}


def value(parameter_value):
    """Return the Python value of an rcl_interfaces ParameterValue."""
    fields = ('bool_value', 'integer_value', 'double_value', 'string_value',
              'double_array_value', 'string_array_value')
    kinds = {1: 0, 2: 1, 3: 2, 4: 3, 8: 4, 9: 5}
    return getattr(parameter_value, fields[kinds[parameter_value.type]])


@pytest.mark.parametrize('name', ['common.yaml', 'sim.yaml', 'real.yaml', 'named_poses.yaml'])
def test_parameter_files_load(name):
    """
    Load every config file as a ROS 2 parameter file.

    Requirement: FR-2.
    """
    assert load(name)


def test_sim_and_real_define_the_same_keys():
    """Define identical keys in sim.yaml and real.yaml so only the target differs (FR-2)."""
    assert set(load('sim.yaml')) == set(load('real.yaml'))


def test_hard_limits_have_the_given_values():
    """Keep the SR-3 limits: 0.1 m/s base speed and 8 s minimum arm move."""
    common = {k: value(v) for k, v in load('common.yaml').items()}
    assert common['base.max_linear_speed_mps'] == pytest.approx(0.1)
    assert common['arm.min_move_duration_s'] == pytest.approx(8.0)
    assert common['base.position_tolerance_m'] == pytest.approx(0.10)
    assert common['base.yaw_tolerance_deg'] == pytest.approx(5.0)
    assert common['splitter.t_mount_m'] == pytest.approx(0.025)


@pytest.mark.parametrize('name, namespace', [('sim.yaml', '/r100_0000/'),
                                             ('real.yaml', '/r100_0135/')])
def test_cmd_vel_is_twist_mux_input(name, namespace):
    """
    Use the own twist_mux input <namespace>centaurus/cmd_vel (ADR-006).

    Never the shared input <namespace>cmd_vel (Nav2 collision_monitor and docking_server write
    there) and never the twist_mux output .../platform/cmd_vel.

    Requirement: SR-5 (stop chain through twist_mux).
    """
    topic = value(load(name)['base.cmd_vel_topic'])
    assert topic == namespace + 'centaurus/cmd_vel'
    assert topic != namespace + 'cmd_vel'
    assert not topic.endswith('platform/cmd_vel')


def test_named_poses_are_gated_per_target():
    """
    Gate the named poses per target: verified in the sim (19 Nov) and on R100-0135 (24 Nov) (VR-1).

    The poses lie inside the software joint limits (J4 within 145 deg, Retract's -146 deg is not).
    """
    poses = {k: value(v) for k, v in load('named_poses.yaml').items()}
    assert 'arm.named_poses_verified' not in poses
    assert value(load('sim.yaml')['arm.named_poses_verified']) is True
    assert value(load('real.yaml')['arm.named_poses_verified']) is True
    # PyYAML, not rclpy's helper: the latter turns a list with .inf into a string (the rcl parser
    # of the nodes reads it as a double array, checked 19 Nov)
    arm = yaml.safe_load((CONFIG / 'common.yaml').read_text())['/**']['ros__parameters']['arm']
    lower, upper = arm['soft_joint_lower_deg'], arm['soft_joint_upper_deg']
    for name in ('transport', 'home'):
        joints = poses[f'arm.named_poses.{name}']
        assert len(joints) == 7
        for q, lo, hi in zip(joints, lower, upper):
            assert lo <= math.degrees(q) <= hi


def test_real_geometry_measured_height_and_placeholder_arm_position():
    """Use the measured Ridgeback top height (24 Nov); arm x, y stay 0.0 until Jean's Assem39."""
    real = {k: value(v) for k, v in load('real.yaml').items()}
    assert real['splitter.ridgeback_top_height_m'] == pytest.approx(0.294)
    assert real['splitter.arm_base_x_m'] == pytest.approx(0.215)
    assert real['splitter.arm_base_y_m'] == 0.0
    sim = {k: value(v) for k, v in load('sim.yaml').items()}
    assert sim['splitter.ridgeback_top_height_m'] == pytest.approx(0.296)


@pytest.mark.parametrize('name', ['sim.yaml', 'real.yaml'])
def test_rotation_limit_keeps_the_arm_tip_at_most_0_1_mps(name):
    """Keep the tip of the extended arm <= 0.1 m/s during base rotation in both targets (SR-3)."""
    common = {k: value(v) for k, v in load('common.yaml').items()}
    target = {k: value(v) for k, v in load(name).items()}
    radius = math.hypot(target['splitter.arm_base_x_m'], target['splitter.arm_base_y_m'])
    radius += common['splitter.reach_m']
    assert common['base.max_angular_speed_radps'] * radius <= 0.1 + 1e-9


def test_launch_uses_sim_time_only_in_sim():
    """
    Set use_sim_time from target: true for sim, false for real (Gazebo publishes /clock).

    Requirement: FR-2.
    """
    text = (PKG / 'launch' / 'centaurus.launch.py').read_text()
    assert "'use_sim_time'" in text
    assert "== 'sim'" in text


def test_launch_declares_target_and_mount():
    """
    Declare target (sim|real) and mount (attached|unattached) in centaurus.launch.py.

    Requirement: FR-2.
    """
    description = get_launch_description_from_python_launch_file(
        str(PKG / 'launch' / 'centaurus.launch.py'))
    assert isinstance(description, LaunchDescription)
    arguments = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    assert arguments['target'].choices == ['sim', 'real']
    assert arguments['mount'].choices == ['attached', 'unattached']
    assert arguments['target'].default_value[0].text == 'sim'


# R100-0135 Clearpath configuration draft in the repository root (not in a robot-only archive)
ROBOT_DRAFT = PKG.parents[1] / 'config' / 'robot_r100-0135_DRAFT.yaml'


def test_real_uses_moveit_ik_like_the_digital_twin():
    """
    Use MoveIt IK and FK on R100-0135 as in the sim (VR-1); the path check stays off on purpose.

    MoveIt runs on the robot since 25 Nov 2026 (compute_ik / compute_fk seen on
    /r100_0135/, lab log 25 Nov). state_validity_service stays '' until the team decides how park
    (a contact pose in the model) is entered and left
    (results/2026-11-30/park_steps_digital_twin.md).
    """
    real = {k: value(v) for k, v in load('real.yaml').items()}
    assert real['arm.ik_backend'] == 'moveit'
    assert real['arm.ik_service'] == '/r100_0135/compute_ik'
    assert real['arm.fk_service'] == '/r100_0135/compute_fk'
    assert real['arm.moveit_group'] == 'arm_0'
    assert real['arm.state_validity_service'] == ''


@pytest.mark.skipif(not ROBOT_DRAFT.exists(), reason='robot.yaml draft not in this checkout')
def test_robot_yaml_draft_matches_real_yaml():
    """
    Keep the R100-0135 robot.yaml draft consistent with real.yaml (FR-2, DR-2).

    MoveIt must be enabled when real.yaml uses MoveIt IK, and the arm mount x must equal
    splitter.arm_base_x_m: default_mount lies straight above base_link on R100-0135
    (TF base_link -> default_mount = (0, 0, 0.295), 25 Nov 2026).
    """
    real = {k: value(v) for k, v in load('real.yaml').items()}
    draft = yaml.safe_load(ROBOT_DRAFT.read_text())
    assert draft['manipulators']['moveit']['enable'] is (real['arm.ik_backend'] == 'moveit')
    arm = draft['manipulators']['arms'][0]
    assert arm['parent'] == 'default_mount'
    assert arm['xyz'] == pytest.approx([real['splitter.arm_base_x_m'],
                                        real['splitter.arm_base_y_m'], 0.0])


def test_scenarios_publish_the_operator_heartbeat_only_in_sim():
    """
    Let scenario scripts publish the operator heartbeat only in the Digital Twin.

    On the robot the laptop's operator_heartbeat node must be the only source, or a script on the
    robot keeps task_server fed when the laptop drops (2 Dec 2026).

    Requirement: SR-5, NFR-3.
    """
    assert value(load('sim.yaml')['tests.publish_operator_heartbeat']) is True
    assert value(load('real.yaml')['tests.publish_operator_heartbeat']) is False
