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
Launch tests: shadow.launch.py, one launch for sim and real (D4, AP-S1, FR-1, FR-2, VR-1).

Checks without starting any process: the launch declares target (sim|real, default sim) and rviz;
it builds the relay and rviz2 from the target YAML and the per-target RViz file; it refuses with
a clear message when a shadow name is empty (TODO VERIFY) or the RViz file does not match the
YAML; it never sets a node namespace (no robot namespace for anything the shadow starts).

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin) (module under
    test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: launch/shadow.launch.py (imported as a module), config/,
    rviz/.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: the processes are never started (no ROS graph, no RViz window).
"""

import importlib.util
from pathlib import Path
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import pytest

PKG = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PKG / 'launch' / 'shadow.launch.py'


def launch_module():
    """Import launch/shadow.launch.py as a Python module."""
    spec = importlib.util.spec_from_file_location('shadow_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def copy_share(tmp_path: Path) -> Path:
    """Copy config/ and rviz/ to a temporary share directory and return it."""
    for sub in ('config', 'rviz'):
        shutil.copytree(PKG / sub, tmp_path / sub)
    return tmp_path


def test_launch_declares_target_and_rviz():
    """Declare target (sim|real, default sim: VR-1 sim first) and rviz (FR-2)."""
    description = launch_module().generate_launch_description()
    assert isinstance(description, LaunchDescription)
    arguments = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    assert arguments['target'].choices == ['sim', 'real']
    assert arguments['target'].default_value[0].text == 'sim'
    assert arguments['rviz'].choices == ['true', 'false']


@pytest.mark.parametrize('target', ['sim', 'real'])
def test_actions_are_relay_and_rviz(target):
    """Start the relay and rviz2, both from the same code path for both targets (FR-2)."""
    actions = launch_module().shadow_actions(target, start_rviz=True, share_dir=PKG)
    assert all(isinstance(a, Node) for a in actions)
    assert [(a.node_package, a.node_executable) for a in actions] == [
        ('centaurus_bringup', 'tf_shadow_relay'), ('rviz2', 'rviz2')]


def test_rviz_can_be_left_out():
    """Start only the relay with rviz:=false (e.g. RViz started by hand)."""
    actions = launch_module().shadow_actions('sim', start_rviz=False, share_dir=PKG)
    assert [a.node_executable for a in actions] == ['tf_shadow_relay']


@pytest.mark.parametrize('target, sim_time', [('sim', True), ('real', False)])
def test_sim_time_only_in_sim(target, sim_time):
    """Use /clock only for target:=sim; the real TF carries the robot's wall time."""
    parameters = launch_module().node_parameters(target, PKG / 'config')
    assert parameters[0] == str(PKG / 'config' / 'common.yaml')
    assert parameters[1] == str(PKG / 'config' / f'{target}.yaml')
    assert parameters[2] == {'use_sim_time': sim_time}


def test_unknown_target_is_refused():
    """Refuse any target other than sim or real."""
    with pytest.raises(RuntimeError, match='target'):
        launch_module().shadow_actions('lab', start_rviz=True, share_dir=PKG)


def test_empty_name_in_real_yaml_is_refused(tmp_path):
    """Refuse target:=real with a clear message while a shadow name is '' (TODO VERIFY)."""
    share = copy_share(tmp_path)
    real = share / 'config' / 'real.yaml'
    text = real.read_text()
    assert '/r100_0135/manipulators/tf_static' in text
    real.write_text(text.replace("'/r100_0135/manipulators/tf_static'", "''", 1))
    with pytest.raises(RuntimeError) as error:
        launch_module().shadow_actions('real', start_rviz=True, share_dir=share)
    assert 'shadow.tf_static_topics' in str(error.value)
    assert 'TODO VERIFY' in str(error.value)


def test_rviz_file_not_matching_the_yaml_is_refused(tmp_path):
    """Refuse a RViz file that reads another description topic than the YAML."""
    share = copy_share(tmp_path)
    rviz = share / 'rviz' / 'shadow_sim.rviz'
    rviz.write_text(rviz.read_text().replace('/r100_0000/robot_description',
                                             '/r100_0000/other_description'))
    with pytest.raises(RuntimeError, match='shadow_sim.rviz'):
        launch_module().shadow_actions('sim', start_rviz=True, share_dir=share)


def test_launch_sets_no_namespace():
    """Start every node without a namespace: nothing of the shadow lives in /r100_*."""
    text = LAUNCH_FILE.read_text()
    assert 'namespace=' not in text
    assert 'PushRosNamespace' not in text
