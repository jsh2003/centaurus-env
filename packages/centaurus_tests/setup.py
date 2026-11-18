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
Setup script of centaurus_tests (SD5.6): doubles, scenarios, sysid tools, report writer.

Owner role: verification (Rico).
Called by: colcon / setuptools (build). Calls: setuptools.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no build logic beyond packaging and console scripts.
"""

from setuptools import find_packages, setup

package_name = 'centaurus_tests'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', ['config/stations.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua Lartey',
    maintainer_email='josh.lartey24.6@gmail.com',
    description='CENTAURUS test doubles, scenario scripts, system identification and reports.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_trajectory_server = centaurus_tests.doubles.fake_trajectory_server:main',
            'fake_odometry = centaurus_tests.doubles.fake_odometry:main',
            'fake_estop = centaurus_tests.doubles.fake_estop:main',
            'mock_arm_server = centaurus_tests.doubles.mock_arm_server:main',
            'mock_base_server = centaurus_tests.doubles.mock_base_server:main',
            'test_arm_poses = centaurus_tests.scenarios.test_arm_poses:main',
            'test_base_goals = centaurus_tests.scenarios.test_base_goals:main',
            'test_task = centaurus_tests.scenarios.test_task:main',
            'test_cancel = centaurus_tests.scenarios.test_cancel:main',
            'test_parallel = centaurus_tests.scenarios.test_parallel:main',
            'test_soak = centaurus_tests.scenarios.test_soak:main',
            'record_profiles = centaurus_tests.sysid.record_profiles:main',
            'analyse_steps = centaurus_tests.sysid.analyse_steps:main',
            'gap_report = centaurus_tests.sysid.gap_report:main',
            'go_to_station = centaurus_tests.tools.go_to_station:main',
        ],
    },
)
