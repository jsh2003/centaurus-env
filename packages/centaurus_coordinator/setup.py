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
Setup script of centaurus_coordinator (SD5.4, SD5.5): task coordinator.

Owner role: coordinator / sequencer (Hof).
Called by: colcon / setuptools (build). Calls: setuptools.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no build logic beyond packaging and console scripts.
"""

from setuptools import find_packages, setup

package_name = 'centaurus_coordinator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua Lartey',
    maintainer_email='josh.lartey24.6@gmail.com',
    description='CENTAURUS task coordinator: task_server, state machine, splitter, safety.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'task_server = centaurus_coordinator.task_server_node:main',
            'operator_heartbeat = centaurus_coordinator.operator_heartbeat_node:main',
            'stations = centaurus_coordinator.stations_tool:main',
        ],
    },
)
