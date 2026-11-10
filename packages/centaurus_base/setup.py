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
Setup script of centaurus_base (SD5.3): base motion layer.

Owner role: base motion layer (Lartey; system identification with Hof).
Called by: colcon / setuptools (build). Calls: setuptools.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no build logic beyond packaging and console scripts.
"""

from setuptools import find_packages, setup

package_name = 'centaurus_base'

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
    description='CENTAURUS base motion layer: base_interface, controller, watchdog, seams.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'base_interface = centaurus_base.base_interface_node:main',
        ],
    },
)
