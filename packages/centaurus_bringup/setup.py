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
Setup script of centaurus_bringup (SD5.1 / D4): launch, parameters, RViz, Clearpath, shadow.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Called by: colcon / setuptools (build). Calls: setuptools.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no build logic beyond packaging and console scripts.
"""

from glob import glob

from setuptools import setup

package_name = 'centaurus_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.core'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/clearpath/sim', glob('clearpath/sim/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua Lartey',
    maintainer_email='josh.lartey24.6@gmail.com',
    description='CENTAURUS bringup: one launch file with target:=sim|real and mount argument.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'clearpath_setup = centaurus_bringup.clearpath_setup:main',
            'tf_shadow_relay = centaurus_bringup.tf_shadow_relay:main',
        ],
    },
)
