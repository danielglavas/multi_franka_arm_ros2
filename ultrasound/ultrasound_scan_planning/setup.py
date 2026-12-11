# Copyright 2026 Daniel Glavas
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
Install script of ultrasound_scan_planning.

It registers the nodes probe_pose_publisher and synthetic_surface_publisher.
"""

from setuptools import find_packages, setup

package_name = 'ultrasound_scan_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Daniel Glavas',
    maintainer_email='daniel.glavas@hotmail.com',
    description='Surface processing, scan path generation, synthetic surface publisher '
                'and probe pose publisher.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        # Each entry creates an executable that `ros2 run ultrasound_scan_planning <name>`
        # starts: "<executable name> = <python module>:<function to call>".
        'console_scripts': [
            'probe_pose_publisher = '
            'ultrasound_scan_planning.probe_pose_publisher:main',
            'synthetic_surface_publisher = '
            'ultrasound_scan_planning.synthetic_surface_publisher:main',
        ],
    },
)
