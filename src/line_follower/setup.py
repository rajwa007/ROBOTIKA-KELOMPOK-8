import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'line_follower'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kelompok 8',
    maintainer_email='kelompok8@example.com',
    description='Paket simulasi lintasan, sensor IR, dan kontrol PID line follower ROS 2 Humble',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'track_generator = line_follower.track_generator:main',
            'ir_sensor_node = line_follower.ir_sensor_node:main',
            'controller = line_follower.controller:main',
        ],
    },
)
