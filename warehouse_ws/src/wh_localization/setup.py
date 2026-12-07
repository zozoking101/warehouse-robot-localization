
import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'wh_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py'),
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf'),
        ),
        (os.path.join('share', package_name, 'models', 'turtlebot3_waffle'),
         glob('models/turtlebot3_waffle/*'),
         ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zoe_oladokun',
    maintainer_email='zoeoladokun@gmail.com',
    description='Warehouse robot localization using Extended Kalman Filter sensor fusion',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'corrupt_odom = wh_localization.corrupt_odom:main',
            'corrupt_imu = wh_localization.corrupt_imu:main',
            'ekf_node = wh_localization.ekf_node:main',
            'waypoint_driver = wh_localization.waypoint_driver:main',
            'evaluator = wh_localization.evaluator:main',
            'obstacle_patrol = wh_localization.obstacle_patrol:main',
        ],
    },
)

