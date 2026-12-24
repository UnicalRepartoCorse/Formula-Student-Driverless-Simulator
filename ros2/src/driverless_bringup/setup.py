import os
from glob import glob

from setuptools import setup

package_name = 'driverless_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Unical Reparto Corse',
    maintainer_email='urc@unical.it',
    description='Launch file dello stack driverless in simulazione (FSDS)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fsds_sensor_adapter = driverless_bringup.fsds_sensor_adapter:main',
            'global_pose_tf = driverless_bringup.global_pose_tf:main',
        ],
    },
)
