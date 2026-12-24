from setuptools import setup
import os
from glob import glob

package_name = 'sensor_acquisition'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.dbc')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Unical Reparto Corse',
    maintainer_email='urc@unical.it',
    description='Acquisizione dati grezzi dai sensori della vettura',
    license='MIT',
    entry_points={
        'console_scripts': [

            'wheel_odometry = sensor_acquisition.wheel_odometry_node:main',
            'imu_can        = sensor_acquisition.imu_can_node:main',
            'motec_replay   = sensor_acquisition.motec_replay_node:main',
            'gps_path       = sensor_acquisition.gps_path_node:main',
            'wheel_can      = sensor_acquisition.wheel_can_node:main',
            'gps_can        = sensor_acquisition.gps_can_node:main',
        ],
    },
)
