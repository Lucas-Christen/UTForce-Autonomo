import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'formula_gazebo'

setup(
    name=package_name,
    version='2.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf') + glob('worlds/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lucas Christen',
    maintainer_email='lucaschristen@domain.com',
    description='Simulacao Gazebo Harmonic do monoposto Formula Student Driverless.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_to_tf = formula_gazebo.odom_to_tf:main',
            'kinematic_car_sim = formula_gazebo.kinematic_car_sim:main',
            'gen_track = formula_gazebo.track_generator:main',
            'localization_eval = formula_gazebo.localization_eval:main',
            'scorer = formula_gazebo.scorer:main',
            'sensor_cov_relay = formula_gazebo.sensor_cov_relay:main',
            'wheel_odometry = formula_gazebo.wheel_odometry:main',
            'gnss_sim = formula_gazebo.gnss_sim:main',
            'vehicle_sensor_adapter = formula_gazebo.vehicle_sensor_adapter:main',
        ],
    },
)
