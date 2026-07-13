from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'cf_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hima',
    maintainer_email='hima@todo.todo',
    description='ROS 2 Base Flight Layer for Crazyflie',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mocap_receiver = cf_control.mocap_receiver:main',
            'drone_driver = cf_control.drone_driver:main',
            'square_generator = cf_control.square_generator:main',
            'circle_generator = cf_control.circle_generator:main',
            'figure8_generator = cf_control.figure8_generator:main',
            'follower_node = cf_control.follower_node:main',
            'rigidbody_publisher = cf_control.rigidbody_publisher:main',
            'joystick_teleop = cf_control.joystick_teleop:main',
            'land_drone = cf_control.land_drone:main',
        ],
    },
)
