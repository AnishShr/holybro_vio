from glob import glob

from setuptools import find_packages, setup

package_name = 'px4_offboard_tests'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='PX4 Offboard tests over uXRCE-DDS on the X650: hover, cmd_vel teleop, body rates + thrust',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hover_test = px4_offboard_tests.hover_test:main',
            'hover_and_move = px4_offboard_tests.hover_and_move:main',
            'teleop = px4_offboard_tests.teleop:main',
            'rate_hover_test = px4_offboard_tests.rate_hover_test:main',
            'rate_teleop = px4_offboard_tests.rate_teleop:main',
            'rate_manual = px4_offboard_tests.rate_manual:main',
            'rate_keys = px4_offboard_tests.rate_keys:main',
            'twist_keys = px4_offboard_tests.twist_keys:main',
            'vel_to_rates = px4_offboard_tests.vel_to_rates:main',
        ],
    },
)
