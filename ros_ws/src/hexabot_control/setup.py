from setuptools import find_packages, setup

package_name = 'hexabot_control'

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
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={'console_scripts': [
    'gait_planner = hexabot_control.gait_planner:main',
    'leg_ik = hexabot_control.leg_ik:main',
    'body_controller = hexabot_control.body_controller:main',
    'joint_command_bridge = hexabot_control.joint_command_bridge:main',
    'keyboard_teleop = hexabot_control.keyboard_teleop:main',
    'trajectory_planner = hexabot_control.trajectory_planner:main',
]},

)
