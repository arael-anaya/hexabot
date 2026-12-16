import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory('hexabot_description')

    display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_share, 'launch', 'display.launch.py')),
        launch_arguments={
            'gui': 'false',
            'rviz': LaunchConfiguration('rviz'),
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gait', default_value='tripod',
                              description='Initial gait: tripod, ripple or wave'),
        DeclareLaunchArgument('heading_offset', default_value='1.5708',
                              description='Forward direction as a yaw from base_link +x '
                                          '(rad). Use -1.5708 if it walks backwards.'),
        DeclareLaunchArgument('stand_height', default_value='0.06'),
        DeclareLaunchArgument('stance_radius', default_value='0.11'),
        DeclareLaunchArgument(
            'teleop', default_value='true',
            description='Launch keyboard_teleop in a terminal window. Use false and '
                        'run `ros2 run hexabot_control keyboard_teleop` yourself.'),
        DeclareLaunchArgument(
            'teleop_prefix', default_value='xterm -e',
            description='Terminal wrapper for the keyboard (it needs a real tty).'),
        DeclareLaunchArgument(
            'planner', default_value='false',
            description='Run trajectory_planner instead of keyboard_teleop '
                        '(both publish cmd_vel).'),
        DeclareLaunchArgument(
            'demo', default_value='false',
            description='Stand up, plan around the obstacles and walk to the goal.'),
        display,
        Node(package='hexabot_control', executable='leg_ik', name='leg_ik',
             output='screen'),
        Node(package='hexabot_control', executable='body_controller',
             name='body_controller', output='screen',
             parameters=[{
                 'gait': LaunchConfiguration('gait'),
                 'stand_height': LaunchConfiguration('stand_height'),
                 'stance_radius': LaunchConfiguration('stance_radius'),
                 'heading_offset': ParameterValue(
                     LaunchConfiguration('heading_offset'), value_type=float),
             }]),
        Node(package='hexabot_control', executable='joint_command_bridge',
             name='joint_command_bridge', output='screen',
             parameters=[{'backend': 'isaac', 'command_topic': '/joint_states'}]),
        Node(package='hexabot_control', executable='keyboard_teleop',
             name='keyboard_teleop', output='screen',
             prefix=LaunchConfiguration('teleop_prefix'),
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('teleop'), "' == 'true' and '",
                 LaunchConfiguration('planner'), "' != 'true' and '",
                 LaunchConfiguration('demo'), "' != 'true'"]))),
        Node(package='hexabot_control', executable='trajectory_planner',
             name='trajectory_planner', output='screen',
             parameters=[{'demo': ParameterValue(
                 LaunchConfiguration('demo'), value_type=bool)}],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('planner'), "' == 'true' or '",
                 LaunchConfiguration('demo'), "' == 'true'"]))),
    ])
