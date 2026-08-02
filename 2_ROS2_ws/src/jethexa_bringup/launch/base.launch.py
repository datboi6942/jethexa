from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    odom_enable = LaunchConfiguration('odom_enable', default='false')
    imu_freq = LaunchConfiguration('imu_freq', default='50')
    joy_enable = LaunchConfiguration('joy_enable', default='true')
    cam_enable = LaunchConfiguration('cam_enable', default='true')

    bringup_dir = get_package_share_directory('jethexa_bringup')
    description_dir = get_package_share_directory('jethexa_description')
    controller_dir = get_package_share_directory('jethexa_controller')
    peripherals_dir = get_package_share_directory('jethexa_peripherals')

    return LaunchDescription([
        DeclareLaunchArgument('odom_enable', default_value='false'),
        DeclareLaunchArgument('imu_freq', default_value='50'),
        DeclareLaunchArgument('joy_enable', default_value='true'),
        DeclareLaunchArgument('cam_enable', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'rosbridge.launch.py')
            )
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description_dir, 'launch', 'description.launch.py')
            )
        ),

        Node(
            package='jethexa_peripherals',
            executable='joystick_control',
            name='joystick_control',
            output='screen',
            condition=IfCondition(joy_enable),
        ),

        Node(
            package='jethexa_peripherals',
            executable='oled_display',
            name='oled_display_node',
            output='screen',
        ),

        Node(
            package='jethexa_controller',
            executable='jethexa_controller',
            name='jethexa_controller',
            output='screen',
            parameters=[{
                'mode': 'main',
                'odom_enable': odom_enable,
                'startup_delay': 2.0,
                'velocity_scale_enabled': False,
            }],
        ),

        Node(
            package='jethexa_peripherals',
            executable='battery_low_alarm',
            name='battery_low_alarm',
            output='screen',
        ),
    ])
