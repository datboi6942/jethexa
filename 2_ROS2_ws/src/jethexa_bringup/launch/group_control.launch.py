from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='jethexa_controller',
            executable='jethexa_controller',
            name='jethexa_controller1',
            output='screen',
            parameters=[{
                'mode': 'group',
                'odom_enable': False,
                'startup_delay': 0.0,
                'velocity_scale_enabled': False,
            }],
            remappings=[
                ('/jethexa_controller1/', '/jethexa_controller/'),
            ],
        ),
        Node(
            package='jethexa_peripherals',
            executable='oled_display',
            name='oled_display_node',
            output='screen',
        ),
    ])
