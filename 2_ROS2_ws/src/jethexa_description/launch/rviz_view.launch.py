import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('jethexa_description')

    tf_prefix = LaunchConfiguration('tf_prefix', default='')
    robot_description = Command([
        'xacro ', os.path.join(pkg_dir, 'urdf', 'jethexa.urdf.xacro'),
        ' prefix:=', tf_prefix,
    ])

    return LaunchDescription([
        DeclareLaunchArgument('tf_prefix', default_value=''),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': tf_prefix,
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(pkg_dir, 'rviz', 'jethexa.rviz')],
        ),
    ])
