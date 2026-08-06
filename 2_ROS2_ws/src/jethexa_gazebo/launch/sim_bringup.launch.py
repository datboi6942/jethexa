import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def _make_resource_path():
    paths = []

    for d in glob.glob('/ws/install/*/share'):
        paths.append(d)

    for d in glob.glob('/ws/src/*/meshes'):
        paths.append(os.path.dirname(d))

    home = os.path.expanduser('~')
    paths.append(os.path.join(home, '.ignition', 'fuel', 'fuel.ignitionrobotics.org'))
    paths.append('/usr/share/ignition/ignition-gazebo6')

    return os.pathsep.join(paths)


def _ign_env():
    return {
        'IGN_GAZEBO_RESOURCE_PATH': _make_resource_path(),
        'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': '/opt/ros/humble/lib',
        'LD_LIBRARY_PATH': os.environ.get('LD_LIBRARY_PATH', '') + ':/opt/ros/humble/lib',
        'RCUTILS_LOGGING_USE_STDOUT': '1',
        'RCUTILS_COLORIZED_OUTPUT': '1',
    }


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('jethexa_gazebo')
    pkg_description = get_package_share_directory('jethexa_description')

    world_file = os.path.join(pkg_gazebo, 'worlds', 'empty.world')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    log_level = LaunchConfiguration('log_level')
    declare_headless = DeclareLaunchArgument(
        'headless', default_value='true',
        description='Run Ignition Gazebo headless (server-only, no GUI)',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Launch RViz2 for visualization',
    )
    declare_log_level = DeclareLaunchArgument(
        'log_level', default_value='debug',
        description='ROS 2 log level for controller_node (debug, info, warn, error)',
    )

    robot_description = {'robot_description': Command([
        'xacro ', os.path.join(pkg_description, 'urdf', 'jethexa.urdf.xacro'),
    ])}

    env = _ign_env()

    ignition = ExecuteProcess(
        cmd=['ign', 'gazebo',
             '-v', '3',
             '-r',
             world_file],
        output='screen',
        condition=UnlessCondition(headless),
        additional_env=dict(env, LIBGL_ALWAYS_SOFTWARE='1'),
    )

    ignition_headless = ExecuteProcess(
        cmd=['ign', 'gazebo',
             '--headless-rendering',
             '-s',
             '-v', '3',
             '-r',
             world_file],
        output='screen',
        condition=IfCondition(headless),
        additional_env=env,
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        emulate_tty=True,
        output='both',
        arguments=['--ros-args', '--log-level', 'info'],
        parameters=[robot_description],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        emulate_tty=True,
        output='both',
    )

    # World camera (empty.world overview_camera, topic /camera/image) exposed as
    # /camera/image_raw so the snapshot() MCP tool reads frames over rosbridge.
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=['/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image'],
        emulate_tty=True,
        output='both',
    )

    spawn_robot = ExecuteProcess(
        cmd=['ros2', 'run', 'ros_gz_sim', 'create',
             '-topic', 'robot_description',
             '-name', 'jethexa',
              '-z', '0.03'],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--switch-timeout', '9', '--controller-manager', '/controller_manager'],
        emulate_tty=True,
        output='both',
    )

    jtc_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller', '--switch-timeout', '9', '--controller-manager', '/controller_manager'],
        emulate_tty=True,
        output='both',
    )

    sim_stand_up_node = Node(
        package='jethexa_controller',
        executable='sim_stand_up',
        name='sim_stand_up',
        emulate_tty=True,
        output='both',
        arguments=['--ros-args', '--log-level', 'info'],
        parameters=[{
            'exit_after_stand': True,
        }],
    )

    controller_node = Node(
        package='jethexa_controller',
        executable='jethexa_controller',
        name='jethexa_controller',
        emulate_tty=True,
        output='both',
        arguments=['--ros-args', '--log-level', log_level, '--log-level', 'rcl:=warn', '--log-level', 'rmw_fastrtps_cpp:=warn'],
        parameters=[{
            'mode': 'main',
            'odom_enable': True,
            'startup_delay': 0.0,
            'velocity_scale_enabled': False,
            'simulation': True,
        }],
        respawn=True,
        respawn_delay=2.0,
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_description, 'rviz', 'jethexa.rviz')],
        emulate_tty=True,
        output='both',
        condition=IfCondition(rviz),
    )

    # ROS bridge (ws://localhost:9090) + rosapi for external tooling: the
    # ros-mcp MCP server and opencode plugins introspect topics/services
    # through rosbridge instead of docker exec gymnastics.
    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090}],
    )

    rosapi = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='screen',
    )

    return LaunchDescription([
        declare_headless,
        declare_rviz,
        declare_log_level,
        rosbridge,
        rosapi,
        robot_state_pub,
        clock_bridge,
        camera_bridge,
        ignition,
        ignition_headless,
        TimerAction(period=6.0, actions=[spawn_robot]),
        TimerAction(period=12.0, actions=[joint_state_spawner]),
        TimerAction(period=20.0, actions=[jtc_spawner]),
        TimerAction(period=22.0, actions=[sim_stand_up_node]),
        # Handoff is completion-driven, not a fixed timer: sim_stand_up exits
        # when the stand is complete (exit_after_stand=True), so controller_node
        # only starts once stand-up has actually finished — no overlap between
        # the two trajectory publishers at 50 Hz.
        RegisterEventHandler(
            OnProcessExit(
                target_action=sim_stand_up_node,
                on_exit=[controller_node],
            )
        ),
        TimerAction(period=34.0, actions=[rviz_node]),
    ])
