from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the M20 driver under its namespace."""
    args = [
        DeclareLaunchArgument('namespace', default_value='m20'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('m20_driver'), 'config', 'm20_driver.yaml'])),
        DeclareLaunchArgument('robot_ip', default_value='10.21.31.103'),
        DeclareLaunchArgument('transport', default_value='tcp', description='tcp | udp'),
    ]

    driver = Node(
        package='m20_driver',
        executable='m20_driver_node',
        name='m20_driver',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'robot_ip': LaunchConfiguration('robot_ip'),
                'transport': LaunchConfiguration('transport'),
            },
        ],
    )

    return LaunchDescription(args + [
        GroupAction([PushRosNamespace(LaunchConfiguration('namespace')), driver]),
    ])
