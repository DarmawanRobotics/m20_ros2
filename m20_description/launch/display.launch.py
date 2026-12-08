from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Show the M20 URDF in RViz with joint sliders, no robot needed."""
    share = FindPackageShare('m20_description')
    return LaunchDescription([
        DeclareLaunchArgument('xacro_args', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'description.launch.py'])),
            launch_arguments={'xacro_args': LaunchConfiguration('xacro_args')}.items(),
        ),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'm20.rviz'])]),
    ])
