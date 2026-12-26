"""Preview the G1-WS pair and any existing Rectify image streams."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_path('xense_tac_driver')
    description = Command(['xacro ', str(share / 'urdf' / 'preview.urdf.xacro')])
    remaps = [('/tf', '/xense_preview/tf'), ('/tf_static', '/xense_preview/tf_static')]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace='xense_preview', remappings=remaps,
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
        Node(
            package='rviz2', executable='rviz2', namespace='xense_preview',
            remappings=remaps, arguments=['-d', str(share / 'rviz' / 'tactile.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
