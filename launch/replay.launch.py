"""Replay two independent recordings under stable, side-specific namespaces."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    actions = [DeclareLaunchArgument('rate_hz', default_value='30.0')]
    actions.append(DeclareLaunchArgument('verification_mode', default_value='false'))
    for side in ('left', 'right'):
        params = {
            'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
            'verification_mode': ParameterValue(
                LaunchConfiguration('verification_mode'), value_type=bool),
            'frame_id': f'xense_{side}_link',
        }
        for key in ('frames', 'runtime', 'reference'):
            name = f'{side}_{key}'
            options = {'default_value': ''} if key == 'reference' else {}
            actions.append(DeclareLaunchArgument(name, **options))
            params[key] = ParameterValue(LaunchConfiguration(name), value_type=str)
        actions.append(Node(
            package='xense_tac_driver', executable='replay_node',
            namespace=f'/xense/{side}', name='replay', parameters=[params],
            output='screen'))
    return LaunchDescription(actions)
