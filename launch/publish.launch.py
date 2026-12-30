"""Launch one calibrated Sensor process per fingertip."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_pair(context):
    serials = {side: LaunchConfiguration(f'{side}_serial').perform(context).strip()
               for side in ('left', 'right')}
    if not all(serials.values()) or len(set(serials.values())) != 2:
        raise RuntimeError('Provide two distinct nonempty Xense serials')
    if LaunchConfiguration('calibrate').perform(context).lower() != 'true':
        raise RuntimeError('Unload both fingertips before specifying calibrate:=true')
    runtime = LaunchConfiguration('runtime_dir').perform(context)
    if runtime and any((Path(runtime) / s).exists() for s in serials):
        raise RuntimeError('Runtime destination already exists')
    return [
        Node(
            package='xense_tac_driver', executable='xense_tac_publisher',
            namespace=f'/xense/{side}', name='live', output='screen',
            parameters=[{
                'serial': ParameterValue(serial, value_type=str),
                'frame_id': f'{side}_xense',
                'side': side,
                'calibrate': True,
                'capture_only': ParameterValue(LaunchConfiguration('capture_only'), value_type=bool),
                'runtime_dir': ParameterValue(str(Path(runtime) / side) if runtime else '',
                                              value_type=str),
            }],
            on_exit=Shutdown(reason=f'{side} Xense process exited'))
        for side, serial in serials.items()
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('left_serial'),
        DeclareLaunchArgument('right_serial'),
        DeclareLaunchArgument('calibrate', default_value='false'),
        DeclareLaunchArgument('capture_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('runtime_dir', default_value=''),
        OpaqueFunction(function=launch_pair),
    ])
