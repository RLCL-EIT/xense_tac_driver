"""Launch one calibrated Sensor process per fingertip."""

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
    return [
        Node(
            package='xense_tac_driver', executable='xense_tac_publisher',
            namespace=f'/xense/{side}', name='live', output='screen',
            parameters=[{
                'serial': ParameterValue(serial, value_type=str),
                'frame_id': f'xense_{side}_link',
                'calibrate': True,
            }],
            on_exit=Shutdown(reason=f'{side} Xense process exited'))
        for side, serial in serials.items()
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('left_serial'),
        DeclareLaunchArgument('right_serial'),
        DeclareLaunchArgument('calibrate', default_value='false'),
        OpaqueFunction(function=launch_pair),
    ])
