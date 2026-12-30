"""Launch replay after checking any Recorder manifests beside the runtime files."""

import hashlib
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def runtime_version(runtime, side, declared):
    path = Path(runtime)
    manifest = path.with_name('manifest.json')
    if not manifest.exists():
        return declared
    meta = json.loads(manifest.read_text())
    version = meta['sdk_version']
    if (meta['side'] != side or meta['size'] != path.stat().st_size
            or meta['sha256'] != hashlib.sha256(path.read_bytes()).hexdigest()
            or not isinstance(version, str) or not version
            or (declared and declared != version)):
        raise ValueError(f'{side} runtime does not match its calibration manifest')
    return version


def launch_pair(context):
    actions = []
    declared = LaunchConfiguration('runtime_sdk_version').perform(context)
    for side in ('left', 'right'):
        runtime = LaunchConfiguration(f'{side}_runtime').perform(context)
        version = runtime_version(runtime, side, declared)
        params = {
            'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
            'verification_mode': ParameterValue(
                LaunchConfiguration('verification_mode'), value_type=bool),
            'frame_id': f'{side}_xense',
            'runtime_sdk_version': ParameterValue(version, value_type=str),
        }
        for key in ('frames', 'runtime', 'reference'):
            params[key] = ParameterValue(LaunchConfiguration(f'{side}_{key}'), value_type=str)
        actions.append(Node(
            package='xense_tac_driver', executable='replay_node',
            namespace=f'/xense/{side}', name='replay', parameters=[params],
            output='screen'))
    return actions


def generate_launch_description():
    actions = [
        DeclareLaunchArgument('rate_hz', default_value='30.0'),
        DeclareLaunchArgument('verification_mode', default_value='false'),
        DeclareLaunchArgument('runtime_sdk_version', default_value=''),
    ]
    for side in ('left', 'right'):
        actions.extend([
            DeclareLaunchArgument(f'{side}_frames'),
            DeclareLaunchArgument(f'{side}_runtime'),
            DeclareLaunchArgument(f'{side}_reference', default_value=''),
        ])
    return LaunchDescription([*actions, OpaqueFunction(function=launch_pair)])
