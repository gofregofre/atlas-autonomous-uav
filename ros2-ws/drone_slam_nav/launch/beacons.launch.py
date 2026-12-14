"""Afegeix les columnes de config/beacons.yaml al món de Gazebo que ja està en marxa.

Ús:  ros2 launch drone_slam_nav beacons.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_slam_nav.beacons import column_center_z, column_sdf, default_config_path, load_beacons


def _spawn_columns(context):
    cfg = load_beacons(LaunchConfiguration('config').perform(context))
    col = cfg['column']
    z = column_center_z(cfg)
    return [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', cfg['world'],
                        '-name', b['name'],
                        '-string', column_sdf(b['name'], col['radius'], col['height'], b['color']),
                        '-x', str(b['x']), '-y', str(b['y']), '-z', str(z)])
        for b in cfg['beacons']
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config_path(),
                              description='Fitxer YAML amb les balises'),
        OpaqueFunction(function=_spawn_columns),
    ])
