"""Afegeix els obstacles de config/obstacles.yaml (zona de combat, Fita 5) al món de Gazebo
que ja està en marxa. Fer-ho UNA vegada per sessió de Gazebo (desapareixen en tancar-lo).

Ús:  ros2 launch drone_slam_nav obstacles.launch.py
     (o bé: ros2 launch drone_slam_nav fita5.launch.py spawn_obstacles:=true)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_slam_nav.obstacles import default_config_path, load_obstacles, obstacle_sdf


def _spawn_obstacles(context):
    cfg = load_obstacles(LaunchConfiguration('obstacles_file').perform(context))
    return [
        Node(package='ros_gz_sim', executable='create', output='log',
             name=f'create_{o["name"]}',
             arguments=['-world', cfg['world'],
                        '-name', o['name'],
                        '-string', obstacle_sdf(o, cfg['bury']),
                        '-x', str(o['x']), '-y', str(o['y']), '-z', str(o['z']),
                        '-Y', str(o['yaw'])])
        for o in cfg['obstacles']
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('obstacles_file', default_value=default_config_path(),
                              description='Fitxer YAML amb els obstacles'),
        # Gazebo corre amb GZ_IP=127.0.0.1 (start_px4_lidar3d.sh)
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        OpaqueFunction(function=_spawn_obstacles),
    ])
