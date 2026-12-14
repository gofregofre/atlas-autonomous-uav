"""Fita 2 completa: pose real + sensor de balises + EKF + monitor (+ RViz2 / Foxglove).

Requisit: simulació oberta (start_sim.sh: DDS + PX4/Gazebo + QGC).

Ús:
  ros2 launch drone_slam_nav fita2.launch.py                       # + RViz2
  ros2 launch drone_slam_nav fita2.launch.py rviz:=false foxglove:=true
  ros2 launch drone_slam_nav fita2.launch.py spawn_beacons:=true   # 1a vegada després d'obrir Gazebo

Arguments:
  sigma_r, sigma_phi_deg  soroll de les balises. El mateix valor va al sensor (soroll real)
                          i a l'EKF (la Q que creu). Prova a canviar-los i mira el NEES.
  rviz                    obre RViz2 amb config/fita2.rviz
  foxglove                obre foxglove_bridge (ws://localhost:8765)
  spawn_beacons           crea les columnes a Gazebo (beacons.launch.py); NOMÉS si encara no hi són
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    sigma_r = LaunchConfiguration('sigma_r')
    sigma_phi = LaunchConfiguration('sigma_phi_deg')
    soroll = {'sigma_r': sigma_r, 'sigma_phi_deg': sigma_phi}

    return LaunchDescription([
        DeclareLaunchArgument('sigma_r', default_value='0.05', description='m'),
        DeclareLaunchArgument('sigma_phi_deg', default_value='1.0', description='graus'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='false'),
        DeclareLaunchArgument('spawn_beacons', default_value='false'),
        DeclareLaunchArgument('model', default_value='x500_depth_0',
                              description="nom del model a Gazebo; x500_lidar3d_0 amb l'script de la Fita 5"),

        # Gazebo (start_sim.sh) corre amb GZ_IP=127.0.0.1; ground_truth el necessita.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'beacons.launch.py')),
            condition=IfCondition(LaunchConfiguration('spawn_beacons'))),

        # Realitat
        Node(package='drone_slam_nav', executable='ground_truth', output='screen',
             parameters=[{'log_period': 5.0, 'model': LaunchConfiguration('model')}]),
        Node(package='drone_slam_nav', executable='beacon_sensor', output='screen',
             parameters=[soroll]),
        # Cervell
        Node(package='drone_slam_nav', executable='ekf_node', output='screen',
             parameters=[soroll]),
        # Jutge
        Node(package='drone_slam_nav', executable='ekf_monitor', output='screen'),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita2.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='log',
             parameters=[{'port': 8765}],
             condition=IfCondition(LaunchConfiguration('foxglove'))),
    ])
