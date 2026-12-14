"""Fita 3: mapa d'ocupació 2D amb la càmera de profunditat (+ tota la Fita 2).

Requisit: simulació oberta (start_sim.sh: DDS + PX4/Gazebo + QGC).

Ús:
  ros2 launch drone_slam_nav fita3.launch.py                       # + RViz2
  ros2 launch drone_slam_nav fita3.launch.py spawn_beacons:=true   # 1a vegada després d'obrir Gazebo
  ros2 launch drone_slam_nav fita3.launch.py rviz:=false foxglove:=true

Engega:
  - fita2.launch.py (ground_truth, beacon_sensor, ekf_node, ekf_monitor), sense el seu RViz
  - ros_gz_bridge: /depth_camera/points (Gazebo PointCloudPacked -> ROS 2 PointCloud2)
  - mapper: núvol + /ekf/pose -> /map
  - RViz2 amb config/fita3.rviz (Fita 2 + mapa + impactes de l'escàner)

El mapa NOMÉS s'actualitza amb el dron per sobre d'1 m (paràmetre min_altitude del mapper).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='false'),
        DeclareLaunchArgument('spawn_beacons', default_value='false'),
        DeclareLaunchArgument('sigma_r', default_value='0.05', description='m'),
        DeclareLaunchArgument('sigma_phi_deg', default_value='1.0', description='graus'),

        # El pont parla amb Gazebo, que corre amb GZ_IP=127.0.0.1.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),

        # GroupAction = àmbit tancat: sense ell, el rviz:=false que passem a fita2
        # "s'escapa" cap a aquest fitxer i també apaga el nostre RViz2.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'fita2.launch.py')),
            launch_arguments={
                'rviz': 'false',
                'foxglove': LaunchConfiguration('foxglove'),
                'spawn_beacons': LaunchConfiguration('spawn_beacons'),
                'sigma_r': LaunchConfiguration('sigma_r'),
                'sigma_phi_deg': LaunchConfiguration('sigma_phi_deg'),
            }.items())]),

        # Sensor: núvol de la càmera de profunditat. '[' = només de Gazebo cap a ROS 2.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             name='depth_points_bridge',
             arguments=['/depth_camera/points@sensor_msgs/msg/PointCloud2'
                        '[gz.msgs.PointCloudPacked']),
        # Cervell: mapa amb la pose estimada
        Node(package='drone_slam_nav', executable='mapper', output='screen'),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita3.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
