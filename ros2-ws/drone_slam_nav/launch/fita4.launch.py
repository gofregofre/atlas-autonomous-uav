"""Fita 4: planificació A* sobre /map i seguiment del camí en Offboard (+ tota la Fita 3).

Requisit: simulació oberta (start_sim.sh: DDS + PX4/Gazebo + QGC connectat).

Ús:
  ros2 launch drone_slam_nav fita4.launch.py                       # sense seguidor: només planifica
  ros2 launch drone_slam_nav fita4.launch.py follower:=true        # el dron SEGUEIX el pla (vola!)
  ros2 launch drone_slam_nav fita4.launch.py spawn_beacons:=true   # 1a vegada després d'obrir Gazebo
  ros2 launch drone_slam_nav fita4.launch.py goal_x:=9.0 goal_y:=9.0

L'objectiu es dona amb el botó "2D Goal Pose" de RViz2 (-> /goal_pose) o amb goal_x/goal_y.

Engega:
  - fita3.launch.py (Fita 2 + pont del núvol + mapper), sense el seu RViz
  - planner_node: /map + /ekf/pose + /goal_pose -> /plan, /map_inflated   (cervell)
  - nav_monitor: distància REAL a les columnes i a l'objectiu               (jutge)
  - path_follower (només amb follower:=true): /plan -> PX4 Offboard        (cervell -> PX4)
  - RViz2 amb config/fita4.rviz (Fita 3 + pla + mapa inflat + eina 2D Goal Pose)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    nan = 'nan'

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='false'),
        DeclareLaunchArgument('spawn_beacons', default_value='false'),
        DeclareLaunchArgument('sigma_r', default_value='0.05', description='m'),
        DeclareLaunchArgument('sigma_phi_deg', default_value='1.0', description='graus'),
        DeclareLaunchArgument('follower', default_value='false',
                              description='true = el dron vola seguint el pla'),
        DeclareLaunchArgument('goal_x', default_value=nan, description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_y', default_value=nan, description='m ENU (opcional)'),
        DeclareLaunchArgument('inflation_radius', default_value='0.9', description='m'),
        DeclareLaunchArgument('lookahead', default_value='1.0', description='m (~ m/s)'),

        # GroupAction = àmbit tancat: sense ell, el rviz:=false que passem a fita3
        # "s'escapa" cap a aquest fitxer i també apaga el nostre RViz2.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'fita3.launch.py')),
            launch_arguments={
                'rviz': 'false',
                'foxglove': LaunchConfiguration('foxglove'),
                'spawn_beacons': LaunchConfiguration('spawn_beacons'),
                'sigma_r': LaunchConfiguration('sigma_r'),
                'sigma_phi_deg': LaunchConfiguration('sigma_phi_deg'),
            }.items())]),

        # Cervell: planificació sobre el mapa amb la pose estimada
        Node(package='drone_slam_nav', executable='planner_node', output='screen',
             parameters=[{'goal_x': LaunchConfiguration('goal_x'),
                          'goal_y': LaunchConfiguration('goal_y'),
                          'inflation_radius': LaunchConfiguration('inflation_radius')}]),
        # Jutge: distància real a les columnes
        Node(package='drone_slam_nav', executable='nav_monitor', output='screen'),
        # Cervell -> PX4: només si es demana expressament
        Node(package='drone_slam_nav', executable='path_follower', output='screen',
             parameters=[{'lookahead': LaunchConfiguration('lookahead')}],
             condition=IfCondition(LaunchConfiguration('follower'))),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita4.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
