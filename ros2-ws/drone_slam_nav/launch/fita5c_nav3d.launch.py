"""Fita 5c, Fase 35: navegació 3D SENSE GPS (LiDAR 3D -> mapa 3D -> A* 3D -> seguidor 3D).

Requisit: simulació oberta amb scripts/start_px4_lidar3d.sh, PX4_GZ_MODEL_SDF=x500_lidar3d_rng i
PX4_PARAMS=sense_gps_rng (LiDAR 3D + sensor de distància cap avall, EKF2_GND_EFF_DZ=4 real), i
QGroundControl connectat.

Engega (un sol `ros2 launch`: cap procés nou en vol, DIARI §24/§25):
  - fita5.launch.py amb ev:=true (sense el seu RViz): LiDAR -> KISS-ICP -> visió externa cap a
    l'EKF2, ground_truth, jutges (odom_monitor, ev_monitor, nav_monitor) i el vigilant
  - px4_pose:        /fmu/out/vehicle_odometry -> /px4/pose (la pose de l'EKF2)
  - mapper_3d:       /lidar3d/points (SENCER) + /px4/pose + actitud -> /map3d/grid_bytes,
                     /map3d/occupied
  - planner_3d_node: /map3d/grid_bytes + /px4/pose + objectiu -> /plan (3D), /plan_markers
                     (amb `nice -n 5`: la cadena de visió té prioritat, DIARI §22)
  - path_follower_3d (NOMÉS amb follower:=true): /plan + /map3d/grid_bytes -> PX4 Offboard (VOLA!)
  - RViz2 (rviz:=true) amb config/fita5c.rviz
SENSE la càmera de profunditat ni el mapper 2D de fita5_nav.launch.py (−77 % CPU, pla 5c §0).
Sense argument `route`: waypoint_flyer no pot néixer i només un node pot manar el dron.

Ús:
  ros2 launch drone_slam_nav fita5c_nav3d.launch.py rviz:=false                   # només calcula
  ros2 launch drone_slam_nav fita5c_nav3d.launch.py goal_x:=-10 goal_y:=-1.5      # objectiu fix
  ... follower:=true land_after:=8        # el dron SEGUEIX el pla i aterra 8 s després d'arribar
(amb follower:=true, el seguidor no pren el control fins `start_delay` = 45 s després d'engegar)

Fita 5d (fita5d_smoke.launch.py l'inclou): lidar_input (núvol de KISS-ICP, D2), mapper_cloud,
use_radar i smoke_filter (mapper_3d). Per defecte, exactament la 5c.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

POSE = '/px4/pose'


def _float(nom):
    return ParameterValue(LaunchConfiguration(nom), value_type=float)


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    objectiu = {'goal_x': LaunchConfiguration('goal_x'), 'goal_y': LaunchConfiguration('goal_y'),
                'goal_z': LaunchConfiguration('goal_z')}

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('follower', default_value='false',
                              description='true = el dron vola seguint el pla 3D'),
        DeclareLaunchArgument('goal_x', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_y', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_z', default_value='2.0',
                              description="m ENU (marc de l'EKF2) de l'objectiu"),
        DeclareLaunchArgument('lookahead', default_value='0.75',
                              description='m (v ≈ 0,95 · lookahead m/s)'),
        DeclareLaunchArgument('start_delay', default_value='45.0',
                              description='s des que neix el seguidor fins que pren el control'),
        DeclareLaunchArgument('land_after', default_value='-1.0',
                              description="s a l'objectiu abans que el seguidor aterri; <0 = mai"),
        DeclareLaunchArgument('spawn_obstacles', default_value='false',
                              description='crea la zona de combat (1 cop per Gazebo nou)'),
        DeclareLaunchArgument('csv', default_value='', description='csv de odom_monitor'),
        # Fita 5d (per defecte = 5c)
        DeclareLaunchArgument('lidar_input', default_value='/lidar3d/points',
                              description='núvol de la cadena KISS-ICP (5d, D2: degradat)'),
        DeclareLaunchArgument('mapper_cloud', default_value='/lidar3d/points',
                              description='núvol del mapper_3d (5d: /lidar3d/points_degraded)'),
        DeclareLaunchArgument('use_radar', default_value='false',
                              description='mapper_3d amb capa de radar (5d)'),
        DeclareLaunchArgument('smoke_filter', default_value='false',
                              description='mapper_3d amb detector de fum (5d)'),
        DeclareLaunchArgument('plan_budget_ms', default_value='60.0',
                              description="ms màx. de l'A* (2 passades) del planner_3d_node "
                                          '(5d: 100, DIARI §58)'),
        DeclareLaunchArgument('ev_csv', default_value='', description='csv de ev_monitor'),
        DeclareLaunchArgument('vigilant_csv', default_value='', description='csv del vigilant'),

        # GroupAction = àmbit tancat: el rviz:=false que passem a fita5 no s'escapa cap aquí.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'fita5.launch.py')),
            launch_arguments={
                'rviz': 'false',
                'ev': 'true',
                'spawn_obstacles': LaunchConfiguration('spawn_obstacles'),
                'lidar_input': LaunchConfiguration('lidar_input'),
                'csv': LaunchConfiguration('csv'),
                'ev_csv': LaunchConfiguration('ev_csv'),
                'vigilant_csv': LaunchConfiguration('vigilant_csv'),
            }.items())]),

        # La pose estimada: la de l'EKF2 de PX4 (IMU + LiDAR + baròmetre + làser cap avall)
        Node(package='drone_slam_nav', executable='px4_pose', output='screen'),
        # Cervell 3D
        Node(package='drone_slam_nav', executable='mapper_3d', output='screen',
             parameters=[{'cloud_topic': ParameterValue(LaunchConfiguration('mapper_cloud'),
                                                        value_type=str),
                          'use_radar': ParameterValue(LaunchConfiguration('use_radar'),
                                                      value_type=bool),
                          'smoke_filter': ParameterValue(LaunchConfiguration('smoke_filter'),
                                                         value_type=bool)}]),
        Node(package='drone_slam_nav', executable='planner_3d_node', output='screen',
             prefix='nice -n 5', parameters=[dict(objectiu, pose_topic=POSE,
                                                  time_budget_ms=_float('plan_budget_ms'))]),
        # Cervell -> PX4: només si es demana expressament (regla de seguretat: no volar sense ordre explícita)
        Node(package='drone_slam_nav', executable='path_follower_3d', output='screen',
             parameters=[dict(objectiu, pose_topic=POSE, vigilant_topic='/vigilant/estat',
                              lookahead=_float('lookahead'), start_delay=_float('start_delay'),
                              land_after=_float('land_after'))],
             condition=IfCondition(LaunchConfiguration('follower'))),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita5c.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
