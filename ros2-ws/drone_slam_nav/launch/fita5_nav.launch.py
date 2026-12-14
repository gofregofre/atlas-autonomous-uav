"""Fita 5a, Fase 27: la Fita 4 (mapa + A* + seguidor) SENSE GPS NI BALISES.

Requisit: simulació oberta amb scripts/start_px4_lidar3d.sh i PX4_PARAMS=sense_gps (model
x500_lidar3d_0, que porta el LiDAR 3D i la càmera de profunditat) i QGroundControl connectat.

Engega:
  - fita5.launch.py amb ev:=true (sense el seu RViz): LiDAR -> KISS-ICP -> visió externa cap a l'EKF2,
    ground_truth, jutges (odom_monitor, ev_monitor, nav_monitor) i el vigilant
  - pont de la càmera de profunditat: /depth_camera/points (Gazebo -> ROS 2)
  - px4_pose: /fmu/out/vehicle_odometry -> /px4/pose (la pose de l'EKF2, format de /ekf/pose)
  - mapper:       /depth_camera/points + /px4/pose -> /map                  (cervell)
  - planner_node: /map + /px4/pose + /goal_pose -> /plan, /map_inflated     (cervell)
  - path_follower (NOMÉS amb follower:=true): /plan -> PX4 Offboard         (cervell -> PX4, VOLA!)
  - RViz2 (rviz:=true) amb config/fita4.rviz (mapa, pla, eina 2D Goal Pose)

Ús:
  ros2 launch drone_slam_nav fita5_nav.launch.py rviz:=false            # només calcula
  ros2 launch drone_slam_nav fita5_nav.launch.py goal_x:=8 goal_y:=0     # objectiu fix
  ros2 launch drone_slam_nav fita5_nav.launch.py follower:=true ...      # el dron SEGUEIX el pla
  ... follower:=true land_after:=8                                       # i aterra sol 8 s després
(amb follower:=true, el seguidor no pren el control fins `start_delay` = 45 s després d'engegar)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

POSE = '/px4/pose'


def _check_exclusive_control(context):
    follower = LaunchConfiguration('follower').perform(context).strip().lower() == 'true'
    route = LaunchConfiguration('route').perform(context).strip()
    if follower and route:
        raise RuntimeError(
            "No es pot activar 'follower:=true' i 'route' alhora: dos nodes manarien el dron."
        )
    return []


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('follower', default_value='false',
                              description='true = el dron vola seguint el pla'),
        DeclareLaunchArgument('goal_x', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_y', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('inflation_radius', default_value='0.9', description='m'),
        DeclareLaunchArgument('lookahead', default_value='1.0', description='m (~ m/s)'),
        DeclareLaunchArgument('start_delay', default_value='45.0',
                              description='s des que neix el seguidor fins que pot prendre el control'),
        DeclareLaunchArgument('land_after', default_value='-1.0',
                              description="s a l'objectiu abans que el seguidor aterri; <0 = mai"),
        DeclareLaunchArgument('spawn_obstacles', default_value='false',
                              description='crea la zona de combat (1 cop per Gazebo nou)'),
        DeclareLaunchArgument('csv', default_value='', description='csv de odom_monitor'),
        DeclareLaunchArgument('ev_csv', default_value='', description='csv de ev_monitor'),
        DeclareLaunchArgument('vigilant_csv', default_value='', description='csv del vigilant'),
        DeclareLaunchArgument('route', default_value='',
                              description="ruta 'x,y[,yaw];...' ENU ('' = no engega waypoint_flyer)"),
        DeclareLaunchArgument('route_speed', default_value='1.0',
                              description='velocitat de la consigna de waypoint_flyer (m/s)'),
        DeclareLaunchArgument('route_hold', default_value='8.0',
                              description="s a l'últim punt abans d'aterrar"),
        DeclareLaunchArgument('route_pause', default_value='3.0',
                              description='s de pausa a cada punt intermedi'),

        OpaqueFunction(function=_check_exclusive_control),

        # GroupAction = àmbit tancat: el rviz:=false que passem a fita5 no s'escapa cap aquí.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'fita5.launch.py')),
            launch_arguments={
                'rviz': 'false',
                'ev': 'true',
                'spawn_obstacles': LaunchConfiguration('spawn_obstacles'),
                'csv': LaunchConfiguration('csv'),
                'ev_csv': LaunchConfiguration('ev_csv'),
                'vigilant_csv': LaunchConfiguration('vigilant_csv'),
                'route': LaunchConfiguration('route'),
                'route_speed': LaunchConfiguration('route_speed'),
                'route_hold': LaunchConfiguration('route_hold'),
                'route_pause': LaunchConfiguration('route_pause'),
                'start_delay': LaunchConfiguration('start_delay'),
            }.items())]),

        # Sensor del mapa: núvol de la càmera de profunditat. '[' = només de Gazebo cap a ROS 2.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             name='depth_points_bridge',
             arguments=['/depth_camera/points@sensor_msgs/msg/PointCloud2'
                        '[gz.msgs.PointCloudPacked']),
        # La pose estimada: la de l'EKF2 de PX4 (IMU + LiDAR + baròmetre)
        Node(package='drone_slam_nav', executable='px4_pose', output='screen'),
        # Cervell
        Node(package='drone_slam_nav', executable='mapper', output='screen',
             parameters=[{'pose_topic': POSE}]),
        Node(package='drone_slam_nav', executable='planner_node', output='screen',
             parameters=[{'pose_topic': POSE,
                          'goal_x': LaunchConfiguration('goal_x'),
                          'goal_y': LaunchConfiguration('goal_y'),
                          'inflation_radius': LaunchConfiguration('inflation_radius')}]),
        # Cervell -> PX4: només si es demana expressament (regla de seguretat: no volar sense ordre explícita)
        Node(package='drone_slam_nav', executable='path_follower', output='screen',
             parameters=[{'pose_topic': POSE, 'lookahead': LaunchConfiguration('lookahead'),
                          'vigilant_topic': '/vigilant/estat',  # B7: no arma sense PREPARAT
                          'start_delay': ParameterValue(LaunchConfiguration('start_delay'),
                                                        value_type=float),
                          'land_after': ParameterValue(LaunchConfiguration('land_after'),
                                                       value_type=float)}],
             condition=IfCondition(LaunchConfiguration('follower'))),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita4.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
